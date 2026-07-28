# ES-EKF 架构分析

## 当前实现: 已经是 ES-EKF

标称状态 16D + 误差状态 15D 的结构本身就是 ES-EKF。问题不在架构, 在参数和细节。

## 核心数据流

```
每帧:
  predict():
    1. 标称传播: q = q (*) exp(ω·dt), v += R·dv + g·dt, p += v·dt
    2. 误差传播: P = Φ·P·Φ^T + Q

  correct():
    3. 融合: K = P·H^T·(H·P·H^T + R)^{-1}, dx = K·y
    4. Joseph: P = (I-KH)·P·(I-KH)^T + K·R·K^T
    5. 注入: q = q (*) exp(dx_dth), v += dx_dv, ... , gb += dx_dgb
    6. 隐式归零: dx = 0 (不重置 P)
```

步骤 5-6 是 ES-EKF 的关键: 误差注入标称态后, 误差状态本身归零。P 保持原值——它表示的是 "归零后我们对标称态的不确定度"。

## yaw 漂移的 ES-EKF 解释

陀螺 Z 轴零偏 `gb_z` 误差通过 Phi 矩阵耦合到姿态:

```
                dth_z
Φ = I + F·dt   其中 F(dth_z, dgb_z) = -1   (耦合系数)
                dgb_z

即: dth_z 每帧增长 -gb_z_error * dt
```

ZARU 修正 `gb_z` 时, Kalman 增益通过 `P(dth_z, dgb_z)` 交叉项也修正 `dth_z`:

```
dx_dth_z = K(dth_z, dgb_z) * (-gb_z)
          = P(dth_z, dgb_z) / (P(dgb_z, dgb_z) + R) * (-gb_z)
```

**交叉项 P(dth_z, dgb_z) 从哪来?**

```
Phi 传播:
  P(dth_z, dgb_z)_new = Φ(dth_z, dth_z)·P(dth_z, dgb_z)·Φ(dgb_z, dgb_z)
                       + Φ(dth_z, dgb_z)·P(dgb_z, dgb_z)·Φ(dgb_z, dgb_z)
                       + Φ(dth_z, dth_z)·P(dth_z, dgb_z)·Φ(dth_z, dgb_z)^T

  其中 Φ(dth_z, dth_z) ≈ 1, Φ(dgb_z, dgb_z) = 1, Φ(dth_z, dgb_z) = -dt

  → P(dth_z, dgb_z)_new ≈ P(dth_z, dgb_z) - dt * P(dgb_z, dgb_z)
```

P(dth_z, dgb_z) 每次预测步**减小** dt * P(dgb_z, dgb_z)！这不是建立交叉相关，而是在**消耗**它。

等等——这不合理。让我重算。

实际上 `Φ(dth_z, dgb_z) = -dt` 意味着: `dth_z_new = dth_z - dt*dgb_z`。

协方差传播:
```
P_new = Φ * P * Φ^T + Q

P(dth_z, dgb_z)_new = Φ(dth_z,:) * P * Φ(dgb_z,:)^T

其中 Φ(dth_z, dth_z)=1, Φ(dth_z, dgb_z)=-dt, 其他为0
     Φ(dgb_z, dgb_z)=1, 其他为0

P(dth_z, dgb_z)_new = P(dth_z, dgb_z) + (-dt) * P(dgb_z, dgb_z)
```

所以 P(dth_z, dgb_z) 每帧 GROWS by `-dt * P(dgb_z, dgb_z)`.

如果 P(dgb_z, dgb_z) = 1e-8 (稳态值), dt = 0.001:
P(dth_z, dgb_z) 每帧增长 = 0.001 * 1e-8 = 1e-11

这是极其缓慢的增长。1 秒仅累积 1e-8。对于有意义的交叉修正，需要 P(dth_z, dgb_z) 达到与 P(dgb_z, dgb_z) 可比的数量级，即约 1e-8。这需要 P(dgb_z, dgb_z) 足够大才能通过 Φ 传播快速建立。

## 根因: P(dgb) 坍缩

```
Q_dgb = (3e-5)^2 * 0.001 = 9e-13  (极小)

ZARU 每帧: K ≈ P_dgb/(P_dgb + R)
  P_dgb_after = (1-K)² * P_dgb + K² * R

稳态: P_dgb ≈ √(Q_dgb * R) ≈ √(9e-13 * 4e-6) ≈ 6e-10
```

P(dgb) 收敛到 6e-10 → P(dth, dgb) 增长速率 = dt * 6e-10 = 6e-13/帧 → **永无积累到有效值** → yaw 零偏修正的交叉项始终为零 → gb_z 修正不触达 yaw。

## 三种解决方案

### A. 增加 Q_dgb (过程噪声放大)

```cpp
// 静止时增大陀螺零偏过程噪声
p.imu.gyro_bias_p_noise = 0.001f;  // 原值 0.00003
```

效果: Q_dgb = (0.001)² * 0.001 = 1e-9 → P_dgb_ss ≈ √(1e-9 * 4e-6) ≈ 2e-8 → K 增大约 30x。

代价: 对准阶段 bias capture 的精度被浪费, 滤波器"不信任"初始零偏。

### B. 静止时注入 P (当前方案)

```cpp
if(level >= 2) P(dgb) += 1e-8;
```

效果: 维持 P(dgb) 不低于 ~2e-6, K 保持有效。

代价: 人为注入噪声, 理论上不"优雅"。

### C. 对准阶段后初始化 P(dgb) 更大 (推荐)

```cpp
// initCovariance() 中:
P0(ErrState::DGBX, ErrState::DGBX) = 0.0001f;  // 原值 0.01
```

**不对**——初始 P(dgb) 应该**更大**以允许收敛, 而非更小。

正确做法: 让初始 P(dgb) 反映初始对准的精度:
- bias_capture 提供 5000 样本均值 → 噪声压制 √5000 ≈ 70x
- 陀螺原始噪声 ~0.044 rad/s → 均值后 ~0.0006 rad/s
- P(dgb)_init ≈ (0.001)² = 1e-6

当前 `P0(DGB) = 0.01` 已经足够大。问题在于 ZARU 将它压得太低。

### 真正的问题: Q_dgb 和 R_zarut 的量级匹配

```
稳态 P_dgb = √(Q_dgb * R)

要使 K = P/(P+R) ≥ 0.5: 需要 P ≥ R = 4e-6
要使 P ≥ 4e-6: 需要 Q_dgb * R ≥ 1.6e-11
               → Q_dgb ≥ 4e-6 (with R = 4e-6)
```

但 Q_dgb = 9e-13。差了 7 个数量级！

**要解决: 要么 Q_dgb 大 10^7 倍, 要么在静止时暂停 Q_dgb 的坍缩效应。**

PX4 的做法: 静止时**不更新** P(dgb) (冻结协方差), 或使用更大的 Q_dgb 参数 (EKF2_GYR_RAND_WALK 典型值 ~0.0001-0.001 rad/s/√s, 远大于我们的 0.00003)。

## 推荐调整

```
icm42688pEkfParams() 中:
  p.imu.gyro_bias_p_noise = 0.001f;  // 从 0.00003 提升到 0.001
```

这一步将 Q_dgb 增大 1000x (9e-13 → 1e-9), P(dgb)_ss 增大 30x, 交叉项积累加速 30x, ZARU 修正 yaw 的有效性大幅提升。

同时将 `ZARU_NOISE` 降到 0.001 (R=1e-6), 进一步降低稳态 P 坍缩。

---

## 完整 ES-EKF 结构验证

| 组件 | 状态 | 说明 |
|------|------|------|
| 标称传播 | ✅ | propagateNominal: 全非线性 |
| 误差传播 Phi | ⚠️ | 缺 Φ(v,θ) 块 (O(dt)项), IMU 高频下可忽略 |
| 过程噪声 Q | ⚠️ | 对角阵, 缺 Q(p,v) 交叉项 |
| 量测更新 | ✅ | fuseInnovation: Joseph 形式 |
| 误差注入 | ✅ | applyCorrection: q (*) exp(dθ), 线性加法 |
| 误差归零 | ✅ | dx 局部变量, 隐式归零 |
| P 管理 | ✅ | 对称化 + 负对角钳位 |
| gb 参数 | ❌ | Q_dgb 过小, 导致 yaw 通道失效 |
