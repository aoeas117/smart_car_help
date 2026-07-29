# matrix_for_mcu -- AURIX 嵌入式矩阵运算库

基于 [PX4 Autopilot Matrix Library](https://github.com/PX4/PX4-Matrix) (BSD 3-Clause) 移植的 **纯头文件 C++14 模板矩阵库**，专为 Infineon AURIX TriCore 嵌入式平台优化。

```
Author : matrix_for_mcu
License: BSD 3-Clause
Std    : C++14 (header-only)
Target : Infineon AURIX TC26x / TC27x / TC3xx (TASKING cctc)
```

---

## 目录

1. [快速开始](#快速开始)
2. [核心类型](#核心类型)
3. [Matrix\<T,M,N\> -- 通用矩阵](#matrixtmn--通用矩阵)
4. [Vector\<T,M\> -- 列向量](#vectortm--列向量)
5. [Vector3\<T\> -- 三维向量](#vector3t--三维向量)
6. [SquareMatrix\<T,M\> -- 方阵](#squarematrixtm--方阵)
7. [Scalar\<T\> -- 标量封装](#scalart--标量封装)
8. [Slice\<T,P,Q,M,N\> -- 零拷贝子矩阵](#slicetpqmn--零拷贝子矩阵)
9. [Euler\<T\> -- 欧拉角](#eulert--欧拉角)
10. [Dcm\<T\> -- 方向余弦矩阵](#dcmt--方向余弦矩阵)
11. [Quaternion\<T\> -- 四元数](#quaterniont--四元数)
12. [数学工具函数](#数学工具函数)
13. [C API 桥接](#c-api-桥接)
14. [平台适配说明](#平台适配说明)

---

## 快速开始

```cpp
#include "matrix_for_mcu.hpp"

void example()
{
    using namespace matrix;

    // --- 矩阵运算 ---
    float arrA[6] = {1,2,3, 4,5,6};          // 2x3 矩阵
    float arrB[3] = {7,8,9};                  // 3x1 向量
    Matrix<float, 2, 3> A(arrA);
    Matrix<float, 3, 1> B(arrB);
    Matrix<float, 2, 1> C = A * B;            // C[0]=50, C[1]=122

    // --- 姿态数学 ---
    Eulerf e(0.1f, -0.2f, 1.5f);             // roll=0.1, pitch=-0.2, yaw=1.5
    Quatf q(e);                               // 欧拉角 -> 四元数
    Dcmf R = q.to_dcm();                      // 四元数 -> 旋转矩阵
    Vector3f v(1,0,0);
    Vector3f v_rot = q.rotate_vector(v);      // 旋转三维向量
}
```

### 编译要求

| 编译器 | 最低标准 | 标志 |
|--------|---------|------|
| TASKING cctc | C++14 | `--c++14` |
| HighTec GCC | C++14 | `-std=c++14` |
| PC g++/clang++ | C++14 | `-std=c++14` |

---

## 核心类型

```
Matrix<Type, M, N>                        通用 MxN 矩阵（基础类）
  ├── SquareMatrix<Type, M>                MxM 方阵（逆矩阵、迹、对角线）
  ├── Vector<Type, M>                     Mx1 列向量（点积、归一化）
  │     ├── Vector3<Type>                 3D 向量（叉积、hat/skew）
  │     ├── Euler<Type>                   欧拉角 Body 3-2-1 (roll/pitch/yaw)
  │     └── Quaternion<Type>             四元数姿态 (w,x,y,z)
  ├── Dcm<Type>                           3x3 旋转矩阵
  └── Scalar<Type>                        1x1 标量封装

Slice<Type, P, Q, M, N>                   零拷贝子矩阵视图（PxQ 窗口 -> MxN 矩阵）
```

### 快捷类型别名

| float | double | 含义 |
|-------|--------|------|
| `Matrix<float,3,3>` | -- | 3x3 float 矩阵 |
| `Vector3f` | `Vector3d` | 三维向量 |
| `SquareMatrix3f` | `SquareMatrix3d` | 3x3 方阵 |
| `SquareMatrix4f` | `SquareMatrix4d` | 4x4 方阵 |
| `SquareMatrix6f` | `SquareMatrix6d` | 6x6 方阵 (EKF 协方差) |
| `Eulerf` | `Eulerd` | 欧拉角 |
| `Dcmf` | `Dcmd` | 旋转矩阵 |
| `Quatf` | `Quatd` | 四元数 |

---

## Matrix\<T,M,N\> -- 通用矩阵

### 构造

```cpp
Matrix<float, 2, 3> a;                       // 默认：零矩阵
Matrix<float, 2, 3> b(flat_array);           // 从 1D 数组 (行优先)
Matrix<float, 2, 3> c(two_dim_array);        // 从 2D 数组
Matrix<float, 2, 3> d(other_matrix);         // 拷贝构造
auto e = Matrix<float, 2, 3>::identity();    // 单位矩阵
auto f = Matrix<float, 2, 3>::zeros();       // 零矩阵
```

### 元素访问

| 方法 | 签名 | 说明 |
|------|------|------|
| `operator()` | `Type& (i, j)` | 元素访问 (0-based, 行优先) |
| `data()` | `Type*` / `const Type*` | 原始数据指针 (连续内存) |
| `row(i)` | `Type*` | 第 i 行首地址 |
| `rows()` | `constexpr size_t` | 行数 M |
| `cols()` | `constexpr size_t` | 列数 N |

### 初始化

| 方法 | 说明 |
|------|------|
| `setZero()` | 全部清零 (memset) |
| `setAll(val)` | 全部填充为 val |
| `setIdentity()` | 对角线置 1，其余置 0 |
| `identity()` | 静态工厂：返回单位矩阵 |
| `zeros()` | 静态工厂：返回零矩阵 |

### 算术运算

```cpp
// 矩阵 ± 矩阵 (同尺寸)
C = A + B;    C = A - B;    C = -A;

// 矩阵乘法 (MxN * NxP -> MxP)
C = A * B;

// 逐元素乘除 (Hadamard)
C = A.emult(B);    C = A.edivide(B);

// 标量运算
C = A + s;    C = A - s;    C = A * s;    C = s * A;    C = A / s;

// 复合赋值
A += B;   A -= B;   A *= B;   A += s;   A -= s;   A *= s;   A /= s;
```

### 矩阵属性

| 方法 | 返回值 | 说明 |
|------|--------|------|
| `norm()` | `Type` | Frobenius 范数 |
| `norm_squared()` | `Type` | 范数平方 (避免 sqrt) |
| `transpose()` / `T()` | `Matrix<T,N,M>` | 转置 |
| `isEqual(a, b, eps)` | `bool` (静态) | 逐元素带容差比较 |
| `operator==` / `!=` | `bool` | 使用默认容差 1e-5 |

### 行列操作

| 方法 | 说明 |
|------|------|
| `swapRows(r1, r2)` | 交换第 r1 和第 r2 行 |
| `swapCols(c1, c2)` | 交换第 c1 和第 c2 列 |
| `slice<P,Q>(row, col)` | 提取 PxQ 子矩阵零拷贝视图 |

### 数据导出

| 方法 | 说明 |
|------|------|
| `copyTo(dst[M*N])` | 行优先拷贝到 1D 数组 (memcpy) |
| `copyToColumnMajor(dst[M*N])` | 列优先拷贝到 1D 数组 |

### 调试

| 方法 | 说明 |
|------|------|
| `print()` | 打印到 stdout (栈缓冲, 无堆分配) |
| `write_string(buf, n)` | 格式化写入用户提供的缓冲区 |

---

## Vector\<T,M\> -- 列向量

继承 `Matrix<Type, M, 1>`，添加向量专属操作。

### 构造

```cpp
Vector<float, 3> v;                          // 默认：零向量
Vector<float, 3> v(arr);                     // 从 M 元素数组
Vector<float, 3> v(matrix_3x1);              // 从 Mx1 矩阵隐式转换
```

### 单索引访问

```cpp
float x = v(0);     // 等同于 v(0, 0)
v(1) = 2.5f;
```

### 向量运算

| 方法 | 返回值 | 说明 |
|------|--------|------|
| `dot(other)` | `Type` | 点积 (内积) |
| `norm()` | `Type` | 欧几里得范数 |
| `norm_squared()` | `Type` | 范数平方 |
| `length()` | `Type` | 同 norm() |
| `length_squared()` | `Type` | 同 norm_squared() |
| `unit()` | `Vector<T,M>` | 返回单位向量 (不修改自身) |
| `normalize()` | `void` | 原地归一化 |

---

## Vector3\<T\> -- 三维向量

继承 `Vector<Type, 3>`。

### 构造

```cpp
Vector3f a;                                  // 零向量 (0,0,0)
Vector3f b(1.0f, 2.0f, 3.0f);               // 三个标量
Vector3f c(vec3);                            // 拷贝
Vector3f d(matrix_3x1);                      // 从 3x1 矩阵隐式转换
```

### 3D 专属运算

| 方法 | 返回值 | 说明 |
|------|--------|------|
| `cross(other)` | `Vector3<T>` | 叉积 axb |
| `operator%(other)` | `Vector3<T>` | 叉积别名 |
| `hat()` | `SquareMatrix<T,3>` | 反对称矩阵 [v]x |
| `skew()` | `SquareMatrix<T,3>` | hat() 的别名 |
| `vee(S)` | `Vector3<T>` (静态) | 从反对称矩阵提取向量 |

```cpp
Vector3f a(1,0,0), b(0,1,0);
Vector3f c = a.cross(b);         // (0,0,1)
auto S = a.hat();                // [[0,0,0],[0,0,-1],[0,1,0]]
Vector3f d = Vector3f::vee(S);   // (1,0,0) -- 逆操作
```

---

## SquareMatrix\<T,M\> -- 方阵

继承 `Matrix<Type, M, M>`。

### 方阵专属运算

| 方法 | 返回值 | 说明 |
|------|--------|------|
| `I()` | `SquareMatrix<T,M>` | 返回逆矩阵 |
| `I(out)` | `void` | 逆矩阵写入 out (避免拷贝) |
| `trace()` | `Type` | 迹 (对角线元素和) |
| `diag()` | `Vector<T,M>` | 提取对角线 |
| `uncorrelateCovariance()` | `void` | 非对角线清零 (EKF 辅助) |
| `identity()` | `SquareMatrix<T,M>` (静态) | 单位矩阵 |

### 逆矩阵算法

| 尺寸 | 算法 |
|------|------|
| 1x1 | `1/a` |
| 2x2 | `(1/det) * [[d,-b],[-c,a]]` |
| 3x3 | 余子式展开 (adjugate / det) |
| >=4x4 | Gauss-Jordan 全选主元消元 |

```cpp
SquareMatrix3f S(arr9);
SquareMatrix3f inv = S.I();              // 逆矩阵
SquareMatrix3f prod = S * inv;           // 应为单位矩阵
float tr = S.trace();                    // 迹
```

---

## Scalar\<T\> -- 标量封装

继承 `Matrix<Type, 1, 1>`，可与普通矩阵表达式混用。

```cpp
Scalar<float> s(3.5f);
float val = s;                           // 隐式转换
s() = 99.0f;                             // 零参数访问
```

---

## Slice\<T,P,Q,M,N\> -- 零拷贝子矩阵

PxQ 窗口视图，指向 MxN 的后备矩阵。**不持有数据** -- 仅存储指针 + 行步长。

```cpp
Matrix<float, 5, 5> M(arr25);
auto s = M.slice<2, 3>(1, 2);          // 2x3 视图, 起始于 (1,2)

s(0,0) = 5.0f;                          // 写穿到 M(1,2)
Matrix<float, 2, 3> copy(s);            // 显式拷贝

s = other_matrix_2x3;                   // 整体赋值 (写穿)
```

> **注意**：Slice 必须在后备矩阵的生命周期内使用，禁止跨函数返回 Slice。

---

## Euler\<T\> -- 欧拉角

继承 `Vector<Type, 3>`，使用 **Body 3-2-1 (Z-Y-X) Tait-Bryan** 约定。

- `(0)` = phi (phi) = roll  -- 绕 X 轴
- `(1)` = th (theta) = pitch -- 绕 Y 轴
- `(2)` = psi (psi) = yaw -- 绕 Z 轴

```cpp
Eulerf e(0.5f, -0.3f, 1.2f);           // roll, pitch, yaw
float r = e.roll();   float p = e.pitch();  float y = e.yaw();
float ph = e.phi();   float th = e.theta(); float ps = e.psi();

Dcmf R = Dcmf::from_euler(e);           // -> 旋转矩阵
Quatf q(e);                             // -> 四元数 (通过构造函数)
```

---

## Dcm\<T\> -- 方向余弦矩阵

继承 `SquareMatrix<Type, 3>`，表示 3D 旋转。默认构造 = 单位矩阵。

### 构造与转换

```cpp
Dcmf R;                                  // 单位矩阵
Dcmf R = Dcmf::from_euler(euler);        // 从欧拉角
Dcmf R = Dcmf::from_quaternion(quat);    // 从四元数

Eulerf e = R.to_euler();                 // -> 欧拉角
Quatf q = R.to_quaternion();             // -> 四元数
```

### 向量旋转

```cpp
Vector3f v_rot = R.rotate(v);            // 旋转
Vector3f v_rot = R * v;                  // 运算符形式
```

### 重正交化

```cpp
R.reorthogonalize();                     // Gram-Schmidt 修正数值漂移
```

---

## Quaternion\<T\> -- 四元数

继承 `Vector<Type, 4>`。**Hamilton 约定**：q = (w, x, y, z)，w 为标量部分。单位四元数 (1,0,0,0) 表示无旋转。

### 构造

```cpp
Quatf q;                                 // 单位四元数 (1,0,0,0)
Quatf q(0.707f, 0.707f, 0, 0);          // 四分量
Quatf q(euler);                          // 从欧拉角
Quatf q(dcm);                            // 从 DCM
Quatf q(src_vec, dst_vec);               // 两向量间的最短旋转
auto q = Quatf::from_axis_angle(axis, angle);  // 从转轴+转角
```

### 四元数代数

| 方法 | 返回值 | 说明 |
|------|--------|------|
| `operator*(q)` | `Quat<T>` | Hamilton 乘法 (组合旋转) |
| `operator*=(q)` | `void` | 原地复合 |
| `conjugate()` | `Quat<T>` | 共轭 (w, -x, -y, -z) |
| `inverse()` | `Quat<T>` | 逆 (等于共轭，若归一化) |
| `inversed()` | `Quat<T>` | 逆的别名 |
| `invert()` | `void` | 原地取逆 |
| `canonicalize()` | `void` | 确保 w >= 0 |

### 向量旋转

```cpp
Vector3f v_rot = q.rotate_vector(v);     // v' = q * v * q^-^1
Vector3f v_rot = q.conjugate(v);         // 别名 (PX4 兼容)
Vector3f v_src = q.conjugate_inversed(v_rot);  // 逆旋转
```

### 运动学

```cpp
Quatf dq = q.derivative(omega);          // dq/dt = 0.5*q*[0, w] (机体角速度)
Quatf dq = q.derivative2(omega);         // 世界系角速度
```

### 姿态转换

| 方法 | 返回值 | 说明 |
|------|--------|------|
| `to_dcm()` | `Dcm<T>` | -> 旋转矩阵 |
| `to_euler()` | `Euler<T>` | -> 欧拉角 |
| `to_axis_angle(axis, angle)` | `void` | -> 转轴 + 转角 |

### 静态工厂

| 方法 | 返回值 | 说明 |
|------|--------|------|
| `from_dcm(R)` | 写入 `Quat<T>&` | DCM -> 四元数 |
| `from_euler(e)` | 写入 `Quat<T>&` | 欧拉角 -> 四元数 |
| `from_axis_angle(axis, angle)` | `Quat<T>` | 转轴+转角 -> 四元数 |

---

## 数学工具函数

`#include "math.hpp"` 或通过 `matrix_for_mcu.hpp` 引入。

### 常量

| 常量 | 类型 | 值 |
|------|------|-----|
| `PI_F` | float | pi |
| `PI_2_F` | float | pi/2 |
| `TWO_PI_F` | float | 2pi |
| `PI_DIV_180_F` | float | pi/180 |
| `_180_DIV_PI_F` | float | 180/pi |
| `PI_D` 等 | double | 对应双精度版本 |

### 角度包裹

```cpp
float a = wrap_pi(4.0f);       // 映射到 [-pi, pi)
float b = wrap_2pi(7.0f);      // 映射到 [0, 2pi)
float c = wrap_180(200.0f);    // 映射到 [-180, 180)
float d = wrap_360(-90.0f);    // 映射到 [0, 360)
```

### 浮点比较

```cpp
bool eq = isEqualF(a, b);           // 默认容差 1e-5
bool eq = isEqualF(a, b, 1e-4f);    // 自定义容差
bool eq = matrixIsEqual(ptr1, ptr2, count, eps);  // 数组比较
```

### 约束与符号

```cpp
float v = constrain(x, 0.0f, 1.0f);  // 限幅
float m = max(a, b);                 // 取大
float n = min(a, b);                 // 取小
float s = sign(x);                   // +1 / -1 / 0
float sn = signNoZero(x);            // +1 / -1 (永远不会返回0)
```

### 角度转换

```cpp
float rad = radians(180.0f);         // -> pi
float deg = degrees(PI_F);           // -> 180.0
```

---

## C API 桥接

```c
/* Cpu0_Main.c -- 从 C 代码调用 C++ 矩阵库 */

#include "matrix_for_mcu/cpp2c_api.h"

void core0_main(void)
{
    /* 快速自检 (上电时调用) */
    if (matrix_quick_self_check() != 0) {
        /* 自检失败 -> 安全状态 */
        while(1) {}
    }

    /* 完整测试套件 */
    matrix_test_run_all();

    /* 获取结果 */
    int passed = matrix_test_get_passed();  // 193
    int failed = matrix_test_get_failed();  // 0

    while(1) {}
}
```

| C API 函数 | 返回值 | 说明 |
|-----------|--------|------|
| `matrix_quick_self_check()` | 0=通过 | 4 项快速检查 (适合上电自检) |
| `matrix_test_run_all()` | 0=全部通过 | 运行全部 193 项测试 |
| `matrix_test_get_total()` | int | 总测试数 |
| `matrix_test_get_passed()` | int | 通过数 |
| `matrix_test_get_failed()` | int | 失败数 |

---

## 平台适配说明

### AURIX 嵌入式特性

| 特性 | 设计选择 |
|------|---------|
| 内存分配 | **零堆分配** -- 全部存储为 `Type _data[M*N]` 成员数组 |
| 异常 | **不使用** -- 无 try/catch/throw |
| RTTI | **不使用** -- 无 dynamic_cast/typeid |
| STL | **不依赖** -- 无 `<vector>` `<algorithm>` `<type_traits>` |
| 全局对象 | **无** -- 所有默认构造为平凡初始化 |
| 打印缓冲 | **栈分配** -- `static_assert(BUF_SIZE <= 1024)` 保护 |

### 存储布局

- `Type _data[M * N]` -- 一维行优先连续存储
- `element(i, j)` -> `_data[i * N + j]`
- `memcpy` / `memset` 友好
- `data()` 零开销直接返回 `Type*` 指针

### TASKING 编译器

```bash
cctc --c++14 --iso=99 --language=+volatile --fp-model=3 -Ctc26xb
```

- `_io_putc()` 用于 printf 重定向 (非 `_write()`)
- `IFX_INTERRUPT` 宏自动安装向量表 (无需手动 `installInterruptHandler`)
- 全局 C++ 构造函数需要 `.ctors` 段 (本库不产生)

### 与 SeekFree / iLLD 共存

矩阵库为纯头文件 C++ 模板，通过 `cpp2c_api.h` 暴露 C 接口，可无缝集成到已有的 C 工程中。参见 `logger/uart_logger.h` 了解 UART printf 重定向方案。

---

## EKF2 -- 误差状态扩展卡尔曼滤波器

`#include "ekf/ekf.hpp"`

严格遵循 **PX4 EKF2 误差状态 (indirect / error-state) 架构**实现的嵌入式 EKF 框架。

### 误差状态 EKF vs 直接 EKF

| | 直接 EKF | PX4 误差状态 EKF |
|---|---|---|
| 状态向量 | 物理状态 x | **标称状态** x (全非线性动力学) |
| 协方差 | Cov(x) | Cov(**dx**) -- 误差状态协方差 (绕零线性化) |
| 姿态误差 | dq (4D, 有约束) | **dth** (3D 旋转向量, 无约束) |
| 线性化点 | 当前估计 (可能很大) | **恒为零** (误差始终小) |
| 更新后 | x += dx | x = x ? dx, 然后 **dx 隐式归零** |

### 架构

```
ekf2_core.hpp          EKF2<Type, N>             误差状态 EKF 核心
    │                   predict(f, Phi, Q)         标称状态传播 + 误差协方差传播
    │                   update<M>(z, h, H, R)     误差空间卡尔曼增益 + Joseph 更新
    │                                            更新后调用方需重归一化姿态四元数
    │
    └── ekf2_attitude.hpp
        EKF2Attitude<Type>                       7 态四元数姿态 EKF
          predict(gyro, dt, ...)                 指数映射四元数传播 + Phi 矩阵
          updateAccel(accel, ...)                H = [skew(h) | 0] 量测雅可比
          updateMag(mag, ref, ...)               (同上结构)
          getQuat() / getGyroBias()              姿态/偏差提取
```

### EKF2\<Type, N\> -- 误差状态核心

```cpp
ekf2::EKF2<float, 24> ekf;                     // 24 态 EKF2
ekf.x = x0;   ekf.P = P0;

// 预测步
ekf.predict(f_nominal, Phi_error, Q_error);    // f=标称状态, Phi=误差转移矩阵, Q=误差过程噪声

// 更新步
ekf.update<3>(z, h_pred, H_error, R_error);    // M=量测维度
```

| 方法 | 说明 |
|------|------|
| `predict(f, Phi, Q)` | 标称状态传播 + 误差协方差 P=Phi.P.Phi^T+Q |
| `update<M>(z, h, H, R)` | 误差空间更新: dx=K(z-h), x+=dx, Joseph 协方差 |
| `reset(x0, P0)` | 重置标称状态和误差协方差 |

### EKF2Attitude\<Type\> -- 7 态姿态估计

**标称状态** (7): `[qw, qx, qy, qz, gbx, gby, gbz]`
**误差状态** (7，但姿态是3D旋转向量): `[dthx, dthy, dthz, dgbx, dgby, dgbz]`

**预测** -- 指数映射四元数传播:
```
w_corr = w_meas - gb
q' = q (*) exp(0.5.w_corr.dt)         ← 准确的大角度旋转
gb' = gb
Phi = 误差状态转移矩阵 (7x7, 来自线性化误差动力学)
```

**加计更新** -- 误差空间雅可比:
```
h(q) = R(q)^T.[0,0,g]                ← 预测重力方向
H = [skew(h) | 03?3]                 ← 3x7, 对旋转向量的导数
更新后: 四元数部分自动重归一化
```

**用法**:
```cpp
ekf2::EKF2Attitude<float> att;
att.init(q0, P0);

// 每个 IMU 周期
att.predict(gyro, dt, gyro_noise, bias_noise);

// 低振动时
att.updateAccel(accel, accel_noise);

// 磁力计可用时
att.updateMag(mag, mag_ref, mag_noise);

Quatf q = att.getQuat();            // 已归一化
```

### PX4 EKF2 架构对照

| 设计要素 | PX4 EKF2 | 本实现 | 一致性 |
|---------|---------|--------|:---:|
| 滤波器形式 | 误差状态 (indirect) | 误差状态 | ? |
| 状态表示 | 标称 + 误差 (隐式) | 标称 + 误差 (隐式) | ? |
| 姿态传播 | 指数映射 `q(*)exp(w.dt/2)` | 指数映射 (含小角 Taylor) | ? |
| 协方差空间 | 误差空间 | 误差空间 | ? |
| 误差转移矩阵 Phi | 线性化误差动力学 | 线性化误差动力学 | ? |
| 加计量测雅可比 | `H = [skew(h) \| 0]` | 同 | ? |
| Joseph 协方差 | 简化 `P=(I-KH)P` | **Joseph 稳定形式** | ? 增强 |
| 四元数重归一化 | 每次更新后 | 每次更新后 | ? |
| 状态维度 | 16/24 (配置) | 模板参数 N | ? |
| 陀螺零偏估计 | ? | ? | ? |
| 在线标定 | 加计/磁力计内参 | 按需扩展 | -- |

---

## 与 PX4 原版 Matrix 库的差异

### 已实现的 PX4 核心类型

| PX4 类型 | matrix_for_mcu | 备注 |
|----------|:---:|------|
| `Matrix<Type, M, N>` | ? | 完整实现 |
| `SquareMatrix<Type, M>` | ? | 含逆矩阵 (1x1~4x4 闭式 + Gauss-Jordan) |
| `Vector<Type, M>` | ? | 含 dot / norm / normalize / unit |
| `Vector2<Type>` | ? | 未实现，可直接用 `Vector<Type,2>` |
| `Vector3<Type>` | ? | 含 cross / hat / vee / operator% |
| `Vector4<Type>` | ? | 未实现，可直接用 `Vector<Type,4>` |
| `Scalar<Type>` | ? | 完整实现 |
| `Quaternion<Type>` | ? | Hamilton 乘法 / 旋转 / 导数 / 姿态转换 |
| `Dcm<Type>` | ? | Euler/Quat 互转 / 向量旋转 / 重正交化 |
| `Euler<Type>` | ? | Body 3-2-1，命名访问 roll/pitch/yaw |
| `AxisAngle<Type>` | ? | 通过 `Quaternion::from/to_axis_angle()` 替代 |
| `Slice<Type,P,Q,M,N>` | ? | 零拷贝指针+stride，写穿语义 |
| `Dual<Type>` | ? | 自动微分类型，暂不需要 |
| `LeastSquaresSolver` | ? | QR Householder 最小二乘，按需添加 |
| `PseudoInverse` | ? | Moore-Penrose 伪逆，按需添加 |

### 已实现的 PX4 工具

| PX4 文件 | matrix_for_mcu | 备注 |
|----------|:---:|------|
| `helper_functions.hpp` | ? `math.hpp` | wrap_pi / isEqualF / constrain / sign / radians |
| `stdlib_imports.hpp` | ? | C 库导入，改用 `<stddef.h>` 保证 TASKING 兼容 |
| `filter.hpp` | ? | kalman_correct，按需添加 |
| `integration.hpp` | ? | RK4 积分器，按需添加 |

### API 命名差异

| 功能 | PX4 | matrix_for_mcu | 原因 |
|------|-----|---------------|------|
| DCM 重正交化 | `renormalize()` | `reorthogonalize()` | 更准确描述算法 (Gram-Schmidt) |
| 四元数取逆 | `inversed()` | `inverse()` / `inversed()` | 两个名字都支持 |

### 实现差异

| 项目 | PX4 | matrix_for_mcu | 原因 |
|------|-----|---------------|------|
| 内部存储 | `Type _data[M][N]` (二维数组) | `Type _data[M * N]` (一维数组) | memcpy 友好、C API 直传、更好的缓存局部性 |
| 构造/赋值/拷贝 | 逐元素循环 | `memcpy` 批量复制 | 性能优化 |
| 逐元素运算 | 双重循环 | 单层 `for (k=0; k<M*N; ++k)` | 编译器更易向量化 |
| `print()` | `new char[]` (堆分配) | `char buf[BUF_SIZE]` (栈分配) | AURIX 堆仅 2KB |
| `size_t` 来源 | `<cstddef>` -> `std::size_t` | `<stddef.h>` -> `::size_t` | TASKING cctc 兼容 |
| 逆矩阵派发 | `if (M == 1) ... else if ...` | `detail::InverseHelper<T,M>` 模板特化 | 避免 `if constexpr`，C++14 安全 |
| `_data` 可见性 | `protected` | `public` | 跨模板实例访问需要 (Matrix<M,N>访问Matrix<N,P>) |
| `_io_putc()` | PX4 不涉及（运行在 NuttX） | TASKING 编译器用 `_io_putc()` 而非 `_write()` | AURIX 平台差异 |
| 全局 C++ 对象 | NuttX 有完整的 CRT 初始化 | 禁止非平凡构造的全局对象 | TASKING 链接器缺少 `.ctors` |

### 典型用法对比

```cpp
// ===== PX4 =====                         // ===== matrix_for_mcu =====
#include <matrix/math.hpp>                 #include "matrix_for_mcu.hpp"
using namespace matrix;                    using namespace matrix;

// 构造
Matrix<float, 3, 3> A(data);              Matrix<float, 3, 3> A(data);
Vector3f v(1, 0, 0);                      Vector3f v(1, 0, 0);

// 运算 -- 完全一致
auto C = A * v;                           auto C = A * v;
auto inv = SquareMatrix3f(A).I();         auto inv = SquareMatrix3f(A).I();
Quatf q(euler);                           Quatf q(euler);
auto v_rot = q.conjugate(v);              auto v_rot = q.rotate_vector(v);

// PX4 独有功能（matrix_for_mcu 未实现）
AxisAnglef aa(axis, angle);               auto q = Quatf::from_axis_angle(axis, angle);
Vector2f pos(x, y);                       Vector<float, 2> pos; pos(0)=x; pos(1)=y;
Dual<float> d(3.0f, 1.0f);               // 未实现
```

---

## 文件清单

```
matrix_for_mcu/
├── README.md                  ← 本文档
├── matrix_for_mcu.hpp         ★ 总头文件 (用户只需 include 此文件)
├── stdlib_imports.hpp          C 标准库导入 + MATRIX_ASSERT 宏
├── math.hpp                    数学常量 + 自由函数
├── Matrix.hpp                  核心矩阵模板
├── Slice.hpp                   零拷贝子矩阵视图
├── Vector.hpp                  列向量
├── Vector3.hpp                 3D 向量 (叉积/hat/vee)
├── Scalar.hpp                  1x1 标量
├── SquareMatrix.hpp            方阵 (逆矩阵/迹/对角线)
├── Euler.hpp                   欧拉角
├── Dcm.hpp                     旋转矩阵
├── Quaternion.hpp              四元数 (含 Dcm 延迟定义)
├── matrix_test.cpp             测试套件 (193 项)
├── cpp2c_api.h / .cpp          C 桥接 API
└── test_c_api.c                 C API 示例驱动
```
