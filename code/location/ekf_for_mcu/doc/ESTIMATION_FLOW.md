# EKF State Estimation Flow -- UGV Ground Vehicle

## Architecture Overview

Error-State Extended Kalman Filter (ES-EKF), 15-D error state + 16-D nominal state.

```
                    +-----------+
   IMU (gyro+accel) |  Always   |  100-1000 Hz
   -----------------|   ON      |-----------------
                    +-----------+
                                   |
   +-----------+                   |                   +-----------+
   |  Magnet.  |  (optional)       v                   |  Wheel    |  (optional)
   |  3D mag   |------------- EKF2 Core -------------  |  Odom.    |
   |  vector   |   20-100 Hz       |      20-100 Hz    |  1D speed |
   +-----------+                   |                   +-----------+
                                   |
   +-----------+                   |
   |   GNSS    |  (optional)       |
   | pos + vel |   5-20 Hz --------+
   +-----------+
```

### State Definitions

**Nominal State (16-D)** -- propagated nonlinearly:
```
q(w,x,y,z)     attitude quaternion  (Hamilton: body -> NED)
v(n,e,d)       NED velocity [m/s]
p(n,e,d)       NED position [m]  (relative to origin)
gb(x,y,z)      gyro bias [rad/s]
ab(x,y,z)      accel bias [m/s^2]
```

**Error State (15-D)** -- linearised around nominal, covariance in this space:
```
dth(x,y,z)     rotation error [rad]     (3-D rotation vector)
dv(n,e,d)      velocity error [m/s]
dp(n,e,d)      position error [m]
dgb(x,y,z)     gyro bias error [rad/s]
dab(x,y,z)     accel bias error [m/s^2]
```

**Error injection** after each correction:
```
q  = q (*) exp(dth)       (Hamilton product + exponential map)
v  += dv                  (linear addition)
p  += dp
gb += dgb
ab += dab
```
Then error is implicitly reset to zero: `dx = 0`.

### Sensor Configuration (Fusion Mask)

```c
FUSE_GPS_POS     = 1u << 0   // GPS position (3D NED)
FUSE_GPS_VEL     = 1u << 1   // GPS velocity (3D NED)
FUSE_MAG         = 1u << 2   // Magnetometer (3D body-frame vector)
FUSE_WHEEL_ODOM  = 1u << 3   // Wheel odometry (1D body-x speed)

// Default: fusion_mask = 0x00  (pure inertial + gravity correction)
// All on:  fusion_mask = 0x0F  (GPS + Mag + Wheel Odom)
```

---

## 1. Prediction Step (Every IMU Sample)

```
IMU sample arrives:
  da[3] = gyro integral [rad]   (body frame)
  dv[3] = accel integral [m/s]  (body frame)
  dt    = sample period [s]
       |
       v
  [1] Coning/Sculling Compensation (ImuIntegrator)
      - N-sample accumulation with coning (cross-product) and sculling corrections
      - Output: compensated da, dv
       |
       v
  [2] Bias Correction
      da_corrected = da - nominal.gb * dt
      dv_corrected = dv - nominal.ab * dt
       |
       v
  [3] Nominal State Propagation (propagateNominal)
      q' = q (*) exp(da_corrected / 2)           -- exact quaternion integration
      v' = v + R(q) * dv_corrected + g_ned * dt  -- gravity compensation in NED
      p' = p + v * dt + 0.5 * dv_ned * dt        -- trapezoidal position
      gb, ab: constant (modelled via process noise Q)
       |
       v
  [4] Error Covariance Propagation
      Phi = computePhi(q, da_corrected, dt)   -- 15x15 state transition
      Q   = computeQ(params, dt)               -- 15x15 process noise (diagonal)
      P   = Phi * P * Phi^T + Q
       |
       v
  [5] Force P symmetry, clamp negative diagonals
```

### Process Noise (Q matrix)

| Block | Formula | Source |
|-------|---------|--------|
| Q_dth    | gyro_noise^2 * dt | gyro white noise |
| Q_dv     | accel_noise^2 * dt | accel white noise |
| Q_dp     | Q_dv * dt^2 / 3 | velocity integration |
| Q_dgb    | gyro_bias_p_noise^2 * dt | gyro bias random walk |
| Q_dab    | accel_bias_p_noise^2 * dt | accel bias random walk |

### Phi matrix structure (first-order)

```
        dth      dv       dp       dgb      dab
dth   I-[w]xdt    0        0     -I*dt      0
dv       0        I        0       0     -R(q)*dt
dp       0      I*dt       I       0        0
dgb      0        0        0       I        0
dab      0        0        0       0        I
```

Where [w]x is the skew-symmetric matrix of da/dt, and R(q) is the body-to-NED DCM.

---

## 2. Gravity Correction (Always On During Stillness)

The core gravity-based correction uses a three-level cascade through `applyVehicleConstraints()`:

```
After predict():
       |
       v
  stillness_level = still_det.update(gyro_norm, accel_norm, dt)
       |
       +-- level=0 (MOVING):  no constraints, pure IMU prediction
       |
       +-- level=1 (POSSIBLY STILL, <0.3s):  gravity fusion only
       |       |
       |       v
       |   fuseGravity():
       |     z = accel_body                    (3D specific force measurement)
       |     h = R(q)^T * [0, 0, -g]          (predicted gravity in body)
       |     H = [[h]_x | 0_3x12]              (Jacobian, 3x15)
       |     R = 0.01^2 * I_3                  (noise for ICM-42688-P)
       |       |
       |       Effect: direct roll/pitch correction via delta-theta
       |
       +-- level=2 (CONFIRMED STILL, >=0.3s):  full cascade
               |
               +-- fuseGravity()              -- roll/pitch from accel
               +-- fuseZeroVelocity()          -- v = [0,0,0] constrains dv
               +-- fuseZeroAngularRate()       -- omega = [0,0,0] observes dgb
```

### Stillness Detection

Two conditions must both hold:
```
|gyro|  < 0.03 rad/s   (~1.7 deg/s, ICM-42688-P noise ~10-sigma)
||accel| - g| < 0.3 m/s^2  (~30 mg, well above accel noise floor)
```

Must persist for 0.3s before "confirmed still" (ZUPT+ZARU enabled).

### ZUPT (Zero-Velocity Update)

Total 9 scalar constraints per confirmed-still frame:

| Constraint | Measurement | Prediction | Corrects |
|-----------|------------|------------|----------|
| Gravity (3D) | accel_body | R^T * g_ned | dth (roll/pitch) |
| ZUPT (3D) | [0,0,0] | v_nominal | dv, indirectly dth |
| ZARU (3D) | [0,0,0] | gb_nominal | dgb (gyro bias) |

---

## 3. Optional Sensor Fusion

### 3.1 Wheel Odometry (1D forward speed)

```
Measurement model:
  z = wheel_speed_ms                         [m/s]  (body forward speed)
  h = col0(R)^T * v_ned                              (NED velocity -> body x)
    = R(0,0)*vn + R(1,0)*ve + R(2,0)*vd

Jacobian H (1x15):
  dth: [0, -vz_body, vy_body]                       (roll/pitch coupling)
  dv:  [R(0,0), R(1,0), R(2,0)]                     (velocity projection)
  dp/dgb/dab: all zero

Noise: 0.05 m/s (automotive encoder)
Gate:  5.0 (1-DOF chi^2)
```

**Speed-dependent noise adaptation:**
- |speed| >= 0.5 m/s: noise = 0.05 m/s (normal operation)
- |speed| < 0.5 m/s: noise = 0.10 m/s (sparse encoder ticks)
- |speed| < 0.1 m/s: skip fusion (encoder quantization dominates)

### 3.2 Magnetometer (3D magnetic vector)

```
Measurement:  z = mag_body [uT]
Prediction:   h = R(q)^T * mag_ref_ned
Jacobian:     H = [[h]_x | 0_3x12]  (same structure as gravity fusion)
Noise:        mag_xy = 3.0 uT, mag_z = 4.0 uT
Gate:         5.0 (3-DOF chi^2)

Protection:
  - |roll|  > 70 deg OR |pitch| > 70 deg: skip fusion
  - Hard/soft-iron calibration applied before fusion
```

### 3.3 GPS Position + Velocity (3D NED)

```
Position (fuseGpsPos):
  z = GPS lat/lon -> NED position
  h = nominal position [pn, pe, pd]
  H = [0_3x3 | 0_3x3 | I_3 | 0_3x3 | 0_3x3]
  R = max(GPS_accuracy^2, base^2)
  Gate: 5.0 (3-DOF)

Velocity (fuseGpsVel):
  z = GPS NED velocity [vn, ve, vd]
  h = nominal velocity [vn, ve, vd]
  H = [0_3x3 | I_3 | 0_3x3 | 0_3x3 | 0_3x3]
  R = max(sacc^2, base^2)
  Gate: 5.0 (3-DOF)

Quality check:
  - fix_type >= 3 (3D fix)
  - num_sats >= 5
  - pdop <= 10
```

---

## 4. Initialization Flow

```
Power-on
    |
    v
MODE_INIT
    |-- reset nominal state: q=(1,0,0,0), v=0, p=0, gb=0, ab=0
    |-- reset covariance P:  tilt=0.25^2, heading=pi^2, vel=1, pos=100, gb=0.01, ab=0.1
    |
    +--> MODE_TILT_ALIGN
            |
            |-- Each IMU frame: check gyro_norm < still_threshold_rad
            |   accumulate still_timer += dt
            |
            |-- still_timer >= still_duration_s (default 0.5s)?
            |       YES --> MODE_HEADING_ALIGN
            |       NO  --> keep accumulating
            |
            v
    MODE_HEADING_ALIGN
            |
            |-- Compute initial roll/pitch from accelerometer:
            |     roll  = atan2(-ay_body, -az_body)
            |     pitch = -asin(-ax_body / |a|)
            |     Set q = Quat(roll, pitch, yaw=0)
            |     Reset P (re-initialise covariance)
            |
            |-- Immediately advance: MODE_NAVIGATION
            |   (heading/yaw will be aligned by magnetometer
            |    or GPS velocity if/when available)
            |
            v
    MODE_NAVIGATION
            |
            |-- Every IMU frame: predict() + applyVehicleConstraints()
            |-- Optional fusion (if configured): GPS, Mag, Wheel Odom
            |
            v
    MODE_FAULT (if covariance blow-up or persistent gate rejection)
            |-- Predict only, no fusion
            |-- Recover when covariance stabilises
```

---

## 5. State Machine

```
                    +------+
                    | INIT |
                    +--+---+
                       | reset EKF
                       v
                 +-----+------+
                 | TILT_ALIGN |  <-- accel -> gravity -> roll/pitch
                 +-----+------+
                       | still for 0.5s
                       v
               +-------+--------+
               | HEADING_ALIGN  |  <-- auto-advance to NAV
               +-------+--------+
                       |
                       v
                 +-----+------+
                 | NAVIGATION |  <-- full EKF with all sensors
                 +-----+------+
                       | covariance blow-up
                       v
                 +-----+------+
                 |   FAULT    |  <-- predict only, auto-recover
                 +------------+
```

---

## 6. Parameter Tuning Guide (ICM-42688-P)

### IMU Noise (from datasheet)

| Parameter | Value | Source |
|-----------|-------|--------|
| gyro_noise | 0.005 rad/s | 2.8 mdps/rtHz * sqrt(ODR) |
| accel_noise | 0.03 m/s^2 | 70 ug/rtHz * sqrt(ODR) |
| gyro_bias_p_noise | 0.00003 rad/s/sqrt(s) | 3.5 deg/hr bias instability |
| accel_bias_p_noise | 0.0005 m/s^2/sqrt(s) | 40 ug bias instability |

### Stillness Detection

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| still_threshold_rad | 0.03 rad/s | ~10x gyro noise floor |
| GRAVITY_STILL_THRESH | 0.3 m/s^2 | ~10x accel noise floor |
| required_time | 0.3 s | urban vehicle braking time |

### Gravity / ZUPT / ZARU Noise

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| GRAVITY_FUSE_NOISE | 0.01 m/s^2 | accel noise floor at rest |
| ZUPT_NOISE | 0.01 m/s | velocity IS zero when still |
| ZARU_NOISE | 0.001 rad/s | angular rate IS zero when still |

### Wheel Odometry Noise

| Parameter | Value | Condition |
|-----------|-------|-----------|
| Nominal | 0.05 m/s | speed >= 0.5 m/s |
| Low-speed | 0.10 m/s | speed < 0.5 m/s |
| Skip threshold | 0.1 m/s | below this, skip fusion |

### Innovation Gates (Chi-Squared)

| Parameter | DOF | Gate | P(accept) |
|-----------|-----|------|-----------|
| gate_pos/vel/mag/gravity | 3 | 5.0 | 99.9% |
| gate_wheel_odom | 1 | 5.0 | 97.5% |

---

## 7. Typical Data Flow (Example: UGV with Wheel Odom + GPS)

```
Time  IMU(1kHz)     Wheel(50Hz)    GPS(10Hz)     EKF Action
----  ----------     -----------    ---------     ----------
0.0   da,dv#1                                    predict #1, still detected
0.1   da,dv#2       speed=0.0                    predict #2, gravity fusion
0.2   da,dv#3                                    predict #3, gravity fusion
0.3   da,dv#4       speed=0.0                    predict #4, confirmed still
                                                  -> gravity + ZUPT + ZARU
0.5   da,dv#5                       pos,vel      predict #5, GPS pos+vel fusion
      ...                                         gravity + ZUPT (still)
1.0   ...            speed=0.5                    vehicle starts moving
      ...                                         gravity fusion only (gyro>0)
2.0   da,dv#21       speed=3.2      pos,vel      predict + wheel odom + GPS
      ...                                         (moving, no stillness)
```

---

## 8. Stack Memory Budget

| Component | Size |
|-----------|------|
| NominalState (q+v+p+gb+ab) | ~64 B |
| Covariance P (15x15 float) | 900 B |
| ImuIntegrator state | ~80 B |
| ControlBlock (gates, health, mode) | ~200 B |
| StillnessDetector | ~16 B |
| ImuSample (stack temporary) | ~64 B |
| fuseInnovation temporaries (3D) | ~2 KB |
| **Total peak** | **~3.5 KB** |

All matrices use stack allocation. No heap usage.
