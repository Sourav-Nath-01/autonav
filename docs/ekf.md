# EKF sensor fusion (wheel odometry + IMU)

Code: [`ekf.hpp`](../src/autonav_core/include/autonav_core/ekf.hpp), [`ekf.cpp`](../src/autonav_core/src/ekf.cpp) · Tests: [`test_ekf.cpp`](../src/autonav_core/test/test_ekf.cpp)

## Why fuse at all?

| Sensor | Good at | Bad at |
|---|---|---|
| Wheel encoders | Linear velocity `v` | Turn rate `ω`: wheel slip and an inaccurate wheel-base error grow without bound |
| Gyroscope (IMU) | Turn rate `ω` | Doesn't measure `v` at all; has a slowly drifting bias |

Each sensor covers the other's weakness. The EKF weights each one by its noise covariance.

## State and motion model

State: **x** = [x, y, θ, v, ω]ᵀ: pose in the `odom` frame plus body velocities.

Constant-velocity unicycle model, first-order integration over Δt:

```
x' = x + v·cos θ·Δt        v' = v
y' = y + v·sin θ·Δt        ω' = ω
θ' = θ + ω·Δt
```

Jacobian F = ∂f/∂x, evaluated at the *previous* state:

```
    ⎡1  0  −v·sinθ·Δt   cosθ·Δt   0 ⎤
    ⎢0  1   v·cosθ·Δt   sinθ·Δt   0 ⎥
F = ⎢0  0   1           0         Δt⎥
    ⎢0  0   0           1         0 ⎥
    ⎣0  0   0           0         1 ⎦
```

Prediction: **P** ← F P Fᵀ + Q, with Q = diag(q)·Δt. Most of the process noise sits on `v` and `ω` because
the model assumes constant velocity, so any real acceleration appears as process noise.

## Measurement models

Velocities are part of the state, so **every measurement model is linear** (H is a constant selection matrix).
Only the motion model is non-linear, which is the "extended" part.

| Update | z | H selects | Notes |
|---|---|---|---|
| `updateWheelOdometry` | [v, ω] | v, ω | ω gets a large variance: wheel slip |
| `updateGyro` | ω | ω | small variance |
| `updateYaw` | θ | θ | innovation wrapped to (−π, π] |
| `updatePose` | [x, y, θ] | x, y, θ | e.g. from the particle filter |

## Update step and implementation details

```
y = z − H x                     (angular components wrapped)
S = H P Hᵀ + R
K = P Hᵀ S⁻¹                    (computed with an LDLT solve, never an explicit inverse)
x ← x + K y
P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ     (Joseph form)
```

Design decisions worth explaining in an interview:

1. **Angle wrapping of the innovation.** Measuring −3.13 rad while estimating +3.13 rad is a 0.02 rad error,
   not 6.26. Without wrapping the filter makes a huge wrong correction (`YawInnovationIsWrappedAroundPi`).
2. **Joseph form.** The short form `(I − KH)P` loses symmetry and positive-definiteness to rounding over thousands of
   updates. Joseph form stays symmetric PSD (`CovarianceStaysSymmetricPositiveDefinite`, 5000 steps).
3. **Solve instead of invert.** `K = (S⁻¹ H P)ᵀ` via LDLT is cheaper and numerically safer than `S.inverse()`.
4. **Mahalanobis gating.** A measurement is rejected if yᵀS⁻¹y exceeds the 99 % χ² bound for its dimension
   (6.63 / 9.21 / 11.34 for 1 / 2 / 3 DoF). This protects against wheel-slip spikes (`RejectsOutliersWithMahalanobisGate`).

## Evidence

`GyroFusionBeatsWheelDeadReckoning` simulates 30 s of driving. The wheel ω has a 10 % scale error plus a 0.02 rad/s
bias, which is what a wrong wheel-base calibration does. Integrating the wheels alone ends > 0.4 rad off in heading.
The EKF stays < 0.05 rad off, with less than a third of the position error.

## Limitations and next steps

- **x and y are not observable** from rate sensors alone, so their variance grows without bound. That's expected: the
  EKF gives a smooth, locally accurate `odom → base_link`; the particle filter supplies the global `map → odom` correction.
- First-order integration. Exact arc integration would be more accurate at large Δt.
- No gyro-bias state. Adding `b_g` as a 6th state makes it observable whenever the wheels report ω ≈ 0.
- Planar only. A legged robot needs full 3D: an error-state EKF on SO(3), fusing leg kinematics with the IMU.

## Questions to be ready for

- *EKF vs UKF?* The UKF avoids Jacobians and handles strong non-linearity better. Here the non-linearity is mild
  (one sin/cos) and the Jacobian is trivial, so the EKF is cheaper and accurate enough.
- *Q too small?* The filter becomes over-confident, ignores measurements and lags behind real accelerations.
  *Q too large?* The output gets noisy because it trusts each measurement too much.
- *How do you pick R?* Record the sensor while stationary and use the variance, or take it from the datasheet; then
  check the filter is *consistent*: normalised innovations should follow χ².
