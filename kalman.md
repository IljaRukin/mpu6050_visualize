# How the orientation and position estimates work

This is a rough, implementation-level description of what the visualizer does
with the raw serial samples.  The goal is not a formal derivation; it is enough
to understand why the box stays level, why yaw drifts, why the path is held
still when the board is rotated, and why position is only a relative estimate.

The firmware streams raw gyroscope and accelerometer values:

```
dt_ms  gx gy gz [deg/s]  ax ay az [g]  [mx my mz [uT]]
```

The gyro values are **not** bias-corrected on the board any more, so the
visualizer estimates and removes the offset itself.

There are two separate estimators:

1. `QuaternionEKF` in `imu_viz/kalman.py` estimates **orientation**.
2. `PositionTracker` in `imu_viz/position.py` estimates **position** from the
   linear acceleration and the orientation.

Both run on every sample; the GUI only decides what to display.

---

## 1. Orientation: quaternion error-state EKF

### State

Orientation is a unit quaternion `q` that rotates a vector from the sensor
(body) frame into the world frame.  The filter keeps a 3x3 covariance `P` of a
small rotation error `dtheta` in the body frame.  Using an error state instead
of a four-element quaternion covariance avoids the problem that quaternion
components are not independent.

Conventions: world Z points up, gravity is `[0, 0, +1] g` in the world frame.
The accelerometer measures specific force, which at rest is `+1 g` pointing up.

### Prediction (gyroscope)

For a gyro sample `omega` in rad/s and timestep `dt`:

```
omega_corrected = omega - gyro_bias
q <- q (x) exp(0.5 * omega_corrected * dt)
P <- F P F^T + Q
```

`F` is the body-frame error transition, approximately
`I - skew(omega_corrected) * dt`.  `Q` grows the uncertainty with gyro noise.
This step is fast and smooth but integrates any gyro bias, so it drifts.

### Correction (accelerometer)

At rest the normalized accelerometer vector is the measured "up" direction in
the body frame.  The filter predicts that direction from the current
orientation:

```
h = R(q)^T * [0, 0, 1]
z = accel / |accel|
```

The innovation `z - h` is used with the standard EKF update (Jacobian
`H = skew(h)`, measurement noise `R`) to produce a small rotation correction.
Two important details:

- **Dynamic motion is down-weighted.**  When `|accel|` is far from the resting
  magnitude, the accelerometer is measuring linear acceleration as well as
  gravity, so `R` is inflated.  A hand shake therefore does not tip the box.
- **Yaw is unobservable.**  Gravity cannot distinguish rotations about
  itself.  The component of the correction parallel to `h` is removed:

  ```
  dtheta -= h * dot(h, dtheta)
  ```

  This keeps roll and pitch locked to gravity while yaw is left to the gyro.
  That is why the MPU-6050 and MPU-6500 yaw drifts slowly.

A correction is also clamped to a maximum angle so that a single bad sample
cannot flip the orientation.

### Gyro bias estimation

Because the firmware prints raw gyro values, `QuaternionEKF` learns the bias
from quiet data:

- Keep sliding windows of the last `bias_window` gyro and accelerometer
  samples.
- A window is accepted when the accelerometer magnitude is near its normal
  resting value and is stable, and the per-axis gyro standard deviation is
  small.  Rotation produces a much larger gyro spread, so it is rejected.
- The mean gyro value of an accepted window is the measured bias.  The first
  accepted window sets the bias directly; later ones blend toward it with
  `bias_blend`.
- A single update larger than `bias_max_step` is rejected as likely sustained
  rotation rather than a bias change.

`reset_bias()` starts this over, and `set_gyro_bias()` sets a manual value (in
deg/s, used by the **Calibrate gyro** button).  Once the bias is known it is
subtracted in the prediction step, in the raw gyro integration used when the
filter is bypassed, and in the gyro input to the position tracker.

### Optional magnetometer yaw correction (MPU-9250)

An AK8963 adds `mx my mz`.  When the user enables **Fuse magnetometer (yaw)**:

1. The first sample captures the horizontal magnetic heading, expressed in the
   world frame with the current orientation, as a reference.  This is why
   enabling the switch does not make the view jump.
2. For later samples the world-frame horizontal direction of the field is
   compared with that reference.  The signed angle between them is the yaw
   error.
3. A small world-frame yaw rotation removes part of that error each step.  The
   gain is converted to a per-step value with `1 - exp(-gain * dt)` so the
   smoothing does not depend on the sample rate, and the correction is clamped.
4. Samples whose field magnitude has changed significantly from the reference
   are ignored, because a nearby magnet or metal object would otherwise drag
   yaw around.

The reference is relative to the pose when fusion was enabled, not absolute
magnetic north.  The correction is deliberately gentle: the magnetometer is
noisy and is not hard/soft-iron calibrated here, so it stabilizes yaw rather
than driving the full orientation.

---

## 2. Position: dead reckoning with zero-velocity updates

A 6-DoF IMU cannot measure position.  We integrate linear acceleration twice,
which is inherently unstable, so the tracker spends most of its effort
deciding when **not** to integrate.

### Removing gravity in the body frame

Naively rotating the full specific force into the world frame and subtracting
`1 g` multiplies small tilt errors by `1 g`, producing large fake
accelerations.  Instead the tracker keeps its own gravity direction in the
body frame, propagated with the bias-corrected gyro:

```
d(gravity_body)/dt = -omega x gravity_body
```

It subtracts that from the normalized accelerometer:

```
linear_body = accel / accel_reference - gravity_body
```

and only then rotates the small result into the world frame:

```
acceleration_world = R(q) * linear_body * 9.81
```

`accel_reference` is learned because real accelerometers are rarely calibrated
to exactly `1 g` (this board reads about `1.11 g`).

The gravity direction is re-levelled toward the accelerometer with a gain that
depends on how close `|accel|` is to the resting magnitude.  Near rest the
accelerometer is pure gravity and is trusted; during strong motion it is not.
A small trust floor keeps a slow correction alive during motion, so a residual
gyro bias cannot build a permanent tilt.

### Zero-velocity detection

The tracker freezes integration (position held, velocity zeroed) when the
sensor looks like it is not translating:

- the accelerometer magnitude stays near the learned resting magnitude,
- that magnitude is not fluctuating much, and
- the measured specific force stays aligned with the gyro-propagated gravity
  direction.

Motion starts when the alignment breaks (linear acceleration) or when the
magnitude fluctuates strongly.  The evidence must persist for `enter_time`
before motion is accepted, so a single bump does not create a path.
Fast rotation in place, where the magnitude still matches rest, is explicitly
treated as zero velocity.  That is why rotating the board does not move the
path.

A motion is also ended only after the residual has been very small for a while,
so the tracker does not chatter between moving and still.

### Startup

The resting magnitude and initial gravity direction are learned from a quiet
window when one exists.  If the board is already being handled, the median
magnitude over the first 1.5 s and the most recent direction are used instead.
This bounds the startup time and prevents the path from freezing at the origin
forever.

### Deadband, leak and limits

Even after gravity removal a small constant offset remains, and integrating it
twice produces metres of drift.  Therefore:

- a soft acceleration deadband (`deadband_g`, about `0.05 g`) removes
  sub-threshold offsets,
- a mild velocity leak damps slow drift while leaving fast hand motion mostly
  untouched,
- speed and acceleration are clamped to plausible limits.

The result is a relative path for a short demonstration, not odometry.  In
**Orientation only** mode the tracker is reset and paused entirely, the path and
acceleration arrow are hidden, and the readouts stop showing movement.

---

## 3. What is displayed

- The box orientation comes from the EKF, or from raw gyro integration when
  the Kalman filter toggle is off.  The filter keeps running in the background,
  so toggling back does not jump.
- Body X/Y/Z arrows show the sensor axes.
- The orange arrow is the world-frame linear acceleration.
- The cyan path is the dead-reckoned position history.
- Gyro values are shown raw; the learned bias is shown separately and is
  already removed internally.
