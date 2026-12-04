# Objective
visualizing of 6dof imu (mpu6050) data \
additionally derived and implemented kalman filter

The live visualizer also works with the MPU-6500 (6-axis) and MPU-9250
(9-axis, including the AK8963 magnetometer when present).

## Live 3D visualizer (Python GUI)

Reads the serial stream from either bundled sketch (`mpu6050/mpu6050.ino` or
`mpu9250/mpu9250.ino`), fuses gyroscope and accelerometer data with a
quaternion (error-state) Kalman filter and shows the sensor orientation plus a
dead-reckoned position path live in an interactive 3D view.  The MPU-9250
sketch also prints magnetometer data when an AK8963 is detected; those columns
are parsed, displayed, and can optionally be fused to correct yaw drift.

### Install

```powershell
pip install -r requirements.txt
```

### Run

```powershell
# pick a serial port in the GUI
python run_visualizer.py

# try it without hardware (simulated sensor)
python run_visualizer.py --demo

# connect to a known port immediately
python run_visualizer.py --port COM3 --baud 115200
```

In the GUI:

- **Connect** opens the selected serial port (or the simulated sensor).
- **Kalman filter** toggle switches between the fused estimate and raw gyro
  integration.  It can be flipped live; the filter keeps running in the
  background so switching back does not jump.
- **Fuse magnetometer (yaw)** is selectable once an MPU-9250 magnetometer is
  detected.  When enabled, the tilt-compensated magnetic heading slowly
  corrects gyro yaw drift.  The heading reference is captured when you turn it
  on, so the view does not jump.  It stays off by default and is disabled for
  6-axis boards.
- **Orientation only** hides the path, the acceleration arrow and all movement
  readouts, and pauses/resets the position tracker so only the sensor
  orientation is shown.
- **Reset position & orientation** clears the path, zeroes position/velocity
  and re-levels the orientation (yaw = 0).
- **Calibrate gyro (hold still)** averages 2 s of gyro data and sets the bias
  manually.  A bias is also estimated automatically from quiet windows, so this
  button is only needed if the automatic estimate should be overridden.
- The 3D box is the sensor board, the red/green/blue arrows are its body
  X/Y/Z axes, the orange arrow is the gravity-free linear acceleration in the
  world frame and the cyan line is the travelled path.
- The live panel shows the current position, speed, path length and whether
  the zero-velocity detector considers the sensor still or moving.  It also
  shows whether the input is 6-axis or 9-axis; MPU-9250 magnetometer readings
  are displayed as a field vector in µT and the input label notes when their
  yaw correction is active.  Gyro values are shown raw; the learned bias is
  listed separately and already removed internally.

### Position path

Position is obtained by integrating the linear acceleration twice.  Gravity is
removed in the body frame: the tracker propagates the measured gravity
direction with the gyroscope and subtracts it from the specific force before
rotating the result into the world frame.  That way a small orientation error
only scales the (small) linear acceleration instead of multiplying the full
1 g, which is what used to make a slight rotation shift the path by metres.

The gravity direction is re-levelled from the accelerometer with a weight that
depends on how close the measured magnitude is to its resting value: near rest
it is pure gravity, while a large linear acceleration distorts it.  A small
trust floor keeps the correction alive during motion, so gyro bias cannot build
up a false tilt.  This runs even while the board rotates.

Integration is frozen (zero-velocity update) whenever the sensor is not
translating: the accelerometer magnitude stays near its learned resting value,
and the measured specific force stays aligned with the gyro-propagated gravity
direction.  Motion starts when that alignment breaks or when the magnitude
fluctuates, which is a strong hand-motion cue.  The position is then held and
the velocity is zeroed.  Fast rotation or shaking in place, where the
acceleration magnitude stays at its resting value, is also treated as zero
velocity, so rotating the board does not move the path.

The resting magnitude and initial direction are learned from a quiet window if
one is available, otherwise from 1.5 s of data and the most recent direction.
Real accelerometers are rarely calibrated to exactly 1 g (this one reads about
1.11 g), and the board may be handled as soon as the port opens, so the tracker
never waits forever for a perfectly still start.

A 6-DoF IMU cannot observe position, so the smallest residual bias would still
integrate into metres of drift.  A soft 0.05 g acceleration deadband removes
sub-threshold offsets and a mild velocity leak damps the remaining
low-frequency drift; fast hand motion is barely affected.  The path is a
relative estimate, not an odometry measurement; use the reset button to start a
new one.

### Serial format

Both sketches print one line per sample at 115200 baud:

```
dt_ms  gx gy gz [deg/s]  ax ay az [g]
```

`mpu9250/mpu9250.ino` appends the AK8963 magnetometer when the board has one,
so lines then have ten columns:

```
dt_ms  gx gy gz [deg/s]  ax ay az [g]  mx my mz [uT]
```

The gyro columns are raw: the sketches no longer subtract a bias on the board,
so the visualizer learns it automatically (or from the calibration button).
The MPU-6500 prints the same seven-column format as the MPU-6050, just without
the magnetometer columns.  The reader accepts both formats, ignores startup
banners and malformed lines, and measures `dt` with the host clock rather than
trusting `dt_ms`: the firmware timer on this board advances about twice as fast
as real time, which would otherwise make dead reckoning integrate with a badly
wrong step.  The MPU-9250 sketch currently always prints `0` for `dt_ms`, so
using the host clock is required there as well.

### Filter

`imu_viz/kalman.py` implements a multiplicative extended Kalman filter:

- state: unit quaternion `q` (body -> world) plus a 3x3 body-frame attitude
  error covariance
- gyro bias: the firmware now streams raw gyro values, so the filter learns the
  offset from quiet windows (steady gyro, stable accelerometer magnitude) and
  subtracts it from every sample; manual calibration can override it
- prediction: gyroscope integration, `q <- q (x) exp(0.5 * omega * dt)`
- correction: normalised accelerometer as the gravity direction; samples that
  deviate strongly from 1 g (dynamic motion) get a larger measurement noise
- rotation about the gravity vector is unobservable from the accelerometer
  alone, so that component of the correction is removed; without a
  magnetometer yaw is therefore gyro-driven and drifts slowly (MPU-6050 and
  MPU-6500)
- optional MPU-9250 magnetometer yaw correction: the tilt-compensated magnetic
  heading is compared with the heading captured when fusion is enabled, and a
  slow world-frame yaw correction removes the difference; samples whose field
  magnitude changes significantly are rejected as magnetic disturbances.
  The correction is deliberately gentle because the sketch does not apply
  hard/soft-iron calibration.

See [`kalman.md`](kalman.md) for a walkthrough of the orientation filter, the
gyro-bias estimator, the magnetometer correction and the position tracker.

## visualize_raw_data.ipynb
read out and visualize data from the serial stream, quaternion math and transformations included.

## mpu6050/ and mpu9250/
Arduino sketches that stream raw IMU samples over serial: the MPU-6050 via the
i2cdevlib/DMP setup, and the MPU-6500/MPU-9250 via direct register reads
(including the AK8963 magnetometer when present).

## kalman_filter_basics.ipynb
derivation of kalman filter and visualization in 2D (position px/py and velocity vx/vy with control input ax/ay to stay in circular path)
