"""Quaternion extended Kalman filter for a 6/9-DoF IMU.

Supports the MPU-6050 and MPU-6500 (gyro + accelerometer) and the MPU-9250
(adds the AK8963 magnetometer).  The filter estimates the orientation of the
sensor as a unit quaternion ``q = [w, x, y, z]`` that rotates vectors from the
body frame into the world frame (``v_world = R(q) @ v_body``).

The firmware streams raw gyro values, so the filter also learns and removes the
gyro bias from quiet windows (see ``_update_auto_bias``).

Model
-----
Prediction (gyroscope as control input)::

    q_dot = 0.5 * q (x) [0, omega_body]
    q_k   = normalize(q_{k-1} + q_dot * dt)
    P_k   = F P_{k-1} F^T + Q

Measurement (normalised accelerometer as gravity direction)::

    h(q)  = R(q)^T @ [0, 0, 1]        # gravity "up" seen in the body frame
    z     = a / |a|
    y     = z - h(q)
    q     = normalize(q + K y)
    P     = (I - K H) P (I - K H)^T + K R K^T

Yaw is not observable from accelerometer data alone (the MPU-6050 and
MPU-6500 have no magnetometer), so yaw is driven by the gyroscope and will
slowly drift.  An MPU-9250 also reports magnetometer data; when the optional
yaw correction is enabled, the tilt-compensated magnetic heading slowly removes
that drift.  The filter still keeps roll and pitch locked to gravity, which is
what makes the 3D box stay level in the visualisation.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

GRAVITY = 9.80665  # m/s^2


# ---------------------------------------------------------------------------
# quaternion helpers  (q = [w, x, y, z], Hamilton convention)
# ---------------------------------------------------------------------------
def quat_normalize(q: np.ndarray) -> np.ndarray:
    """Return ``q`` scaled to unit length (safe for near-zero input)."""
    n = np.linalg.norm(q)
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    return q / n


def quat_multiply(q0: np.ndarray, q1: np.ndarray) -> np.ndarray:
    """Hamilton product ``q0 (x) q1``."""
    w0, x0, y0, z0 = q0
    w1, x1, y1, z1 = q1
    return np.array(
        [
            w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1,
            w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1,
            w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1,
            w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1,
        ]
    )


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    """Rotation matrix (body -> world) for a unit quaternion."""
    w, x, y, z = quat_normalize(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def quat_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Quaternion from ZYX / roll-pitch-yaw angles (radians)."""
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return quat_normalize(
        np.array(
            [
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ]
        )
    )


def quat_to_euler(q: np.ndarray) -> tuple[float, float, float]:
    """Roll, pitch, yaw in radians (ZYX convention)."""
    w, x, y, z = quat_normalize(q)
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sin_pitch = np.clip(2 * (w * y - z * x), -1.0, 1.0)
    pitch = np.arcsin(sin_pitch)
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return float(roll), float(pitch), float(yaw)


def quat_from_accel(accel: np.ndarray) -> np.ndarray:
    """Initial orientation (roll/pitch) from a gravity measurement.

    ``accel`` is the raw accelerometer reading in g, pointing "up" when the
    sensor lies flat.  Yaw is set to zero.
    """
    ax, ay, az = np.asarray(accel, dtype=float)
    norm = np.linalg.norm([ax, ay, az])
    if norm < 1e-6:
        return np.array([1.0, 0.0, 0.0, 0.0])
    ax, ay, az = ax / norm, ay / norm, az / norm
    roll = np.arctan2(ay, az)
    pitch = np.arctan2(-ax, np.sqrt(ay * ay + az * az))
    return quat_from_euler(roll, pitch, 0.0)


def quat_increment(omega_rad_s: np.ndarray, dt: float) -> np.ndarray:
    """Quaternion for a constant body-frame rotation ``omega`` over ``dt``."""
    omega = np.asarray(omega_rad_s, dtype=float)
    rate = float(np.linalg.norm(omega))
    angle = rate * dt
    if angle < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    axis = omega / rate
    return np.concatenate(
        ([np.cos(angle / 2.0)], axis * np.sin(angle / 2.0))
    )


def integrate_gyro(
    q: np.ndarray,
    gyro_deg_s: np.ndarray,
    dt: float,
    gyro_bias_rad_s: np.ndarray | None = None,
) -> np.ndarray:
    """Integrate a gyroscope sample into ``q`` (no accelerometer correction)."""
    dt = float(np.clip(dt, 1e-4, 0.2))
    omega = np.deg2rad(np.asarray(gyro_deg_s, dtype=float))
    if gyro_bias_rad_s is not None:
        omega = omega - np.asarray(gyro_bias_rad_s, dtype=float)
    return quat_normalize(quat_multiply(q, quat_increment(omega, dt)))


# ---------------------------------------------------------------------------
# filter
# ---------------------------------------------------------------------------
class QuaternionEKF:
    """Extended Kalman filter estimating orientation from gyro + accel.

    The filter uses a multiplicative error-state formulation: the nominal
    orientation is a quaternion while the covariance describes a small
    rotation error ``dtheta`` in the body frame.  This keeps the covariance
    3x3 and behaves well even though yaw is not observable from gravity.

    An optional magnetometer yaw correction is available for boards that have
    one (MPU-9250).  It compares the tilt-compensated magnetic heading with the
    heading captured when fusion was enabled and slowly removes gyro yaw drift.
    It never pulls the orientation toward absolute north, so enabling it does
    not make the view jump.

    Parameters
    ----------
    gyro_noise:
        Standard deviation of the gyro rate noise in rad/s.  Larger values
        make the filter trust the accelerometer more.
    accel_noise:
        Standard deviation of the accelerometer direction measurement in g.
        Larger values make the filter trust the gyroscope more.
    bias_noise:
        Standard deviation of the slow gyro bias random walk in rad/s.
    mag_gain:
        Yaw correction rate in 1/s.  Larger values make the magnetic heading
        act faster but also couple magnetic disturbances into the orientation
        more strongly.
    mag_norm_tolerance:
        Relative change of the magnetic field magnitude that is considered a
        disturbance.  Samples outside this tolerance are ignored.
    auto_bias:
        Estimate the gyro bias automatically from quiet samples.
    bias_window:
        Number of samples used for the quiet-window bias estimate.
    bias_gyro_std:
        Maximum per-axis gyro standard deviation (deg/s) for a quiet window.
    bias_accel_std:
        Maximum accelerometer magnitude standard deviation (g) for a quiet
        window.
    bias_blend:
        Smoothing factor applied to each accepted automatic bias update.
    bias_max_step:
        Largest change (deg/s) accepted in one automatic bias update.  Large
        changes are more likely to be real rotation than bias.
    """

    def __init__(
        self,
        gyro_noise: float = 0.03,
        accel_noise: float = 0.06,
        bias_noise: float = 1e-4,
        mag_gain: float = 1.0,
        mag_norm_tolerance: float = 0.5,
        auto_bias: bool = True,
        bias_window: int = 100,
        bias_gyro_std: float = 1.5,
        bias_accel_std: float = 0.03,
        bias_blend: float = 0.1,
        bias_max_step: float = 10.0,
    ) -> None:
        self.gyro_noise = float(gyro_noise)
        self.accel_noise = float(accel_noise)
        self.bias_noise = float(bias_noise)
        self.mag_gain = float(mag_gain)
        self.mag_norm_tolerance = float(mag_norm_tolerance)
        self.auto_bias = bool(auto_bias)
        self.bias_window = max(10, int(bias_window))
        self.bias_gyro_std = float(bias_gyro_std)
        self.bias_accel_std = float(bias_accel_std)
        self.bias_blend = float(np.clip(bias_blend, 0.0, 1.0))
        self.bias_max_step = float(bias_max_step)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.P = np.eye(3) * 0.5  # body-frame attitude error covariance
        self.gyro_bias = np.zeros(3)  # rad/s, in the body frame
        self.initialised = False
        self.last_z = None
        self.last_update_skipped = False
        self.mag_world_ref: np.ndarray | None = None
        self.mag_reference_norm: float | None = None
        self.mag_update_skipped = False
        self._bias_initialised = False
        self._gyro_window: deque[np.ndarray] = deque(maxlen=self.bias_window)
        self._accel_window: deque[np.ndarray] = deque(maxlen=self.bias_window)

    # -- setup / reset ------------------------------------------------------
    def reset(self, accel_g: np.ndarray | None = None) -> None:
        """Reset the orientation, optionally using accel for roll/pitch."""
        if accel_g is None:
            self.q = np.array([1.0, 0.0, 0.0, 0.0])
        else:
            self.q = quat_from_accel(accel_g)
        self.P = np.eye(3) * 0.5
        self.initialised = True
        self.clear_mag_reference()

    def clear_mag_reference(self) -> None:
        """Forget the magnetic heading captured when fusion was enabled.

        The next magnetometer sample becomes the new reference, which avoids a
        yaw jump when the magnetometer is switched on mid-session or after a
        pose reset.
        """
        self.mag_world_ref = None
        self.mag_reference_norm = None
        self.mag_update_skipped = False

    def reset_bias(self) -> None:
        """Forget the learned gyro bias and start a fresh quiet window."""
        self.gyro_bias = np.zeros(3)
        self._bias_initialised = False
        self._gyro_window.clear()
        self._accel_window.clear()

    def set_gyro_bias(self, bias_deg_s: np.ndarray) -> None:
        """Set the gyro bias in deg/s (subtracted from every sample)."""
        self.gyro_bias = np.deg2rad(np.asarray(bias_deg_s, dtype=float))
        self._bias_initialised = True
        self._gyro_window.clear()
        self._accel_window.clear()

    def _update_auto_bias(
        self, gyro_deg_s: np.ndarray, accel_g: np.ndarray
    ) -> None:
        """Learn the gyro bias from quiet windows.

        The board's firmware no longer subtracts the gyro offset, so the
        visualizer has to do it.  While the gyro is steady and the
        accelerometer magnitude is close to rest, the average gyro value is the
        bias.  A moving/rotating board produces a larger gyro spread and is
        ignored, so the estimate cannot be dragged along by normal motion.
        """
        if not self.auto_bias:
            return

        gyro = np.asarray(gyro_deg_s, dtype=float)
        accel = np.asarray(accel_g, dtype=float)
        if not np.all(np.isfinite(gyro)) or not np.all(np.isfinite(accel)):
            return

        self._gyro_window.append(gyro.copy())
        self._accel_window.append(accel.copy())
        if len(self._gyro_window) < self.bias_window:
            return

        gyro_window = np.asarray(self._gyro_window)
        accel_window = np.asarray(self._accel_window)
        magnitudes = np.linalg.norm(accel_window, axis=1)
        mean_magnitude = float(np.mean(magnitudes))

        # Broad bounds: accelerometers are often not calibrated to exactly 1 g.
        if not 0.7 < mean_magnitude < 1.4:
            return
        if float(np.std(magnitudes)) > self.bias_accel_std * max(
            1.0, mean_magnitude
        ):
            return
        if float(np.max(np.std(gyro_window, axis=0))) > self.bias_gyro_std:
            return

        measured = np.mean(gyro_window, axis=0)
        current = np.rad2deg(self.gyro_bias)
        delta = measured - current
        if np.linalg.norm(delta) > self.bias_max_step:
            # Probably a sustained rotation rather than a bias change.
            return

        if not self._bias_initialised:
            updated = measured
            self._bias_initialised = True
        else:
            updated = current + self.bias_blend * delta
        self.gyro_bias = np.deg2rad(updated)

    # -- properties ---------------------------------------------------------
    @property
    def rotation_matrix(self) -> np.ndarray:
        """Body -> world rotation matrix."""
        return quat_to_matrix(self.q)

    @property
    def euler_deg(self) -> np.ndarray:
        return np.rad2deg(quat_to_euler(self.q))

    @property
    def gravity_body(self) -> np.ndarray:
        """Predicted gravity direction in the body frame (unit vector)."""
        return self.rotation_matrix.T @ np.array([0.0, 0.0, 1.0])

    # -- filter steps -------------------------------------------------------
    def predict(self, gyro_deg_s: np.ndarray, dt: float) -> None:
        """Propagate the state with a gyroscope sample."""
        dt = float(np.clip(dt, 1e-4, 0.2))
        omega = np.deg2rad(np.asarray(gyro_deg_s, dtype=float)) - self.gyro_bias

        # q_{k+1} = q_k (x) exp(0.5 * omega * dt)
        self.q = quat_normalize(
            quat_multiply(self.q, quat_increment(omega, dt))
        )

        # Body-frame error dynamics: dtheta_dot = -omega x dtheta + noise
        wx, wy, wz = omega
        skew = np.array(
            [
                [0.0, -wz, wy],
                [wz, 0.0, -wx],
                [-wy, wx, 0.0],
            ]
        )
        F = np.eye(3) - skew * dt
        Q = np.eye(3) * (
            (self.gyro_noise * dt) ** 2 + (self.bias_noise * dt) ** 2
        )
        self.P = F @ self.P @ F.T + Q

    def update(self, accel_g: np.ndarray) -> None:
        """Fuse a raw accelerometer sample (in g)."""
        accel = np.asarray(accel_g, dtype=float)
        norm = np.linalg.norm(accel)
        if norm < 1e-6:
            self.last_update_skipped = True
            return

        # Reject samples dominated by linear acceleration: the accelerometer
        # is only a trustworthy gravity sensor close to 1 g.
        deviation = abs(norm - 1.0)
        if deviation > 0.35:
            self.last_update_skipped = True
            return

        z = accel / norm
        h = self.gravity_body  # predicted gravity direction in body frame

        # d h / d(dtheta) = [h]x
        hx, hy, hz = h
        H = np.array(
            [
                [0.0, -hz, hy],
                [hz, 0.0, -hx],
                [-hy, hx, 0.0],
            ]
        )

        # Inflate the measurement noise when the specific force deviates from
        # 1 g (dynamic motion, impacts, ...).
        R = np.eye(3) * (self.accel_noise * (1.0 + 8.0 * deviation)) ** 2

        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        dtheta = K @ (z - h)
        # Gravity cannot tell us anything about rotation around itself, so
        # remove that (unobservable) component of the correction.  Otherwise
        # accelerometer noise slowly corrupts the gyro-integrated yaw.
        dtheta -= h * float(np.dot(h, dtheta))
        # Guard against absurd jumps from a bad innovation.
        limit = 0.5  # rad
        length = float(np.linalg.norm(dtheta))
        if length > limit:
            dtheta *= limit / length

        dq = quat_normalize(
            np.concatenate(([1.0], 0.5 * dtheta))
        )
        self.q = quat_normalize(quat_multiply(self.q, dq))

        I_KH = np.eye(3) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)  # keep it symmetric

        self.last_z = z
        self.last_update_skipped = False

    def update_mag(self, mag_uT: np.ndarray, dt: float) -> None:
        """Correct gyro yaw drift with a magnetometer sample.

        The horizontal direction of the measured field, expressed in the world
        frame through the current orientation, is compared with the heading
        captured on the first sample.  A slow rotation about the world Z axis
        removes the difference.  The correction is deliberately gentle: the
        magnetometer is noisy and is not hard/soft-iron calibrated here, so it
        should stabilise yaw rather than dictate the full orientation.

        Samples whose field magnitude has changed significantly are treated as
        magnetic disturbances and ignored.
        """
        dt = float(np.clip(dt, 1e-4, 0.2))
        mag = np.asarray(mag_uT, dtype=float)
        norm = float(np.linalg.norm(mag))
        if norm < 1e-6:
            self.mag_update_skipped = True
            return

        world = self.rotation_matrix @ (mag / norm)
        horizontal = world[:2]
        horizontal_norm = float(np.linalg.norm(horizontal))
        if horizontal_norm < 0.15:
            # Field is almost vertical: heading is poorly defined.
            self.mag_update_skipped = True
            return
        direction = horizontal / horizontal_norm

        if self.mag_world_ref is None or self.mag_reference_norm is None:
            # Capture the current heading as the reference so enabling the
            # magnetometer never causes a visible jump.
            self.mag_world_ref = direction
            self.mag_reference_norm = norm
            self.mag_update_skipped = False
            return

        relative_change = abs(norm - self.mag_reference_norm) / max(
            self.mag_reference_norm, 1e-6
        )
        if relative_change > self.mag_norm_tolerance:
            self.mag_update_skipped = True
            return

        ref = self.mag_world_ref
        cross = ref[0] * direction[1] - ref[1] * direction[0]
        dot = ref[0] * direction[0] + ref[1] * direction[1]
        error = math.atan2(cross, dot)  # signed angle from reference to current

        # Ignore tiny heading errors so sensor noise does not make yaw twitch.
        deadband = math.radians(0.2)
        if abs(error) <= deadband:
            self.mag_update_skipped = False
            return
        error -= math.copysign(deadband, error)

        # First-order complementary correction: world-frame yaw rotation whose
        # per-step gain depends on dt, so the update rate does not change the
        # effective time constant.
        alpha = 1.0 - math.exp(-self.mag_gain * dt)
        angle = -error * alpha
        limit = math.radians(2.0)
        angle = float(np.clip(angle, -limit, limit))

        dq = quat_from_euler(0.0, 0.0, angle)
        self.q = quat_normalize(quat_multiply(dq, self.q))
        self.mag_update_skipped = False

    def update_from_sample(
        self,
        gyro_deg_s: np.ndarray,
        accel_g: np.ndarray,
        dt: float,
        mag_uT: np.ndarray | None = None,
    ) -> None:
        """Convenience wrapper: predict with gyro, correct with accel/mag."""
        if self.auto_bias:
            self._update_auto_bias(gyro_deg_s, accel_g)
        if not self.initialised:
            self.reset(accel_g)
            if mag_uT is not None:
                self.update_mag(mag_uT, dt)
            return
        self.predict(gyro_deg_s, dt)
        self.update(accel_g)
        if mag_uT is not None:
            self.update_mag(mag_uT, dt)

    def linear_acceleration_world(
        self, accel_g: np.ndarray, remove_gravity: bool = True
    ) -> np.ndarray:
        """Rotate a body-frame acceleration into the world frame (in g)."""
        accel_world = self.rotation_matrix @ np.asarray(accel_g, dtype=float)
        if remove_gravity:
            accel_world = accel_world - np.array([0.0, 0.0, 1.0])
        return accel_world
