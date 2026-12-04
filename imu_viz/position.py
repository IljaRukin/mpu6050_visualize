"""Dead-reckoned world-frame position with zero-velocity stabilisation.

Double-integrating accelerometer data diverges quickly, so this tracker
freezes the integration whenever the sensor looks stationary.  It does not
require the sensor to be still in orientation - only not translating.

Gravity is cancelled in the *body* frame, not in the world frame.  The tracker
propagates the measured gravity direction with the gyroscope and subtracts it
from the specific force before rotating into the world.  This matters a lot:
a small orientation error multiplied by 1 g used to inject a large spurious
acceleration, while now it only scales the (small) linear acceleration.

On start-up the tracker waits until it has either a quiet window or 1.5 s of
data.  A quiet window gives an exact resting magnitude and gravity direction;
if the board is being handled, the median magnitude over the warm-up and the
most recent direction are used instead, so the path never freezes at the
origin.  The direction is refined continuously afterwards.

A movement is treated as rotation-only (zero velocity) when

* the accelerometer magnitude stays close to its learned resting value,
* that magnitude is not fluctuating,
* the measured specific force stays aligned with the gyro-propagated gravity
  direction (i.e. the sensor is rotating but not accelerating).

Motion entry also uses a fluctuating accelerometer magnitude as evidence, and
requires the evidence to persist for a short time.  Isolated gyro spikes are
median-filtered, and fast rotation whose magnitude still matches rest is
treated as zero velocity.

Gravity is re-levelled from the accelerometer with a weight that depends on how
close the measured magnitude is to its resting value: near rest it is pure
gravity, while a large linear acceleration distorts it.  A small trust floor
keeps a slow gyro-bias correction alive during motion, and the correction runs
even while the sensor rotates.

A 6-DoF IMU still cannot observe position, so a tiny residual acceleration bias
would integrate into metres of drift.  A soft acceleration deadband removes
sub-threshold offsets and a mild velocity leak damps the remaining
low-frequency drift, while fast hand motion passes through nearly unchanged.
During real motion the path therefore remains an estimate that drifts slowly.
"""

from __future__ import annotations

from collections import deque

import numpy as np

from .kalman import GRAVITY

_UP = np.array([0.0, 0.0, 1.0])


def _normalise(vector: np.ndarray) -> np.ndarray | None:
    norm = float(np.linalg.norm(vector))
    if norm < 1e-9:
        return None
    return np.asarray(vector, dtype=float) / norm


class PositionTracker:
    """Integrate gravity-free acceleration into a world-frame path."""

    def __init__(
        self,
        still_accel_std_g: float = 0.03,
        still_accel_mean_g: float = 0.05,
        still_residual_g: float = 0.012,
        motion_residual_g: float = 0.05,
        motion_std_g: float = 0.02,
        max_residual_g: float = 0.10,
        residual_time_constant: float = 0.1,
        quiet_gyro_deg_s: float = 6.0,
        fast_rotation_deg_s: float = 20.0,
        gravity_relevel: float = 0.15,
        gravity_relevel_fast: float = 0.5,
        relevel_after_motion: float = 1.5,
        relevel_trust_g: float = 0.08,
        relevel_floor: float = 0.2,
        bootstrap_time: float = 1.5,
        deadband_g: float = 0.05,
        velocity_leak: float = 1.2,
        window: int = 30,
        enter_time: float = 0.4,
        max_speed: float = 2.0,
    ) -> None:
        self.still_accel_std_g = float(still_accel_std_g)
        self.still_accel_mean_g = float(still_accel_mean_g)
        self.still_residual_g = float(still_residual_g)
        self.motion_residual_g = float(motion_residual_g)
        self.motion_std_g = float(motion_std_g)
        self.max_residual_g = float(max_residual_g)
        self.residual_time_constant = float(residual_time_constant)
        self.quiet_gyro_deg_s = float(quiet_gyro_deg_s)
        self.fast_rotation_deg_s = float(fast_rotation_deg_s)
        self.gravity_relevel = float(gravity_relevel)
        self.gravity_relevel_fast = float(gravity_relevel_fast)
        self.relevel_after_motion = float(relevel_after_motion)
        self.relevel_trust_g = float(relevel_trust_g)
        self.relevel_floor = float(relevel_floor)
        self.bootstrap_time = float(bootstrap_time)
        self.deadband_g = float(deadband_g)
        self.velocity_leak = float(velocity_leak)
        self.window = int(window)
        self.enter_time = float(enter_time)
        self.max_speed = float(max_speed)

        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.distance = 0.0
        self.stationary = True
        # Measured magnitude of gravity at rest.  Accelerometers are rarely
        # calibrated to exactly 1 g (this one reads ~1.11 g), so the reference
        # is learned from the data instead of assuming 1.0.
        self.accel_reference: float | None = None
        # Gravity "up" direction in the body frame, propagated with the gyro.
        self.gravity_body: np.ndarray | None = None
        self._still_count = 0
        self._motion_count = 0
        self._bootstrapped = False
        self._boot: list[tuple[float, np.ndarray]] = []
        self._boot_time = 0.0
        self._since_rotation = 1e9
        self._residual_ema = np.zeros(3)
        self._residual_history: deque[np.ndarray] = deque(maxlen=5)
        self._accels: deque[np.ndarray] = deque(maxlen=self.window)

    # ------------------------------------------------------------------
    def reset(self) -> None:
        """Clear position, velocity, travelled distance and detector state."""
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.distance = 0.0
        self.stationary = True
        self.accel_reference = None
        self.gravity_body = None
        self._still_count = 0
        self._motion_count = 0
        self._bootstrapped = False
        self._boot.clear()
        self._boot_time = 0.0
        self._since_rotation = 1e9
        self._residual_ema = np.zeros(3)
        self._residual_history.clear()
        self._accels.clear()

    # ------------------------------------------------------------------
    def _still_evidence(
        self, residual_limit: float, check_variation: bool = True
    ) -> bool:
        """Return True when the sensor looks like it is not translating."""
        if len(self._accels) < self.window or self.gravity_body is None:
            return False

        accel = np.asarray(self._accels)
        magnitudes = np.linalg.norm(accel, axis=1)

        mean_magnitude = float(np.mean(magnitudes))
        magnitude_variation = float(np.std(magnitudes))
        residual = float(np.linalg.norm(self._residual_ema))

        reference = self.accel_reference or 1.0
        scale = max(1.0, reference)
        still = (
            abs(mean_magnitude - reference) < self.still_accel_mean_g * scale
            and residual < residual_limit
        )
        if check_variation:
            still = still and (
                magnitude_variation < self.still_accel_std_g * scale
            )
        if still:
            # Slowly track the true gravity magnitude while at rest, so a
            # mis-scaled accelerometer does not look like motion.
            self.accel_reference = reference + 0.02 * (mean_magnitude - reference)
        return still

    def _unsteady(self) -> bool:
        """True when the magnitude window is fluctuating or displaced.

        At rest the accelerometer magnitude is very steady (~0.007 g std).
        Hand motion produces much larger fluctuation even when the mean
        magnitude happens to stay near the resting value, so this is a strong
        motion cue that does not depend on the gravity-direction residual.
        """
        if len(self._accels) < self.window:
            return False
        magnitudes = np.linalg.norm(np.asarray(self._accels), axis=1)
        reference = self.accel_reference or 1.0
        scale = max(1.0, reference)
        return (
            float(np.std(magnitudes)) > self.motion_std_g * scale
            or abs(float(np.mean(magnitudes)) - reference)
            > self.still_accel_mean_g * scale
        )

    def _rotating_in_place(self, gyro: np.ndarray, norm: float) -> bool:
        """Fast rotation that leaves the specific-force magnitude unchanged.

        A hand rotation, or the board being shaken in place, changes the
        gravity direction but not its magnitude.  Integrating such a movement
        would be pure gravity leakage, so hold the path instead.
        """
        reference = self.accel_reference or 1.0
        scale = max(1.0, reference)
        return (
            float(np.linalg.norm(gyro)) > self.fast_rotation_deg_s
            and abs(norm - reference) < 0.05 * scale
        )

    def _boot_is_quiet(self) -> bool:
        """True when the most recent bootstrap samples look like rest."""
        if len(self._boot) < self.window:
            return False
        accel = np.asarray([a for _, a in self._boot[-self.window :]])
        magnitudes = np.linalg.norm(accel, axis=1)
        return (
            float(np.std(magnitudes)) < self.still_accel_std_g
            and float(np.linalg.norm(np.std(accel, axis=0)))
            < self.still_accel_std_g
            and 0.8 < float(np.mean(magnitudes)) < 1.3
        )

    def _finish_bootstrap(self) -> None:
        """Freeze the learned resting magnitude and initial gravity direction.

        A genuinely quiet window is used when one exists.  If the board was
        already being handled, the median magnitude over the whole warm-up is
        still a good resting estimate, and the most recent direction is the
        current orientation.  Continuous re-levelling refines it afterwards,
        so a busy start no longer leaves the path frozen at the origin.
        """
        accel = np.asarray([a for _, a in self._boot])
        magnitudes = np.linalg.norm(accel, axis=1)

        if self._boot_is_quiet():
            window = accel[-self.window :]
            reference = float(np.mean(magnitudes[-self.window :]))
            direction = _normalise(np.mean(window, axis=0))
        else:
            reference = float(np.median(magnitudes))
            recent = accel[-5:]
            units = [u for u in (_normalise(a) for a in recent) if u is not None]
            direction = (
                _normalise(np.mean(units, axis=0)) if units else None
            )

        self.accel_reference = reference
        if direction is not None:
            self.gravity_body = direction
        self._residual_ema = np.zeros(3)
        self._residual_history.clear()
        self._since_rotation = 0.0
        self.position[:] = 0.0
        self.velocity[:] = 0.0
        self.distance = 0.0
        self._still_count = 0
        self._motion_count = 0
        self.stationary = True
        self._bootstrapped = True
        self._boot.clear()
        self._boot_time = 0.0

    # ------------------------------------------------------------------
    def update(
        self,
        accel_g: np.ndarray,
        gyro_deg_s: np.ndarray,
        rotation: np.ndarray,
        dt: float,
    ) -> None:
        """Advance the tracker by one IMU sample.

        ``rotation`` is the body -> world rotation matrix used only to orient
        the linear acceleration; gravity cancellation happens in the body
        frame and is therefore insensitive to its error.
        """
        dt = float(np.clip(dt, 1e-4, 0.2))
        accel = np.asarray(accel_g, dtype=float)
        gyro = np.asarray(gyro_deg_s, dtype=float)
        norm = float(np.linalg.norm(accel))
        unit = _normalise(accel)
        gyro_norm = float(np.linalg.norm(gyro))

        # Remember how long ago the sensor was last rotating.  Just after a
        # rotation the gyro-propagated gravity may be slightly off, so it is
        # corrected quickly; during a long quiet period the estimate is stable
        # and any direction change must be real acceleration.
        if gyro_norm > self.quiet_gyro_deg_s:
            self._since_rotation = 0.0
        else:
            self._since_rotation += dt

        # ---------------------------------------------------------- bootstrap
        # Learn the resting magnitude and initial gravity direction.  A quiet
        # window is preferred, but if the board is being handled during
        # start-up we still have to start within a bounded time instead of
        # freezing the path forever.
        if not self._bootstrapped:
            self._boot.append((dt, accel.copy()))
            self._boot_time += dt
            self._accels.append(accel.copy())
            self.stationary = True
            self.velocity[:] = 0.0
            self.position[:] = 0.0
            if self._boot_time >= self.bootstrap_time or self._boot_is_quiet():
                self._finish_bootstrap()
            return

        # Propagate the body-frame gravity direction with the gyro.  For a
        # body-fixed vector u the derivative is du/dt = -omega x u.
        if unit is not None:
            if self.gravity_body is None:
                # Start from the orientation estimate: the first accelerometer
                # sample may already contain linear acceleration.
                initial = _normalise(
                    np.asarray(rotation, dtype=float).T @ _UP
                )
                self.gravity_body = (
                    initial if initial is not None else unit.copy()
                )
            else:
                omega = np.deg2rad(gyro)
                predicted = self.gravity_body - np.cross(
                    omega, self.gravity_body
                ) * dt
                gravity = _normalise(predicted)
                if gravity is not None:
                    self.gravity_body = gravity
                residual = unit - self.gravity_body
                # A single gyro glitch can make the direction prediction look
                # wildly wrong for one sample, which would otherwise be read as
                # a large linear acceleration.  A short median filter rejects
                # such isolated spikes without delaying real acceleration.
                residual_norm = float(np.linalg.norm(residual))
                if residual_norm > self.max_residual_g:
                    residual *= self.max_residual_g / residual_norm
                self._residual_history.append(residual)
                if len(self._residual_history) >= 3:
                    residual = np.median(
                        np.asarray(self._residual_history), axis=0
                    )
                alpha = 1.0 - float(
                    np.exp(-dt / max(1e-3, self.residual_time_constant))
                )
                self._residual_ema += alpha * (residual - self._residual_ema)

                # Accelerometer-weighted re-levelling.  The accelerometer
                # direction is trusted in proportion to how close its
                # magnitude is to the resting value: near rest it is pure
                # gravity, while a large linear acceleration distorts it.
                # This runs even while the board rotates, which is what stops
                # a small tilt error from becoming a constant acceleration and
                # a runaway path.
                reference = self.accel_reference or 1.0
                deviation = abs(norm - reference) / max(1.0, reference)
                trust = 1.0 - deviation / self.relevel_trust_g
                if trust > 0.0 or (
                    deviation < 0.25 and self.relevel_floor > 0.0
                ):
                    # A small floor keeps a slow gyro-bias correction alive
                    # even during motion, where the accelerometer magnitude is
                    # far from rest.  Fast linear acceleration averages out,
                    # while a constant gyro tilt does not.
                    trust = max(trust, self.relevel_floor)
                    gain = (
                        self.gravity_relevel_fast
                        if self._since_rotation < self.relevel_after_motion
                        else self.gravity_relevel
                    )
                    alpha = 1.0 - float(
                        np.exp(-gain * min(trust, 1.0) * dt)
                    )
                    corrected = _normalise(
                        self.gravity_body + alpha * (unit - self.gravity_body)
                    )
                    if corrected is not None:
                        self.gravity_body = corrected

        self._accels.append(accel.copy())

        needed = max(2, int(round(self.enter_time / dt)))
        if self.stationary:
            # Only start integrating after the residual has clearly
            # exceeded the motion threshold for a while.  A brief bump or
            # a rotation with a little gyro error therefore cannot kick
            # off a phantom path.
            if (
                self._still_evidence(
                    self.motion_residual_g, check_variation=False
                )
                and not self._unsteady()
            ) or self._rotating_in_place(gyro, norm):
                self._motion_count = 0
            else:
                self._motion_count += 1
                if self._motion_count >= needed:
                    self.stationary = False
                    self._still_count = 0
        else:
            # Only stop again once the residual is *very* small, which
            # means the gravity direction has settled.
            if self._still_evidence(self.still_residual_g):
                self._still_count += 1
                if self._still_count >= needed:
                    self.stationary = True
                    self._motion_count = 0
            else:
                self._still_count = 0

        if self.stationary:
            # Zero-velocity update: hold the current position.
            self.velocity[:] = 0.0
            return

        # Specific force minus the body-frame gravity, in g.  This is the
        # part of the measurement caused by linear acceleration.
        reference = self.accel_reference or 1.0
        if self.gravity_body is None:
            return
        linear_g = accel / reference - self.gravity_body

        # Soft deadband: a small constant offset (the residual gravity error
        # after cancellation) would otherwise integrate into metres of drift.
        # Genuine hand acceleration is larger and passes through, slightly
        # attenuated near the threshold.
        linear_norm = float(np.linalg.norm(linear_g))
        if linear_norm <= self.deadband_g:
            linear_g = np.zeros(3)
        elif self.deadband_g > 0.0:
            linear_g *= (linear_norm - self.deadband_g) / linear_norm

        acceleration = rotation @ linear_g * GRAVITY

        # Reject implausible spikes (impacts, serial glitches) but keep
        # ordinary hand motion.
        magnitude = float(np.linalg.norm(acceleration))
        if magnitude > 60.0:
            acceleration *= 60.0 / magnitude

        self.velocity += acceleration * dt
        if self.velocity_leak > 0.0:
            self.velocity *= float(
                np.exp(-self.velocity_leak * dt)
            )
        speed = float(np.linalg.norm(self.velocity))
        if speed > self.max_speed:
            self.velocity *= self.max_speed / speed

        delta = self.velocity * dt
        self.position += delta
        self.distance += float(np.linalg.norm(delta))
