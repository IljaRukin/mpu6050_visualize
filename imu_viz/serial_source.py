"""Serial (and simulated) data sources for the IMU visualiser.

Both bundled Arduino sketches print one line per IMU sample::

    dt_ms  gx gy gz [deg/s]  ax ay az [g]

``mpu9250.ino`` appends the AK8963 magnetometer when the board has one::

    dt_ms  gx gy gz [deg/s]  ax ay az [g]  mx my mz [uT]

So a sample line has either 7 fields (MPU-6050 / MPU-6500, 6-axis) or 10
fields (MPU-9250, 9-axis).  ``dt_ms`` is the time since the previous sample in
milliseconds; it is replaced by the host clock in either case.  Values are
separated by whitespace and the line ends with ``\\r\\n``.
"""

from __future__ import annotations

import math
import queue
import time

import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal

try:
    import serial
except ImportError:  # pragma: no cover - handled nicely by the GUI
    serial = None

from .kalman import (
    quat_conjugate,
    quat_from_euler,
    quat_multiply,
    quat_to_matrix,
)

DEMO_PORT = "Demo (simulated IMU)"
# 7 fields = gyro + accel, 10 fields = gyro + accel + magnetometer (MPU-9250).
SAMPLE_FIELDS = (7, 10)


def parse_sample_line(text: str) -> np.ndarray | None:
    """Parse one serial line into an IMU sample array.

    Returns ``None`` for startup banners, diagnostics, partial lines and any
    other line that is not a complete 6-axis or 9-axis sample.
    """
    parts = text.split()
    if len(parts) not in SAMPLE_FIELDS:
        return None

    try:
        values = [float(part) for part in parts]
    except ValueError:
        return None

    if not all(math.isfinite(value) for value in values):
        return None
    return np.asarray(values, dtype=float)


class SerialWorker(QThread):
    """Read IMU samples on a background thread and push them into a queue.

    Emits ``status`` for informational messages and ``error`` for fatal
    problems (e.g. the port cannot be opened).
    """

    status = pyqtSignal(str)
    error = pyqtSignal(str)

    def __init__(self, port: str, baudrate: int, sample_queue: "queue.Queue", parent=None):
        super().__init__(parent)
        self.port = port
        self.baudrate = int(baudrate)
        self.queue = sample_queue
        self._running = True
        self._serial = None
        self._last_read: float | None = None

    # -- public API ---------------------------------------------------------
    def stop(self) -> None:
        """Ask the thread to stop and wait briefly for it to finish."""
        self._running = False
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        self.wait(1500)

    # -- thread entry point -------------------------------------------------
    def run(self) -> None:  # noqa: D401 - QThread override
        try:
            if self.port == DEMO_PORT:
                self._run_demo()
            else:
                self._run_serial()
        except Exception as exc:  # pragma: no cover - defensive
            self.error.emit(str(exc))
        finally:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:
                    pass
                self._serial = None

    # -- real hardware ------------------------------------------------------
    def _run_serial(self) -> None:
        if serial is None:
            self.error.emit(
                "pyserial is not installed.  Run: pip install pyserial"
            )
            return

        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.5,
            )
        except Exception as exc:
            self.error.emit(f"Could not open {self.port}: {exc}")
            return

        self.status.emit(f"Connected to {self.port} @ {self.baudrate} baud")
        try:
            self._serial.reset_input_buffer()
        except Exception:
            pass

        while self._running:
            try:
                raw = self._serial.readline()
            except Exception as exc:
                if self._running:
                    self.error.emit(f"Serial read failed: {exc}")
                break

            if not raw:
                continue

            text = raw.decode("ascii", errors="ignore").strip()
            if not text:
                continue

            sample = parse_sample_line(text)
            if sample is None:
                # Startup banners, debug prints, partial lines, ...
                continue

            # Trust the host clock rather than the firmware timestamps.  Some
            # boards run their timer at the wrong rate (this one advances
            # about 2x too fast), which makes dead reckoning integrate with a
            # badly wrong dt.  Measuring the interval between complete lines
            # is unbiased even if the firmware clock is off.
            now = time.perf_counter()
            if self._last_read is None:
                host_dt = 0.01
            else:
                host_dt = now - self._last_read
            self._last_read = now
            sample[0] = 1000.0 * min(max(host_dt, 0.001), 0.1)
            self._put(sample)

        self.status.emit("Serial connection closed")

    # -- optional simulation ------------------------------------------------
    def _run_demo(self) -> None:
        """Generate plausible IMU data so the GUI can be tried without hardware."""
        self.status.emit("Demo mode: generating simulated MPU-6050 data")

        dt = 0.01  # 100 Hz
        t = 0.0
        gyro_bias = np.zeros(3)
        rng = np.random.default_rng(42)

        def orientation(tt: float) -> np.ndarray:
            # A smooth, bounded motion that exercises all three axes.
            roll = 0.55 * math.sin(0.9 * tt)
            pitch = 0.35 * math.sin(0.61 * tt + 0.8)
            yaw = 0.9 * math.sin(0.19 * tt)
            return quat_from_euler(roll, pitch, yaw)

        q_prev = orientation(0.0)
        next_tick = time.perf_counter()

        while self._running:
            t += dt
            q_true = orientation(t)

            # Body-frame angular rate from the quaternion difference.
            dq = quat_multiply(quat_conjugate(q_prev), q_true)
            if dq[0] < 0.0:
                dq = -dq
            sin_half = float(np.linalg.norm(dq[1:]))
            angle = 2.0 * math.atan2(sin_half, dq[0])
            if sin_half > 1e-9:
                omega = dq[1:] / sin_half * angle / dt
            else:
                omega = np.zeros(3)
            gyro = np.rad2deg(omega) + np.rad2deg(gyro_bias)
            gyro += rng.normal(0.0, 0.35, 3)

            # The simulated board only rotates; the accelerometer therefore
            # measures gravity (plus noise), so the path stays at the origin.
            gravity_body = quat_to_matrix(q_true).T @ np.array([0.0, 0.0, 1.0])
            accel = gravity_body + rng.normal(0.0, 0.012, 3)

            self._put([dt * 1000.0, *gyro, *accel])
            q_prev = q_true

            next_tick += dt
            sleep_time = next_tick - time.perf_counter()
            if sleep_time > 0.0:
                time.sleep(sleep_time)

    # -- helpers ------------------------------------------------------------
    def _put(self, values) -> None:
        try:
            self.queue.put_nowait(np.asarray(values, dtype=float))
        except queue.Full:
            # Drop the oldest sample rather than blocking the reader thread.
            try:
                self.queue.get_nowait()
                self.queue.put_nowait(np.asarray(values, dtype=float))
            except Exception:
                pass
