"""Entry point for the live MPU-6050 / MPU-6500 / MPU-9250 3D visualiser.

Examples
--------
List and pick a port interactively::

    python run_visualizer.py

Start with the simulated sensor (no hardware required)::

    python run_visualizer.py --demo

Connect straight to a known port::

    python run_visualizer.py --port COM3
"""

from __future__ import annotations

import argparse
import sys

from PyQt5 import QtCore, QtWidgets

from imu_viz.gui import IMUVisualizer
from imu_viz.serial_source import DEMO_PORT


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read MPU-6050 / MPU-6500 / MPU-9250 data over serial, fuse "
        "it with a Kalman filter and visualise the orientation in 3D."
    )
    parser.add_argument("--port", help="serial port, e.g. COM3 or /dev/ttyUSB0")
    parser.add_argument(
        "--baud", type=int, default=115200, help="baud rate (default: 115200)"
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="use a simulated IMU instead of real hardware",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseHighDpiPixmaps, True)

    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("IMU visualiser")

    port = DEMO_PORT if args.demo else args.port
    window = IMUVisualizer(
        initial_port=port,
        baudrate=args.baud,
        auto_connect=bool(args.demo or args.port),
    )
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
