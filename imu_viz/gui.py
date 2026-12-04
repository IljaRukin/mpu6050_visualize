"""PyQt5 GUI: live serial reading, Kalman filtering, 3D orientation and path."""

from __future__ import annotations

import queue
import time
from collections import deque

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets

import matplotlib

matplotlib.use("Qt5Agg")
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection  # noqa: E402

from .kalman import (
    QuaternionEKF,
    integrate_gyro,
    quat_from_accel,
    quat_to_euler,
    quat_to_matrix,
)
from .position import PositionTracker
from .serial_source import DEMO_PORT, SerialWorker

BG = "#15171c"
PANEL = "#1d2027"
BORDER = "#2c313c"
FG = "#e8ecf2"
MUTED = "#8b93a1"
ACCENT = "#4cc2ff"
OK = "#5ddc7a"
WARN = "#ffb84d"
ERR = "#ff6b6b"

AXIS_COLORS = ("#ff5d5d", "#5ddc7a", "#5fa8ff")

SIX_AXIS_HINT = (
    "Yaw drifts slowly: the MPU-6050 and MPU-6500 have no magnetometer. "
    "Position is dead-reckoned and held still by zero-velocity detection; "
    "rotating the sensor in place does not move the path."
)
NINE_AXIS_HINT = (
    "MPU-9250 magnetometer detected. Turn on \"Fuse magnetometer\" to correct "
    "yaw drift. Position is dead-reckoned and held still by zero-velocity "
    "detection; rotating the sensor in place does not move the path."
)
MAG_FUSION_HINT = (
    "Magnetometer fusion enabled: yaw is slowly corrected toward the magnetic "
    "heading captured when it was switched on. Position is dead-reckoned and "
    "held still by zero-velocity detection; rotating the sensor in place does "
    "not move the path."
)

SCENE_LEGEND = (
    "box = sensor   arrows = body X/Y/Z   orange = linear accel   cyan = path"
)
ORIENTATION_LEGEND = "box = sensor   arrows = body X/Y/Z"


# ---------------------------------------------------------------------------
# small widgets
# ---------------------------------------------------------------------------
class ToggleSwitch(QtWidgets.QAbstractButton):
    """A compact animated toggle switch."""

    def __init__(self, checked: bool = True, parent=None):
        super().__init__(parent)
        self.setCheckable(True)
        self.setChecked(checked)
        self.setFixedSize(46, 24)
        self.setCursor(QtCore.Qt.PointingHandCursor)
        self._offset = 1.0 if checked else 0.0
        self._animation = QtCore.QPropertyAnimation(self, b"offset", self)
        self._animation.setDuration(150)
        self._animation.setEasingCurve(QtCore.QEasingCurve.InOutCubic)
        self.toggled.connect(self._animate)

    def _get_offset(self) -> float:
        return self._offset

    def _set_offset(self, value: float) -> None:
        self._offset = float(value)
        self.update()

    offset = QtCore.pyqtProperty(float, _get_offset, _set_offset)

    def _animate(self, checked: bool) -> None:
        self._animation.stop()
        self._animation.setStartValue(self._offset)
        self._animation.setEndValue(1.0 if checked else 0.0)
        self._animation.start()

    def paintEvent(self, event: QtGui.QPaintEvent) -> None:  # noqa: N802
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        if not self.isEnabled():
            painter.setOpacity(0.45)

        rect = QtCore.QRectF(0.0, 1.0, self.width(), self.height() - 2.0)
        radius = rect.height() / 2.0

        off_color = QtGui.QColor("#3a404d")
        on_color = QtGui.QColor("#1f6fb2")
        t = self._offset
        track_color = QtGui.QColor(
            int(off_color.red() + (on_color.red() - off_color.red()) * t),
            int(off_color.green() + (on_color.green() - off_color.green()) * t),
            int(off_color.blue() + (on_color.blue() - off_color.blue()) * t),
        )
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(track_color)
        painter.drawRoundedRect(rect, radius, radius)

        knob_radius = radius - 3.0
        knob_x = rect.left() + 3.0 + knob_radius
        knob_x += (rect.width() - 6.0 - 2.0 * knob_radius) * t
        painter.setBrush(QtGui.QColor("#eef4fb"))
        painter.drawEllipse(QtCore.QPointF(knob_x, rect.center().y()), knob_radius, knob_radius)
        painter.end()


# ---------------------------------------------------------------------------
# 3D scene
# ---------------------------------------------------------------------------
class OrientationView(FigureCanvas):
    """Matplotlib 3D canvas: sensor box, body axes and position path."""

    def __init__(self, parent=None):
        self.fig = Figure(figsize=(7, 6), dpi=100, facecolor=BG)
        super().__init__(self.fig)
        self.setParent(parent)
        self.ax = self.fig.add_subplot(111, projection="3d")

        # Board dimensions in metres (visualisation size, not exact hardware).
        self._half = np.array([0.11, 0.065, 0.012])
        self._corners = np.array(
            [
                [sx * self._half[0], sy * self._half[1], sz * self._half[2]]
                for sx in (-1, 1)
                for sy in (-1, 1)
                for sz in (-1, 1)
            ]
        )
        self._faces = (
            (0, 1, 3, 2),
            (4, 5, 7, 6),
            (0, 1, 5, 4),
            (2, 3, 7, 6),
            (0, 2, 6, 4),
            (1, 3, 7, 5),
        )
        self._edges = (
            (0, 1), (0, 2), (0, 4), (1, 3), (1, 5), (2, 3),
            (2, 6), (3, 7), (4, 5), (4, 6), (5, 7), (6, 7),
        )
        self._show_accel = True
        self._orientation_only = False
        self._limit = 0.45
        self._build_scene()

    # -- one-time scene construction ---------------------------------------
    def _build_scene(self) -> None:
        ax = self.ax
        ax.set_facecolor(BG)
        self._apply_limits(self._limit)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=20, azim=-58)

        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.set_pane_color((0.0, 0.0, 0.0, 0.0))
            axis.pane.set_edgecolor((1.0, 1.0, 1.0, 0.0))
            axis.line.set_color((1.0, 1.0, 1.0, 0.10))
            axis._axinfo["grid"]["color"] = (1.0, 1.0, 1.0, 0.05)
            axis._axinfo["grid"]["linewidth"] = 0.5
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_zticks([])
        ax.set_xlabel("X", color=MUTED, labelpad=2)
        ax.set_ylabel("Y", color=MUTED, labelpad=2)
        ax.set_zlabel("Z (up)", color=MUTED, labelpad=2)
        ax.set_title("World frame · metres", color=MUTED, fontsize=10, pad=6)

        # Ground reference grid (clipped by the current view limits).
        z = -0.4
        lines = []
        for v in np.arange(-5.0, 5.01, 0.25):
            lines.append([[v, -5.0, z], [v, 5.0, z]])
            lines.append([[-5.0, v, z], [5.0, v, z]])
        ax.add_collection3d(
            Line3DCollection(lines, colors=(1.0, 1.0, 1.0, 0.05), linewidths=0.6)
        )

        # Travelled path.
        (self._path_line,) = ax.plot(
            [], [], [], color=ACCENT, linewidth=1.9, solid_capstyle="round"
        )

        # Sensor board: translucent faces plus crisp edges.
        self._face_collection = Poly3DCollection(
            np.zeros((6, 4, 3)),
            facecolors=(0.25, 0.55, 0.95, 0.22),
            edgecolors="none",
        )
        self._face_collection.set_zsort("average")
        ax.add_collection3d(self._face_collection)

        self._edge_collection = Line3DCollection(
            [np.zeros((2, 3))], colors="#9ad0ff", linewidths=1.4
        )
        ax.add_collection3d(self._edge_collection)

        # Body axes.
        self._body_axes = []
        for color in AXIS_COLORS:
            (line,) = ax.plot([0, 0], [0, 0], [0, 0], color=color, linewidth=2.4)
            self._body_axes.append(line)

        # World-frame linear acceleration arrow.
        (self._accel_line,) = ax.plot(
            [0, 0], [0, 0], [0, 0], color=WARN, linewidth=2.2, linestyle="-"
        )

        # HUD overlay.
        self._hud = ax.text2D(
            0.015,
            0.985,
            "",
            transform=ax.transAxes,
            va="top",
            ha="left",
            color=FG,
            fontsize=8.5,
            family="monospace",
        )
        ax.text2D(
            0.015,
            0.02,
            SCENE_LEGEND,
            transform=ax.transAxes,
            va="bottom",
            ha="left",
            color=MUTED,
            fontsize=7.5,
        )
        self._legend = ax.texts[-1]

    def _apply_limits(self, limit: float) -> None:
        self._limit = float(limit)
        self.ax.set_xlim(-self._limit, self._limit)
        self.ax.set_ylim(-self._limit, self._limit)
        self.ax.set_zlim(-self._limit, self._limit)

    # -- per-frame update ---------------------------------------------------
    def set_show_accel(self, show: bool) -> None:
        self._show_accel = bool(show)
        self._accel_line.set_visible(self._show_accel)

    def clear_path(self) -> None:
        self._path_line.set_data_3d([], [], [])
        self._apply_limits(0.45)

    def set_orientation_only(self, enabled: bool) -> None:
        """Hide everything movement-related and keep the view centred."""
        self._orientation_only = bool(enabled)
        self._legend.set_text(
            ORIENTATION_LEGEND if self._orientation_only else SCENE_LEGEND
        )
        if self._orientation_only:
            self._path_line.set_data_3d([], [], [])
            self._accel_line.set_visible(False)
            self._apply_limits(0.45)

    def update_scene(
        self,
        rotation: np.ndarray,
        position: np.ndarray,
        path: np.ndarray,
        euler_deg: np.ndarray,
        accel_body: np.ndarray | None,
        rate_hz: float,
        accel_magnitude: float,
        distance: float,
        stationary: bool,
    ) -> None:
        corners = self._corners @ rotation.T + position
        self._face_collection.set_verts(
            [corners[list(face)] for face in self._faces]
        )
        self._edge_collection.set_segments(
            [corners[[a, b]] for a, b in self._edges]
        )

        for index, line in enumerate(self._body_axes):
            tip = position + rotation[:, index] * 0.18
            line.set_data_3d(
                [position[0], tip[0]],
                [position[1], tip[1]],
                [position[2], tip[2]],
            )

        if self._show_accel and not self._orientation_only and accel_body is not None:
            linear_world = rotation @ accel_body - np.array([0.0, 0.0, 1.0])
            vec = linear_world * 0.05  # m per g (rough visual scale)
            norm = float(np.linalg.norm(vec))
            if norm > 0.32:
                vec *= 0.32 / norm
            self._accel_line.set_data_3d(
                [position[0], position[0] + vec[0]],
                [position[1], position[1] + vec[1]],
                [position[2], position[2] + vec[2]],
            )
            self._accel_line.set_visible(True)
        else:
            self._accel_line.set_visible(False)

        # Path (decimated so long recordings stay smooth).
        points = np.asarray(path)
        if not self._orientation_only and len(points):
            step = max(1, len(points) // 2500)
            display = points[::step]
            if len(display) == 0 or not np.array_equal(display[-1], points[-1]):
                display = np.vstack((display, points[-1]))
            self._path_line.set_data_3d(
                display[:, 0], display[:, 1], display[:, 2]
            )
        else:
            self._path_line.set_data_3d([], [], [])

        # Grow/shrink the view only when the path needs it.
        extent = 0.38
        if not self._orientation_only:
            if len(points):
                extent = max(extent, float(np.max(np.abs(points))) + 0.22)
            extent = max(extent, float(np.linalg.norm(position)) + 0.22)
        extent = float(np.clip(extent, 0.45, 20.0))
        if extent > self._limit * 1.15 or extent < self._limit * 0.80:
            self._apply_limits(extent)

        roll, pitch, yaw = euler_deg
        px, py, pz = position
        motion = "still" if stationary else "moving"
        if self._orientation_only:
            self._hud.set_text(
                f"roll  {roll:+7.1f}°\n"
                f"pitch {pitch:+7.1f}°\n"
                f"yaw   {yaw:+7.1f}°\n"
                f"|a|   {accel_magnitude:5.3f} g\n"
                f"rate  {rate_hz:5.1f} Hz\n"
                "mode  orientation only"
            )
            return
        self._hud.set_text(
            f"roll  {roll:+7.1f}°\n"
            f"pitch {pitch:+7.1f}°\n"
            f"yaw   {yaw:+7.1f}°\n"
            f"|a|   {accel_magnitude:5.3f} g\n"
            f"pos   {px:+.2f} {py:+.2f} {pz:+.2f} m\n"
            f"path  {distance:5.2f} m ({motion})\n"
            f"rate  {rate_hz:5.1f} Hz"
        )


# ---------------------------------------------------------------------------
# main window
# ---------------------------------------------------------------------------
class IMUVisualizer(QtWidgets.QMainWindow):
    def __init__(self, initial_port: str | None = None, baudrate: int = 115200,
                 auto_connect: bool = False):
        super().__init__()
        self.setWindowTitle("IMU · live 3D orientation & path")
        self.resize(1260, 840)

        self.filter = QuaternionEKF()
        self.tracker = PositionTracker()
        self.raw_q = np.array([1.0, 0.0, 0.0, 0.0])
        self.raw_initialised = False
        self.kf_enabled = True
        self.path: deque[np.ndarray] = deque(maxlen=20000)
        self._has_mag = False
        self.mag_enabled = False
        self.orientation_only = False

        self.samples: "queue.Queue" = queue.Queue(maxsize=50000)
        self.worker: SerialWorker | None = None

        self._last_sample: np.ndarray | None = None
        self._last_accel: np.ndarray | None = None
        self._rate_hz = 0.0
        self._sample_count = 0
        self._count_mark = 0
        self._rate_time = time.perf_counter()
        self._calib_samples: list[np.ndarray] | None = None
        self._calib_deadline = 0.0

        self._build_ui()
        self._refresh_ports()
        self._select_port(initial_port)

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(30)  # ~33 fps
        self.timer.timeout.connect(self._on_tick)
        self.timer.start()

        if auto_connect:
            QtCore.QTimer.singleShot(350, self._connect)

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        root = QtWidgets.QHBoxLayout(central)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(12)

        panel = QtWidgets.QWidget()
        panel.setObjectName("panel")
        panel.setMinimumWidth(300)
        panel_layout = QtWidgets.QVBoxLayout(panel)
        panel_layout.setContentsMargins(14, 14, 14, 14)
        panel_layout.setSpacing(12)

        title = QtWidgets.QLabel("MPU-6050 · 6500 · 9250")
        title.setObjectName("title")
        subtitle = QtWidgets.QLabel(
            "gyro + accelerometer fusion · optional magnetometer · 3D path"
        )
        subtitle.setObjectName("subtitle")
        panel_layout.addWidget(title)
        panel_layout.addWidget(subtitle)

        # -- connection ----------------------------------------------------
        conn_group = QtWidgets.QGroupBox("Connection")
        conn_layout = QtWidgets.QVBoxLayout(conn_group)
        conn_layout.setSpacing(7)

        port_row = QtWidgets.QHBoxLayout()
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.refresh_btn = QtWidgets.QPushButton("⟳")
        self.refresh_btn.setObjectName("small")
        self.refresh_btn.setFixedWidth(34)
        self.refresh_btn.setToolTip("Refresh serial port list")
        self.refresh_btn.clicked.connect(self._refresh_ports)
        port_row.addWidget(self.port_combo, 1)
        port_row.addWidget(self.refresh_btn)
        conn_layout.addLayout(port_row)

        baud_row = QtWidgets.QHBoxLayout()
        baud_row.addWidget(QtWidgets.QLabel("Baud"))
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.setEditable(True)
        for baud in ("115200", "230400", "460800", "921600", "57600", "38400"):
            self.baud_combo.addItem(baud)
        baud_row.addWidget(self.baud_combo, 1)
        conn_layout.addLayout(baud_row)

        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.setObjectName("primary")
        self.connect_btn.clicked.connect(self._toggle_connection)
        conn_layout.addWidget(self.connect_btn)

        self.status_label = QtWidgets.QLabel("Not connected")
        self.status_label.setObjectName("status")
        self.status_label.setWordWrap(True)
        conn_layout.addWidget(self.status_label)
        panel_layout.addWidget(conn_group)

        # -- filter --------------------------------------------------------
        filter_group = QtWidgets.QGroupBox("Filter")
        filter_layout = QtWidgets.QVBoxLayout(filter_group)
        filter_layout.setSpacing(7)

        switch_row = QtWidgets.QHBoxLayout()
        switch_label = QtWidgets.QLabel("Kalman filter")
        switch_label.setObjectName("switchLabel")
        self.filter_switch = ToggleSwitch(True)
        self.filter_switch.setToolTip(
            "On: fuse gyro with accelerometer for roll/pitch.\n"
            "Off: integrate the gyro only (raw, drifts)."
        )
        self.filter_switch.toggled.connect(self._on_filter_toggled)
        switch_row.addWidget(switch_label)
        switch_row.addStretch(1)
        switch_row.addWidget(self.filter_switch)
        filter_layout.addLayout(switch_row)

        self.filter_state = QtWidgets.QLabel("Fused: gyro + accelerometer")
        self.filter_state.setObjectName("hint")
        self.filter_state.setWordWrap(True)
        filter_layout.addWidget(self.filter_state)

        mag_row = QtWidgets.QHBoxLayout()
        mag_label = QtWidgets.QLabel("Fuse magnetometer (yaw)")
        mag_label.setObjectName("switchLabel")
        self.mag_switch = ToggleSwitch(False)
        self.mag_switch.setEnabled(False)
        self.mag_switch.setToolTip(
            "Available when an MPU-9250 magnetometer is detected.\n"
            "On: slowly correct gyro yaw drift using the magnetic heading.\n"
            "Off: yaw is driven by the gyro only."
        )
        self.mag_switch.toggled.connect(self._on_mag_toggled)
        mag_row.addWidget(mag_label)
        mag_row.addStretch(1)
        mag_row.addWidget(self.mag_switch)
        filter_layout.addLayout(mag_row)

        self.reset_btn = QtWidgets.QPushButton("Reset position && orientation")
        self.reset_btn.setToolTip("Zero the path, position, velocity and orientation")
        self.reset_btn.clicked.connect(self._reset_pose)
        filter_layout.addWidget(self.reset_btn)
        panel_layout.addWidget(filter_group)

        # -- view ----------------------------------------------------------
        view_group = QtWidgets.QGroupBox("View")
        view_layout = QtWidgets.QVBoxLayout(view_group)
        view_layout.setSpacing(7)

        orientation_row = QtWidgets.QHBoxLayout()
        orientation_label = QtWidgets.QLabel("Orientation only")
        orientation_label.setObjectName("switchLabel")
        self.orientation_switch = ToggleSwitch(False)
        self.orientation_switch.setToolTip(
            "On: show only the sensor orientation.\n"
            "Hides the path, position readouts and acceleration arrow."
        )
        self.orientation_switch.toggled.connect(
            self._on_orientation_only_toggled
        )
        orientation_row.addWidget(orientation_label)
        orientation_row.addStretch(1)
        orientation_row.addWidget(self.orientation_switch)
        view_layout.addLayout(orientation_row)

        orientation_hint = QtWidgets.QLabel(
            "No dead reckoning: the position path is paused and cleared."
        )
        orientation_hint.setObjectName("hint")
        orientation_hint.setWordWrap(True)
        view_layout.addWidget(orientation_hint)
        panel_layout.addWidget(view_group)

        # -- calibration ---------------------------------------------------
        calib_group = QtWidgets.QGroupBox("Calibration")
        calib_layout = QtWidgets.QVBoxLayout(calib_group)
        calib_layout.setSpacing(7)
        self.calib_btn = QtWidgets.QPushButton("Calibrate gyro (hold still)")
        self.calib_btn.clicked.connect(self._start_calibration)
        self.calib_btn.setEnabled(False)
        calib_layout.addWidget(self.calib_btn)
        self.mag_hint = QtWidgets.QLabel(SIX_AXIS_HINT)
        self.mag_hint.setWordWrap(True)
        self.mag_hint.setObjectName("hint")
        calib_layout.addWidget(self.mag_hint)
        panel_layout.addWidget(calib_group)

        # -- live values ---------------------------------------------------
        live_group = QtWidgets.QGroupBox("Live data")
        live_layout = QtWidgets.QFormLayout(live_group)
        live_layout.setLabelAlignment(QtCore.Qt.AlignLeft)
        live_layout.setFormAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignTop)
        live_layout.setHorizontalSpacing(14)
        live_layout.setVerticalSpacing(4)

        self.values: dict[str, QtWidgets.QLabel] = {}
        for key, label in (
            ("roll", "Roll"),
            ("pitch", "Pitch"),
            ("yaw", "Yaw"),
            ("gyro", "Gyro"),
            ("accel", "Accel"),
            ("accel_norm", "|a|"),
            ("mag", "Mag"),
            ("pos", "Position"),
            ("speed", "Speed"),
            ("distance", "Path"),
            ("motion", "Motion"),
            ("rate", "Sample rate"),
            ("bias", "Gyro bias"),
            ("sensor", "Input"),
        ):
            value = QtWidgets.QLabel("–")
            value.setObjectName("value")
            value.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            self.values[key] = value
            live_layout.addRow(label, value)
        panel_layout.addWidget(live_group)

        self.accel_check = QtWidgets.QCheckBox("Show acceleration arrow")
        self.accel_check.setChecked(True)
        self.accel_check.toggled.connect(self._on_accel_toggled)
        panel_layout.addWidget(self.accel_check)

        panel_layout.addStretch(1)

        self.panel_scroll = QtWidgets.QScrollArea()
        self.panel_scroll.setWidget(panel)
        self.panel_scroll.setWidgetResizable(True)
        self.panel_scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.panel_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        self.panel_scroll.setFixedWidth(340)
        root.addWidget(self.panel_scroll)

        self.view = OrientationView()
        root.addWidget(self.view, 1)

        self.setCentralWidget(central)
        self._apply_styles()

    def _apply_styles(self) -> None:
        self.setStyleSheet(
            f"""
            QMainWindow, QWidget {{ background: {BG}; color: {FG};
                font-family: 'Segoe UI', 'Noto Sans', sans-serif; font-size: 12px; }}
            QWidget#panel {{ background: {PANEL}; border: 1px solid {BORDER};
                border-radius: 10px; }}
            QLabel#title {{ font-size: 22px; font-weight: 700; color: {FG}; }}
            QLabel#subtitle {{ color: {MUTED}; margin-top: -6px; }}
            QLabel#status {{ color: {MUTED}; font-size: 11px; }}
            QLabel#hint {{ color: {MUTED}; font-size: 10.5px; }}
            QLabel#switchLabel {{ font-weight: 600; }}
            QLabel#value {{ color: {ACCENT}; font-family: 'Consolas', 'Cascadia Mono', monospace;
                font-size: 12px; }}
            QGroupBox {{ border: 1px solid {BORDER}; border-radius: 7px;
                margin-top: 16px; padding: 10px 8px 8px 8px; font-weight: 600; }}
            QGroupBox::title {{ subcontrol-origin: margin; left: 9px;
                padding: 0 4px; color: {MUTED}; }}
            QComboBox, QLineEdit {{ background: {BG}; border: 1px solid {BORDER};
                border-radius: 5px; padding: 5px 7px; color: {FG}; }}
            QComboBox QAbstractItemView {{ background: {PANEL}; color: {FG};
                selection-background-color: {BORDER}; }}
            QPushButton {{ background: #262b35; border: 1px solid {BORDER};
                border-radius: 6px; padding: 7px 9px; color: {FG}; }}
            QPushButton:hover {{ background: #2f3542; border-color: #3d4553; }}
            QPushButton:pressed {{ background: #20242c; }}
            QPushButton:disabled {{ color: #5c6472; }}
            QPushButton#primary {{ background: #1f6fb2; border-color: #2a86d6;
                font-weight: 600; }}
            QPushButton#primary:hover {{ background: #2380cb; }}
            QPushButton#small {{ padding: 5px; font-size: 14px; }}
            QCheckBox {{ color: {MUTED}; }}
            QFormLayout QLabel {{ color: {MUTED}; }}
            QScrollArea {{ background: transparent; border: none; }}
            QScrollBar:vertical {{ background: transparent; width: 8px; }}
            QScrollBar::handle:vertical {{ background: #3a404d; border-radius: 4px;
                min-height: 30px; }}
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
            """
        )

    # -------------------------------------------------------------- ports
    def _refresh_ports(self) -> None:
        try:
            from serial.tools import list_ports
            ports = list(list_ports.comports())
        except Exception:
            ports = []

        current = self.port_combo.currentData()
        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        for port in ports:
            description = port.description or "serial device"
            self.port_combo.addItem(f"{port.device} — {description}", port.device)
        self.port_combo.addItem(DEMO_PORT, DEMO_PORT)
        if current is not None:
            index = self.port_combo.findData(current)
            if index >= 0:
                self.port_combo.setCurrentIndex(index)
        self.port_combo.blockSignals(False)

    def _select_port(self, port: str | None) -> None:
        if not port:
            return
        index = self.port_combo.findData(port)
        if index < 0:
            self.port_combo.addItem(port, port)
            index = self.port_combo.count() - 1
        self.port_combo.setCurrentIndex(index)

    # ------------------------------------------------------------ connect
    def _toggle_connection(self) -> None:
        if self.worker is None:
            self._connect()
        else:
            self._disconnect("Disconnected")

    def _set_mag_available(self, available: bool) -> None:
        """Enable/disable the magnetometer toggle and reset its state."""
        self.mag_switch.setEnabled(available)
        if available:
            return
        self.mag_switch.blockSignals(True)
        self.mag_switch.setChecked(False)
        self.mag_switch.blockSignals(False)
        self.mag_enabled = False
        self.filter.clear_mag_reference()

    def _connect(self) -> None:
        port = self.port_combo.currentData() or self.port_combo.currentText()
        try:
            baud = int(self.baud_combo.currentText())
        except ValueError:
            self._set_status("Invalid baud rate", error=True)
            return

        self.samples = queue.Queue(maxsize=50000)
        self._has_mag = False
        self._set_mag_available(False)
        # Bias is device-specific: do not carry a previous board's estimate
        # into a new session.  The automatic estimator relearns it.
        self.filter.reset_bias()
        self.mag_hint.setText(SIX_AXIS_HINT)
        self.worker = SerialWorker(port, baud, self.samples)
        self.worker.status.connect(self._set_status)
        self.worker.error.connect(self._on_worker_error)
        self.worker.finished.connect(self._on_worker_finished)
        self.worker.start()

        self.connect_btn.setText("Disconnect")
        self.port_combo.setEnabled(False)
        self.baud_combo.setEnabled(False)
        self.refresh_btn.setEnabled(False)
        self.calib_btn.setEnabled(True)
        self._set_status(f"Opening {port} …")

    def _disconnect(self, message: str = "Disconnected") -> None:
        worker = self.worker
        self.worker = None
        if worker is not None:
            worker.stop()
        self.connect_btn.setText("Connect")
        self.port_combo.setEnabled(True)
        self.baud_combo.setEnabled(True)
        self.refresh_btn.setEnabled(True)
        self.calib_btn.setEnabled(False)
        self._calib_samples = None
        self._has_mag = False
        self._set_mag_available(False)
        self.mag_hint.setText(SIX_AXIS_HINT)
        self._set_status(message)

    def _on_worker_finished(self) -> None:
        # Only react if the worker died on its own (not via _disconnect()).
        if self.worker is not None and self.sender() is self.worker:
            self._disconnect("Connection closed")

    def _on_worker_error(self, message: str) -> None:
        self._set_status(message, error=True)
        if self.worker is not None:
            self._disconnect(message)

    # --------------------------------------------------------- calibration
    def _start_calibration(self) -> None:
        if self.worker is None:
            self._set_status("Connect to a device first", error=True)
            return
        self._calib_samples = []
        self._calib_deadline = time.perf_counter() + 2.0
        self.calib_btn.setEnabled(False)
        self._set_status("Calibrating gyro – keep the sensor still …", warn=True)

    def _finish_calibration(self) -> None:
        samples = self._calib_samples or []
        self._calib_samples = None
        self.calib_btn.setEnabled(self.worker is not None)
        if len(samples) < 10:
            self._set_status("Calibration failed: not enough samples", error=True)
            return
        bias = np.mean(np.asarray(samples), axis=0)
        self.filter.set_gyro_bias(bias)
        self._set_status(
            "Gyro bias set to "
            f"{bias[0]:+.2f}, {bias[1]:+.2f}, {bias[2]:+.2f} °/s",
            ok=True,
        )

    # ------------------------------------------------------------- control
    def _update_filter_state(self) -> None:
        if not self.kf_enabled:
            text = "Bypassed: raw gyro integration (drifts)"
        elif self.mag_enabled:
            text = "Fused: gyro + accelerometer + magnetometer"
        else:
            text = "Fused: gyro + accelerometer"
        self.filter_state.setText(text)

    def _on_filter_toggled(self, checked: bool) -> None:
        self.kf_enabled = bool(checked)
        self._update_filter_state()
        if checked:
            self._set_status("Kalman filter enabled", ok=True)
        else:
            self._set_status("Kalman filter disabled", warn=True)

    def _on_mag_toggled(self, checked: bool) -> None:
        if checked and not self._has_mag:
            # The switch is normally disabled without a magnetometer; keep the
            # state consistent if it is triggered programmatically.
            self.mag_switch.blockSignals(True)
            self.mag_switch.setChecked(False)
            self.mag_switch.blockSignals(False)
            return

        self.mag_enabled = bool(checked)
        # Re-capture the heading on enable (or disable) so switching the
        # correction on never causes the orientation to jump.
        self.filter.clear_mag_reference()
        self._update_filter_state()
        if self.mag_enabled:
            self.mag_hint.setText(MAG_FUSION_HINT)
            self._set_status("Magnetometer yaw fusion enabled", ok=True)
        else:
            self.mag_hint.setText(
                NINE_AXIS_HINT if self._has_mag else SIX_AXIS_HINT
            )
            self._set_status("Magnetometer yaw fusion disabled", warn=True)

    def _on_orientation_only_toggled(self, checked: bool) -> None:
        self.orientation_only = bool(checked)
        self.view.set_orientation_only(self.orientation_only)
        self.accel_check.setEnabled(not self.orientation_only)
        # Start a clean position estimate whenever this mode changes so the
        # hidden/accumulated path cannot jump back into view.
        self.tracker.reset()
        self.path.clear()
        self.view.clear_path()
        if self._last_sample is not None:
            self._update_scene()
            self._update_readouts()
        self.view.draw_idle()
        if self.orientation_only:
            self._set_status("Orientation-only view enabled", ok=True)
        else:
            self._set_status("Orientation and movement tracking enabled", ok=True)

    def _reset_pose(self) -> None:
        accel = self._last_accel
        if accel is None:
            accel = np.array([0.0, 0.0, 1.0])
        self.filter.reset(accel)
        self.raw_q = self.filter.q.copy()
        self.raw_initialised = True
        self.tracker.reset()
        self.path.clear()
        self.view.clear_path()
        if self._last_sample is not None:
            self._update_scene()
        self.view.draw_idle()
        self._set_status("Position and orientation reset", ok=True)

    # --------------------------------------------------------------- loop
    def _on_tick(self) -> None:
        newest = False
        while True:
            try:
                sample = self.samples.get_nowait()
            except queue.Empty:
                break
            self._process_sample(sample)
            newest = True

            if self._calib_samples is not None:
                self._calib_samples.append(sample[1:4].copy())

        now = time.perf_counter()
        if self._calib_samples is not None and now >= self._calib_deadline:
            self._finish_calibration()

        if now - self._rate_time >= 0.5:
            elapsed = now - self._rate_time
            self._rate_hz = (self._sample_count - self._count_mark) / elapsed
            self._count_mark = self._sample_count
            self._rate_time = now

        if newest:
            self._update_scene()
            self._update_readouts()
            self.view.draw_idle()

    def _process_sample(self, sample: np.ndarray) -> None:
        dt = float(sample[0]) / 1000.0
        if dt <= 0.0:
            dt = 0.01
        gyro = sample[1:4]
        accel = sample[4:7]

        mag = None
        if sample.shape[0] >= 10:
            mag_values = sample[7:10]
            if np.all(np.isfinite(mag_values)):
                mag = mag_values
                if not self._has_mag:
                    self._has_mag = True
                    self._set_mag_available(True)
                    self.mag_hint.setText(NINE_AXIS_HINT)

        if not self.raw_initialised:
            norm = float(np.linalg.norm(accel))
            self.raw_q = (
                quat_from_accel(accel)
                if abs(norm - 1.0) < 0.3
                else np.array([1.0, 0.0, 0.0, 0.0])
            )
            self.raw_initialised = True

        # The Kalman filter keeps running in the background so that switching
        # it back on does not cause a jump.
        self.filter.update_from_sample(
            gyro, accel, dt, mag if self.mag_enabled else None
        )
        self.raw_q = integrate_gyro(
            self.raw_q, gyro, dt, self.filter.gyro_bias
        )

        display_q = self.filter.q if self.kf_enabled else self.raw_q
        rotation = quat_to_matrix(display_q)
        if not self.orientation_only:
            # Track with the same bias-corrected gyro the filter uses.
            gyro_for_tracker = gyro - np.rad2deg(self.filter.gyro_bias)
            self.tracker.update(accel, gyro_for_tracker, rotation, dt)

            position = self.tracker.position
            if not self.path or np.linalg.norm(position - self.path[-1]) > 0.001:
                self.path.append(position.copy())

        self._last_sample = sample
        self._last_accel = accel.copy()
        self._sample_count += 1

    def _update_scene(self) -> None:
        accel = self._last_accel
        accel_norm = float(np.linalg.norm(accel)) if accel is not None else 0.0
        display_q = self.filter.q if self.kf_enabled else self.raw_q
        self.view.update_scene(
            rotation=quat_to_matrix(display_q),
            position=self.tracker.position,
            path=np.asarray(self.path),
            euler_deg=np.rad2deg(quat_to_euler(display_q)),
            accel_body=accel,
            rate_hz=self._rate_hz,
            accel_magnitude=accel_norm,
            distance=self.tracker.distance,
            stationary=self.tracker.stationary,
        )

    def _update_readouts(self) -> None:
        sample = self._last_sample
        display_q = self.filter.q if self.kf_enabled else self.raw_q
        euler = np.rad2deg(quat_to_euler(display_q))
        fmt = self.values

        fmt["roll"].setText(f"{euler[0]:+7.1f}°")
        fmt["pitch"].setText(f"{euler[1]:+7.1f}°")
        fmt["yaw"].setText(f"{euler[2]:+7.1f}°")

        if sample is not None:
            gyro = sample[1:4]
            accel = sample[4:7]
            fmt["gyro"].setText(
                f"{gyro[0]:+5.1f} {gyro[1]:+5.1f} {gyro[2]:+5.1f}"
            )
            fmt["accel"].setText(
                f"{accel[0]:+5.2f} {accel[1]:+5.2f} {accel[2]:+5.2f}"
            )
            fmt["accel_norm"].setText(f"{np.linalg.norm(accel):5.3f} g")

            if sample.shape[0] >= 10:
                mag = sample[7:10]
                fmt["mag"].setText(
                    f"{mag[0]:+6.1f} {mag[1]:+6.1f} {mag[2]:+6.1f} µT"
                )
            else:
                fmt["mag"].setText("–")

        if self._has_mag:
            fmt["sensor"].setText(
                "9-axis + mag fused" if self.mag_enabled else "9-axis + mag"
            )
        else:
            fmt["sensor"].setText("6-axis")

        if self.orientation_only:
            fmt["pos"].setText("–")
            fmt["speed"].setText("–")
            fmt["distance"].setText("–")
            fmt["motion"].setText("orientation only")
            fmt["motion"].setStyleSheet(f"color: {MUTED};")
        else:
            pos = self.tracker.position
            fmt["pos"].setText(
                f"{pos[0]:+.2f} {pos[1]:+.2f} {pos[2]:+.2f} m"
            )
            fmt["speed"].setText(
                f"{float(np.linalg.norm(self.tracker.velocity)):5.2f} m/s"
            )
            fmt["distance"].setText(f"{self.tracker.distance:5.2f} m")

            still = self.tracker.stationary
            fmt["motion"].setText("still" if still else "moving")
            fmt["motion"].setStyleSheet(f"color: {OK if still else WARN};")

        fmt["rate"].setText(f"{self._rate_hz:7.1f} Hz")
        bias = np.rad2deg(self.filter.gyro_bias)
        fmt["bias"].setText(f"{bias[0]:+5.1f} {bias[1]:+5.1f} {bias[2]:+5.1f}")

    # ------------------------------------------------------------ helpers
    def _on_accel_toggled(self, checked: bool) -> None:
        self.view.set_show_accel(checked)
        self.view.draw_idle()

    def _set_status(self, message: str, ok: bool = False, warn: bool = False,
                    error: bool = False) -> None:
        color = ERR if error else WARN if warn else OK if ok else MUTED
        self.status_label.setStyleSheet(f"color: {color};")
        self.status_label.setText(message)

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:  # noqa: N802
        self.timer.stop()
        if self.worker is not None:
            worker = self.worker
            self.worker = None
            worker.stop()
        event.accept()
