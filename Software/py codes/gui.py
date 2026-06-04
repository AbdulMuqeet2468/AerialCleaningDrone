"""
ESP32 Serial Communication GUI  —  v3.0
=========================================
Serial format (sent to ESP32):
    servo1,servo2,servo3,motor_state,mode\n

Examples:
    90,45,0,1,ready\n
    90,0,90,0,rest\n
    120,60,30,1,manual\n

Features:
- 3 servo sliders (0–180°)
- Motor ON/OFF toggle
- REST and READY preset buttons (update sliders + send)
- Sends at ~10 Hz continuously, only when values change
- Non-blocking serial I/O via QThread
- Demo mode for UI preview without hardware
- Deep Navy + Electric Cyan theme

Requirements:
    pip install PyQt5 pyserial
"""

import sys
import random
import serial
import serial.tools.list_ports
from datetime import datetime
from typing import Optional, Dict

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QComboBox, QTextEdit, QFrame, QSlider,
    QSizePolicy,
)
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt5.QtGui import QFont, QColor, QPalette, QTextCursor


# ─────────────────────────────────────────────────────────────────────────────
# THEME
# ─────────────────────────────────────────────────────────────────────────────

BAUD_RATE   = 115200
SEND_HZ     = 10          # transmit rate when values have changed

ACCENT      = "#00D9FF"
DIM_ACCENT  = "#0083A3"
DARK_ACCENT = "#002A38"
BG_BLACK    = "#0B0F1A"
PANEL_BG    = "#0F1525"
RED_COLOR   = "#FF4557"
AMBER       = "#FFB300"
GREEN_ON    = "#00FF88"   # motor ON colour

NG  = ACCENT
DG  = DIM_ACCENT
DRK = DARK_ACCENT


# ─────────────────────────────────────────────────────────────────────────────
# SERIAL WORKER
# ─────────────────────────────────────────────────────────────────────────────

class SerialWorker(QThread):
    """Background thread — reads serial lines, emits Qt signals to GUI."""

    data_received      = pyqtSignal(str)
    error_occurred     = pyqtSignal(str)
    connection_changed = pyqtSignal(bool)

    def __init__(self, port: str, baud: int = BAUD_RATE):
        super().__init__()
        self.port = port
        self.baud = baud
        self._running = False
        self.serial_conn: Optional[serial.Serial] = None

    def send_command(self, cmd: str):
        """Write a line to serial — called from the main thread."""
        if self.serial_conn and self.serial_conn.is_open:
            try:
                self.serial_conn.write((cmd + "\n").encode("utf-8"))
            except serial.SerialException as e:
                self.error_occurred.emit(f"Send error: {e}")

    def stop(self):
        self._running = False

    def run(self):
        try:
            self.serial_conn = serial.Serial(self.port, self.baud, timeout=1)
            self._running = True
            self.connection_changed.emit(True)
        except serial.SerialException as e:
            self.error_occurred.emit(f"Cannot open {self.port}: {e}")
            self.connection_changed.emit(False)
            return

        while self._running:
            try:
                if self.serial_conn.in_waiting:
                    raw  = self.serial_conn.readline()
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self.data_received.emit(line)
            except serial.SerialException as e:
                self.error_occurred.emit(f"Read error: {e}")
                break
            except Exception as e:
                self.error_occurred.emit(f"Unexpected error: {e}")
                break

        try:
            if self.serial_conn and self.serial_conn.is_open:
                self.serial_conn.close()
        except Exception:
            pass
        self.connection_changed.emit(False)


# ─────────────────────────────────────────────────────────────────────────────
# DATA PARSER  (feedback from ESP32)
# ─────────────────────────────────────────────────────────────────────────────

class ESP32DataParser:
    """Parse  s1,s2,s3[,motor,mode]  lines echoed back from ESP32."""

    @staticmethod
    def parse(line: str) -> Optional[Dict]:
        try:
            parts = [p.strip() for p in line.split(",")]
            if len(parts) < 3:
                return None
            return {
                "servo1": int(parts[0]),
                "servo2": int(parts[1]),
                "servo3": int(parts[2]),
            }
        except (ValueError, IndexError):
            return None


# ─────────────────────────────────────────────────────────────────────────────
# WIDGETS
# ─────────────────────────────────────────────────────────────────────────────

class ValueCard(QFrame):
    """Telemetry display card."""

    def __init__(self, label: str, unit: str = "°", parent=None):
        super().__init__(parent)
        self.unit = unit
        self.setObjectName("ValueCard")
        self.setStyleSheet(f"""
            QFrame#ValueCard {{
                background: {PANEL_BG};
                border: 1px solid {DG};
                border-radius: 8px;
            }}
        """)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setMinimumHeight(110)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(16, 10, 16, 10)
        lay.setSpacing(4)

        self.lbl = QLabel(label.upper())
        self.lbl.setFont(QFont("Courier New", 11, QFont.Bold))
        self.lbl.setStyleSheet(f"color:{DG}; letter-spacing:2px;")

        self.val_lbl = QLabel(f"---{unit}")
        self.val_lbl.setFont(QFont("Courier New", 30, QFont.Bold))
        self.val_lbl.setStyleSheet(f"color:{NG};")

        lay.addWidget(self.lbl)
        lay.addWidget(self.val_lbl)

    def set_value(self, val):
        self.val_lbl.setText(f"{val}{self.unit}")

    def set_inactive(self):
        self.val_lbl.setText(f"---{self.unit}")


class ServoSliderRow(QFrame):
    """
    Themed slider row with live angle display.
    Emits value_changed(int) on every slider move (GUI updates the send-loop state).
    """

    value_changed = pyqtSignal(int)

    def __init__(self, label: str, default: int = 90, parent=None):
        super().__init__(parent)
        self.setObjectName("SliderRow")
        self.setStyleSheet(f"""
            QFrame#SliderRow {{
                background: {PANEL_BG};
                border: 1px solid {DRK};
                border-radius: 8px;
            }}
        """)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(18, 10, 18, 10)
        outer.setSpacing(6)

        # label + live value
        top = QHBoxLayout()
        self.name_lbl = QLabel(label.upper())
        self.name_lbl.setFont(QFont("Courier New", 12, QFont.Bold))
        self.name_lbl.setStyleSheet(f"color:{DG}; letter-spacing:3px;")

        self.angle_lbl = QLabel(f"{default}°")
        self.angle_lbl.setFont(QFont("Courier New", 20, QFont.Bold))
        self.angle_lbl.setStyleSheet(f"color:{NG};")
        self.angle_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

        top.addWidget(self.name_lbl)
        top.addStretch()
        top.addWidget(self.angle_lbl)

        # slider
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 180)
        self.slider.setValue(default)
        self.slider.setTickPosition(QSlider.TicksBelow)
        self.slider.setTickInterval(30)
        self.slider.setStyleSheet(f"""
            QSlider::groove:horizontal {{
                height: 6px;
                background: {DRK};
                border-radius: 3px;
            }}
            QSlider::sub-page:horizontal {{
                background: qlineargradient(x1:0,y1:0,x2:1,y2:0,
                    stop:0 {DG}, stop:1 {NG});
                border-radius: 3px;
            }}
            QSlider::add-page:horizontal {{
                background: {DRK};
                border-radius: 3px;
            }}
            QSlider::handle:horizontal {{
                width: 22px; height: 22px;
                margin: -8px 0;
                background: {NG};
                border-radius: 11px;
                border: 2px solid {BG_BLACK};
            }}
            QSlider::handle:horizontal:hover {{ background: #ffffff; }}
        """)

        # tick labels
        tick_row = QHBoxLayout()
        tick_row.setContentsMargins(0, 0, 0, 0)
        for v in [0, 30, 60, 90, 120, 150, 180]:
            t = QLabel(str(v))
            t.setFont(QFont("Courier New", 9))
            t.setStyleSheet(f"color:{DRK};")
            t.setAlignment(Qt.AlignCenter)
            tick_row.addWidget(t)
            if v < 180:
                tick_row.addStretch()

        outer.addLayout(top)
        outer.addWidget(self.slider)
        outer.addLayout(tick_row)

        self.slider.valueChanged.connect(self._on_changed)

    def _on_changed(self, val: int):
        self.angle_lbl.setText(f"{val}°")
        self.value_changed.emit(val)

    def value(self) -> int:
        return self.slider.value()

    def set_value(self, val: int):
        # Block signals so programmatic preset changes don't re-trigger mode=manual
        self.slider.blockSignals(True)
        self.slider.setValue(val)
        self.angle_lbl.setText(f"{val}°")
        self.slider.blockSignals(False)


class StatusDot(QLabel):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(14, 14)
        self.set_disconnected()

    def set_connected(self):
        self.setStyleSheet(f"background:{NG}; border-radius:7px; border:1px solid {NG};")

    def set_disconnected(self):
        self.setStyleSheet(f"background:{RED_COLOR}; border-radius:7px; border:1px solid {RED_COLOR};")


# ─────────────────────────────────────────────────────────────────────────────
# MAIN WINDOW
# ─────────────────────────────────────────────────────────────────────────────

class ESP32GUI(QMainWindow):
    """
    Main window.
    Outgoing format:  servo1,servo2,servo3,motor_state,mode\n
    Sent at ~10 Hz via QTimer, but only when values have changed.
    """

    def __init__(self):
        super().__init__()
        self.worker: Optional[SerialWorker] = None
        self._demo_mode = False

        # ── shared state ──────────────────────────────────────────────────
        self._angles      = [90, 90, 90]   # servo angles
        self._motor       = 0              # 0 = OFF, 1 = ON
        self._mode        = "rest"         # "rest" | "ready" | "manual"
        self._last_sent   = ""             # duplicate suppression

        self._setup_window()
        self._build_ui()
        self._refresh_ports()

        # ── 10 Hz send timer ──────────────────────────────────────────────
        self._send_timer = QTimer(self)
        self._send_timer.setInterval(1000 // SEND_HZ)   # 100 ms
        self._send_timer.timeout.connect(self._tick_send)
        self._send_timer.start()

        # ── demo feedback timer ───────────────────────────────────────────
        self._demo_timer = QTimer(self)
        self._demo_timer.timeout.connect(self._demo_tick)

        # ── title animation timer ─────────────────────────────────────────
        self._scan_dots = 0
        self._idle_timer = QTimer(self)
        self._idle_timer.timeout.connect(self._tick_idle)
        self._idle_timer.start(700)

    # ── window ────────────────────────────────────────────────────────────

    def _setup_window(self):
        self.setWindowTitle("ESP32 SERVO CONTROL")
        self.setMinimumSize(820, 920)
        self.resize(960, 980)
        self.setStyleSheet(f"""
            QMainWindow, QWidget {{
                background: {BG_BLACK};
                color: {ACCENT};
                font-family: 'Courier New', monospace;
            }}
            QTextEdit {{
                background: {PANEL_BG};
                color: {DIM_ACCENT};
                border: 1px solid {DARK_ACCENT};
                border-radius: 4px;
                font-family: 'Courier New';
                font-size: 13px;
                padding: 6px;
            }}
            QComboBox {{
                background: {PANEL_BG};
                color: {ACCENT};
                border: 1px solid {DIM_ACCENT};
                border-radius: 4px;
                padding: 5px 10px;
                font-family: 'Courier New';
                font-size: 13px;
            }}
            QComboBox::drop-down {{ border:none; width:20px; }}
            QComboBox QAbstractItemView {{
                background: {PANEL_BG};
                color: {ACCENT};
                selection-background-color: {DARK_ACCENT};
            }}
            QScrollBar:vertical {{
                background:{PANEL_BG}; width:6px; border:none;
            }}
            QScrollBar::handle:vertical {{
                background:{DIM_ACCENT}; border-radius:3px;
            }}
            QLabel {{ background:transparent; }}
        """)

    # ── UI assembly ───────────────────────────────────────────────────────

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(22, 18, 22, 18)
        root.setSpacing(14)

        root.addWidget(self._build_header())
        root.addWidget(self._divider())
        root.addWidget(self._build_telemetry())
        root.addWidget(self._divider())
        root.addWidget(self._build_sliders())
        root.addWidget(self._divider())
        root.addWidget(self._build_controls())   # motor + mode buttons
        root.addWidget(self._divider())
        root.addWidget(self._build_connection())
        root.addWidget(self._divider())
        root.addWidget(self._build_log())

    def _divider(self) -> QFrame:
        f = QFrame()
        f.setFrameShape(QFrame.HLine)
        f.setStyleSheet(f"background:{DRK}; max-height:1px; border:none;")
        return f

    def _sec_label(self, text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setFont(QFont("Courier New", 10))
        lbl.setStyleSheet(f"color:{DG}; letter-spacing:3px;")
        return lbl

    # ── header ────────────────────────────────────────────────────────────

    def _build_header(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)

        self.title_lbl = QLabel("Aerial Cleaning Robotic Arm: Scanning...")
        self.title_lbl.setFont(QFont("Courier New", 16, QFont.Bold))
        self.title_lbl.setStyleSheet(f"color:{NG}; letter-spacing:4px;")

        # live mode badge
        self.mode_badge = QLabel("[ REST ]")
        self.mode_badge.setFont(QFont("Courier New", 11, QFont.Bold))
        self.mode_badge.setStyleSheet(f"color:{AMBER}; letter-spacing:3px;")
        self.mode_badge.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

        lay.addWidget(self.title_lbl)
        lay.addStretch()
        lay.addWidget(self.mode_badge)
        return w

    # ── telemetry cards ───────────────────────────────────────────────────

    def _build_telemetry(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        lay.addWidget(self._sec_label("// LIVE FEEDBACK"))

        row = QHBoxLayout()
        row.setSpacing(10)
        self.card_s1 = ValueCard("Servo 1")
        self.card_s2 = ValueCard("Servo 2")
        self.card_s3 = ValueCard("Servo 3")
        for c in (self.card_s1, self.card_s2, self.card_s3):
            row.addWidget(c)
        lay.addLayout(row)
        return w

    # ── sliders ───────────────────────────────────────────────────────────

    def _build_sliders(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)
        lay.addWidget(self._sec_label("// SERVO CONTROL"))

        self.slider_s1 = ServoSliderRow("Servo 1", default=90)
        self.slider_s2 = ServoSliderRow("Servo 2", default=0)
        self.slider_s3 = ServoSliderRow("Servo 3", default=90)

        # slider moved → switch to manual
        self.slider_s1.value_changed.connect(lambda v: self._on_slider_moved(0, v))
        self.slider_s2.value_changed.connect(lambda v: self._on_slider_moved(1, v))
        self.slider_s3.value_changed.connect(lambda v: self._on_slider_moved(2, v))

        for sl in (self.slider_s1, self.slider_s2, self.slider_s3):
            lay.addWidget(sl)

        return w

    # ── motor toggle + mode buttons ───────────────────────────────────────

    def _build_controls(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)
        lay.addWidget(self._sec_label("// MOTOR & MODE"))

        row = QHBoxLayout()
        row.setSpacing(12)

        # ── Motor toggle ──────────────────────────────────────────────────
        self.motor_btn = QPushButton("MOTOR: OFF")
        self.motor_btn.setFont(QFont("Courier New", 13, QFont.Bold))
        self.motor_btn.setMinimumHeight(54)
        self.motor_btn.setCursor(Qt.PointingHandCursor)
        self._style_motor_btn()
        self.motor_btn.clicked.connect(self._toggle_motor)

        # ── REST preset ───────────────────────────────────────────────────
        self.rest_btn = QPushButton("REST")
        self.rest_btn.setFont(QFont("Courier New", 13, QFont.Bold))
        self.rest_btn.setMinimumHeight(54)
        self.rest_btn.setCursor(Qt.PointingHandCursor)
        self.rest_btn.setToolTip("S1=90  S2=0  S3=90  Motor=OFF")
        self._style_preset_btn(self.rest_btn, active=True)   # starts in REST
        self.rest_btn.clicked.connect(self._set_rest)

        # ── READY preset ──────────────────────────────────────────────────
        self.ready_btn = QPushButton("READY")
        self.ready_btn.setFont(QFont("Courier New", 13, QFont.Bold))
        self.ready_btn.setMinimumHeight(54)
        self.ready_btn.setCursor(Qt.PointingHandCursor)
        self.ready_btn.setToolTip("S1=90  S2=45  S3=0  Motor=ON")
        self._style_preset_btn(self.ready_btn, active=False)
        self.ready_btn.clicked.connect(self._set_ready)

        row.addWidget(self.motor_btn, 2)
        row.addWidget(self.rest_btn,  1)
        row.addWidget(self.ready_btn, 1)
        lay.addLayout(row)
        return w

    # ── connection bar ────────────────────────────────────────────────────

    def _build_connection(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)

        lay.addWidget(self._sec_label("// CONNECTION"))

        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(170)

        refresh_btn = QPushButton("⟳")
        refresh_btn.setFixedWidth(36)
        refresh_btn.setFont(QFont("Courier New", 15))
        refresh_btn.setCursor(Qt.PointingHandCursor)
        refresh_btn.setToolTip("Refresh COM ports")
        refresh_btn.setStyleSheet(f"""
            QPushButton {{ background:transparent; color:{DG};
                border:1px solid {DRK}; border-radius:4px; }}
            QPushButton:hover {{ color:{NG}; border-color:{DG}; }}
        """)
        refresh_btn.clicked.connect(self._refresh_ports)

        self.connect_btn = QPushButton("CONNECT")
        self.connect_btn.setFont(QFont("Courier New", 13, QFont.Bold))
        self.connect_btn.setMinimumHeight(48)
        self.connect_btn.setMinimumWidth(155)
        self.connect_btn.setCursor(Qt.PointingHandCursor)
        self._style_connect_btn(False)
        self.connect_btn.clicked.connect(self._toggle_connection)

        self.demo_btn = QPushButton("DEMO")
        self.demo_btn.setFont(QFont("Courier New", 13, QFont.Bold))
        self.demo_btn.setMinimumHeight(48)
        self.demo_btn.setMinimumWidth(115)
        self.demo_btn.setCursor(Qt.PointingHandCursor)
        self._style_demo_btn(False)
        self.demo_btn.clicked.connect(self._toggle_demo)

        self.status_dot = StatusDot()
        self.status_lbl = QLabel("DISCONNECTED")
        self.status_lbl.setFont(QFont("Courier New", 12, QFont.Bold))
        self.status_lbl.setStyleSheet(f"color:{RED_COLOR}; letter-spacing:2px;")

        lay.addWidget(self.port_combo)
        lay.addWidget(refresh_btn)
        lay.addWidget(self.connect_btn)
        lay.addWidget(self.demo_btn)
        lay.addSpacing(8)
        lay.addWidget(self.status_dot)
        lay.addWidget(self.status_lbl)
        lay.addStretch()
        return w

    # ── log ───────────────────────────────────────────────────────────────

    def _build_log(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        hdr = QHBoxLayout()
        hdr.addWidget(self._sec_label("// STATUS LOG"))
        hdr.addStretch()

        clear_btn = QPushButton("CLEAR")
        clear_btn.setFont(QFont("Courier New", 8, QFont.Bold))
        clear_btn.setFixedSize(62, 24)
        clear_btn.setCursor(Qt.PointingHandCursor)
        clear_btn.setStyleSheet(f"""
            QPushButton {{ background:transparent; color:{DG};
                border:1px solid {DRK}; border-radius:3px; letter-spacing:2px; }}
            QPushButton:hover {{ color:{NG}; border-color:{DG}; }}
        """)
        clear_btn.clicked.connect(lambda: self.log_box.clear())
        hdr.addWidget(clear_btn)

        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMinimumHeight(140)
        self.log_box.setMaximumHeight(200)

        lay.addLayout(hdr)
        lay.addWidget(self.log_box)
        return w

    # ── style helpers ─────────────────────────────────────────────────────

    def _style_connect_btn(self, connected: bool):
        if connected:
            self.connect_btn.setText("DISCONNECT")
            self.connect_btn.setStyleSheet(f"""
                QPushButton {{ background:transparent; color:{RED_COLOR};
                    border:1px solid {RED_COLOR}; border-radius:4px;
                    letter-spacing:3px; padding:8px 16px; }}
                QPushButton:hover {{ background:rgba(255,69,87,0.12); }}
            """)
        else:
            self.connect_btn.setText("CONNECT")
            self.connect_btn.setStyleSheet(f"""
                QPushButton {{ background:{DRK}; color:{NG};
                    border:1px solid {NG}; border-radius:4px;
                    letter-spacing:3px; padding:8px 16px; }}
                QPushButton:hover {{ background:{DG}; color:#000; }}
            """)

    def _style_demo_btn(self, active: bool):
        if active:
            self.demo_btn.setStyleSheet(f"""
                QPushButton {{ background:rgba(255,179,0,0.15); color:{AMBER};
                    border:2px solid {AMBER}; border-radius:4px;
                    letter-spacing:3px; padding:8px 16px; }}
            """)
        else:
            self.demo_btn.setStyleSheet(f"""
                QPushButton {{ background:transparent; color:{AMBER};
                    border:1px solid {AMBER}; border-radius:4px;
                    letter-spacing:3px; padding:8px 16px; }}
                QPushButton:hover {{ background:rgba(255,179,0,0.12); }}
            """)

    def _style_motor_btn(self):
        if self._motor:
            self.motor_btn.setText("MOTOR: ON")
            self.motor_btn.setStyleSheet(f"""
                QPushButton {{ background:{DARK_ACCENT}; color:{GREEN_ON};
                    border:2px solid {GREEN_ON}; border-radius:6px;
                    letter-spacing:3px; padding:10px 20px; }}
                QPushButton:hover {{ background:rgba(0,255,136,0.12); }}
            """)
        else:
            self.motor_btn.setText("MOTOR: OFF")
            self.motor_btn.setStyleSheet(f"""
                QPushButton {{ background:transparent; color:{RED_COLOR};
                    border:2px solid {RED_COLOR}; border-radius:6px;
                    letter-spacing:3px; padding:10px 20px; }}
                QPushButton:hover {{ background:rgba(255,69,87,0.12); }}
            """)

    def _style_preset_btn(self, btn: QPushButton, active: bool):
        if active:
            btn.setStyleSheet(f"""
                QPushButton {{ background:{DRK}; color:{NG};
                    border:2px solid {NG}; border-radius:6px;
                    letter-spacing:3px; padding:10px; }}
            """)
        else:
            btn.setStyleSheet(f"""
                QPushButton {{ background:transparent; color:{DG};
                    border:1px solid {DRK}; border-radius:6px;
                    letter-spacing:3px; padding:10px; }}
                QPushButton:hover {{ color:{NG}; border-color:{DG}; }}
            """)

    def _update_mode_badge(self):
        labels = {"rest": "[ REST ]", "ready": "[ READY ]", "manual": "[ MANUAL ]"}
        colors = {"rest": AMBER, "ready": GREEN_ON, "manual": NG}
        m = self._mode
        self.mode_badge.setText(labels.get(m, m.upper()))
        self.mode_badge.setStyleSheet(f"color:{colors.get(m, NG)}; letter-spacing:3px;")

    # ── preset logic ──────────────────────────────────────────────────────

    def _set_rest(self):
        """REST: S1=90, S2=0, S3=90, Motor=OFF"""
        self._angles = [90, 0, 90]
        self._motor  = 0
        self._mode   = "rest"
        self._apply_preset()

    def _set_ready(self):
        """READY: S1=90, S2=45, S3=0, Motor=ON"""
        self._angles = [90, 45, 0]
        self._motor  = 1
        self._mode   = "ready"
        self._apply_preset()

    def _apply_preset(self):
        # update sliders silently (blockSignals inside set_value)
        self.slider_s1.set_value(self._angles[0])
        self.slider_s2.set_value(self._angles[1])
        self.slider_s3.set_value(self._angles[2])
        # mirror preset values into telemetry cards immediately
        self.card_s1.set_value(self._angles[0])
        self.card_s2.set_value(self._angles[1])
        self.card_s3.set_value(self._angles[2])
        self._style_motor_btn()
        self._style_preset_btn(self.rest_btn,  self._mode == "rest")
        self._style_preset_btn(self.ready_btn, self._mode == "ready")
        self._update_mode_badge()
        # force send immediately (clear last_sent so tick picks it up)
        self._last_sent = ""

    # ── slider moved → manual mode ────────────────────────────────────────

    def _on_slider_moved(self, idx: int, val: int):
        self._angles[idx] = val
        # Mirror slider value directly into the telemetry cards
        cards = [self.card_s1, self.card_s2, self.card_s3]
        cards[idx].set_value(val)
        if self._mode != "manual":
            self._mode = "manual"
            self._style_preset_btn(self.rest_btn,  False)
            self._style_preset_btn(self.ready_btn, False)
            self._update_mode_badge()

    # ── motor toggle ──────────────────────────────────────────────────────

    def _toggle_motor(self):
        self._motor = 1 - self._motor   # flip 0↔1
        if self._mode not in ("manual",):
            self._mode = "manual"
            self._style_preset_btn(self.rest_btn,  False)
            self._style_preset_btn(self.ready_btn, False)
            self._update_mode_badge()
        self._style_motor_btn()
        self._last_sent = ""   # force resend

    # ── 10 Hz send loop ───────────────────────────────────────────────────

    def _tick_send(self):
        """Called every 100 ms. Builds the CSV packet and sends only if changed."""
        cmd = (
            f"{self._angles[0]},"
            f"{self._angles[1]},"
            f"{self._angles[2]},"
            f"{self._motor},"
            f"{self._mode}"
        )
        if cmd == self._last_sent:
            return   # duplicate suppression

        self._last_sent = cmd

        if self.worker and self.worker.isRunning():
            self.worker.send_command(cmd)
            self._log(f"[TX] {cmd}", color=NG)
        elif self._demo_mode:
            self._log(f"[TX/DEMO] {cmd}", color=AMBER)

    # ── port refresh ──────────────────────────────────────────────────────

    def _refresh_ports(self):
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        for p in ports:
            self.port_combo.addItem(p.device)
        if not ports:
            self.port_combo.addItem("No ports found")
        self._log(f"[SYS] Found {len(ports)} port(s)", color=DG)

    # ── connect / disconnect ──────────────────────────────────────────────

    def _toggle_connection(self):
        if self.worker and self.worker.isRunning():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.port_combo.currentText()
        if not port or port == "No ports found":
            self._log("[ERR] No valid port selected.", color=RED_COLOR)
            return
        self._log(f"[SYS] Connecting to {port} @ {BAUD_RATE} baud…", color=AMBER)
        self.worker = SerialWorker(port, BAUD_RATE)
        self.worker.data_received.connect(self._on_data_received)
        self.worker.error_occurred.connect(self._on_error)
        self.worker.connection_changed.connect(self._on_connection_changed)
        self.worker.start()

    def _disconnect(self):
        if self.worker:
            self.worker.stop()
            self.worker.wait(2000)
        self._log("[SYS] Disconnected by user.", color=AMBER)
        self._reset_cards()

    def _on_connection_changed(self, connected: bool):
        if connected:
            self.status_dot.set_connected()
            self.status_lbl.setText("CONNECTED")
            self.status_lbl.setStyleSheet(f"color:{NG}; letter-spacing:2px;")
            self._style_connect_btn(True)
            self._last_sent = ""   # force first packet on connect
            self._log(f"[SYS] Connected to {self.port_combo.currentText()}", color=NG)
        else:
            self.status_dot.set_disconnected()
            self.status_lbl.setText("DISCONNECTED")
            self.status_lbl.setStyleSheet(f"color:{RED_COLOR}; letter-spacing:2px;")
            self._style_connect_btn(False)
            self._reset_cards()

    # ── incoming data ─────────────────────────────────────────────────────

    def _on_data_received(self, line: str):
        parsed = ESP32DataParser.parse(line)
        if parsed:
            self.card_s1.set_value(parsed["servo1"])
            self.card_s2.set_value(parsed["servo2"])
            self.card_s3.set_value(parsed["servo3"])
            self._log(
                f"[RX] S1={parsed['servo1']}°  S2={parsed['servo2']}°  S3={parsed['servo3']}°",
                color=DG,
            )
        else:
            self._log(f"[RAW] {line}", color=AMBER)

    def _on_error(self, msg: str):
        self._log(f"[ERR] {msg}", color=RED_COLOR)

    # ── demo mode ─────────────────────────────────────────────────────────

    def _toggle_demo(self):
        if self._demo_mode:
            self._demo_mode = False
            self._demo_timer.stop()
            self.demo_btn.setText("DEMO")
            self._style_demo_btn(False)
            self._on_connection_changed(False)
            self._log("[SYS] Demo mode stopped.", color=AMBER)
        else:
            if self.worker and self.worker.isRunning():
                self._log("[ERR] Disconnect serial before starting demo.", color=RED_COLOR)
                return
            self._demo_mode = True
            self._last_sent = ""
            self._demo_timer.start(800)
            self.demo_btn.setText("STOP DEMO")
            self._style_demo_btn(True)
            self.status_dot.set_connected()
            self.status_lbl.setText("DEMO MODE")
            self.status_lbl.setStyleSheet(f"color:{AMBER}; letter-spacing:2px;")
            self._log("[SYS] Demo mode started.", color=AMBER)

    def _demo_tick(self):
        """Simulate ESP32 feedback — echoes back current slider values with ±2° noise."""
        def noise(v):
            return max(0, min(180, v + random.randint(-2, 2)))
        fake = f"{noise(self._angles[0])},{noise(self._angles[1])},{noise(self._angles[2])}"
        self._on_data_received(fake)

    # ── log ───────────────────────────────────────────────────────────────

    def _log(self, msg: str, color: str = DIM_ACCENT):
        ts   = datetime.now().strftime("%H:%M:%S")
        html = (
            f'<span style="color:{DG};">[{ts}]</span> '
            f'<span style="color:{color};">{msg}</span>'
        )
        self.log_box.append(html)
        cur = self.log_box.textCursor()
        cur.movePosition(QTextCursor.End)
        self.log_box.setTextCursor(cur)

    def _reset_cards(self):
        # Keep showing last commanded angles even after disconnect
        self.card_s1.set_value(self._angles[0])
        self.card_s2.set_value(self._angles[1])
        self.card_s3.set_value(self._angles[2])

    # ── title animation ───────────────────────────────────────────────────

    def _tick_idle(self):
        dots = "." * (self._scan_dots % 4)
        self._scan_dots += 1
        live = (self.worker and self.worker.isRunning()) or self._demo_mode
        suffix = " ◈ LIVE" if live else f": Scanning{dots}"
        self.title_lbl.setText(f"Aerial Cleaning Robotic Arm{suffix}")

    # ── shutdown ──────────────────────────────────────────────────────────

    def closeEvent(self, event):
        self._send_timer.stop()
        self._demo_timer.stop()
        self._idle_timer.stop()
        if self.worker and self.worker.isRunning():
            self.worker.stop()
            self.worker.wait(2000)
        event.accept()


# ─────────────────────────────────────────────────────────────────────────────
# ENTRY POINT
# ─────────────────────────────────────────────────────────────────────────────

def main():
    app = QApplication(sys.argv)
    app.setApplicationName("ESP32 Servo Control")
    app.setStyle("Fusion")

    pal = QPalette()
    pal.setColor(QPalette.Window,          QColor(BG_BLACK))
    pal.setColor(QPalette.WindowText,      QColor(ACCENT))
    pal.setColor(QPalette.Base,            QColor(PANEL_BG))
    pal.setColor(QPalette.AlternateBase,   QColor("#111827"))
    pal.setColor(QPalette.Text,            QColor(ACCENT))
    pal.setColor(QPalette.Button,          QColor(PANEL_BG))
    pal.setColor(QPalette.ButtonText,      QColor(ACCENT))
    pal.setColor(QPalette.Highlight,       QColor(DIM_ACCENT))
    pal.setColor(QPalette.HighlightedText, QColor(BG_BLACK))
    app.setPalette(pal)

    win = ESP32GUI()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()