import sys
import math
import cmath
import struct
import csv
import json
import tempfile
import os
import time
import threading
from pathlib import Path
import serial
from serial.tools import list_ports
import numpy as np
import pyqtgraph as pg

from PyQt6.QtCore import QThread, pyqtSignal, Qt, QPointF, QRectF, QTimer
from PyQt6.QtGui import QPainter, QColor, QPen, QFont, QPixmap, QPolygonF, QIcon
from PyQt6.QtWidgets import (
    QApplication, QDoubleSpinBox, QSpinBox, QFormLayout, QHeaderView, QLabel,
    QMainWindow, QMessageBox, QPushButton, QTableWidget, QTableWidgetItem,
    QVBoxLayout, QHBoxLayout, QWidget, QTabWidget, QProgressBar, QFrame, QSplitter, QScrollArea,
)

SWEEP_POINTS = 71
CENTER_INDEX = SWEEP_POINTS // 2


def validate_frequency_range(center_hz, span_hz):
    step_hz = round(span_hz / (SWEEP_POINTS - 1))
    if step_hz <= 0 or center_hz - CENTER_INDEX * step_hz < 1_100_000_000 or center_hz + CENTER_INDEX * step_hz > 3_000_000_000:
        raise ValueError("The full sweep must stay between 1100 and 3000 MHz.")


ESP32_IDENTITY = "PE44820-CTRL"
_esp32_identified = {}  # (port, USB serial number) -> True if it runs the PE44820 controller firmware
_esp32_lock = threading.Lock()


def is_phase_controller(port_info):
    """Ask an Espressif USB port once whether it runs the PE44820 controller firmware; remember the answer."""
    key = (port_info.device, port_info.serial_number)
    with _esp32_lock:
        if key not in _esp32_identified:
            found = False
            try:
                with serial.Serial(port_info.device, 115200, timeout=0.5) as device:
                    device.reset_input_buffer()
                    device.write(b"ID\n")
                    deadline = time.monotonic() + 1.5
                    while not found and time.monotonic() < deadline:
                        # Skip any other output (e.g. boot messages) until the identity line arrives.
                        found = device.readline().decode("ascii", errors="replace").strip().startswith(ESP32_IDENTITY)
            except serial.SerialException:
                return False  # port busy or unavailable: try again next time
            _esp32_identified[key] = found
        return _esp32_identified[key]


def find_device_port(device):
    ports = list_ports.comports()
    if device == "NanoVNA":
        matches = [p.device for p in ports if "VID_04B4&PID_0008" in p.hwid.upper() or (p.vid, p.pid) == (0x04B4, 0x0008)]
    else:
        matches = [p.device for p in ports if p.vid == 0x303A and is_phase_controller(p)]
    if len(matches) != 1:
        raise RuntimeError(f"{device}: " + ("not detected" if not matches else "multiple matching ports detected"))
    return matches[0]


def measure_s21(center_hz, span_hz):
    validate_frequency_range(center_hz, span_hz)
    points = SWEEP_POINTS
    step_hz = round(span_hz / (points - 1))
    start_hz = center_hz - CENTER_INDEX * step_hz
    if start_hz < 50_000 or start_hz + (points - 1) * step_hz > 3_000_000_000:
        raise ValueError("Sweep must be within 0.05 to 3000 MHz.")
    if step_hz <= 0:
        raise ValueError("Span must be greater than zero.")

    with serial.Serial(find_device_port("NanoVNA"), timeout=3) as device:
        device.write(bytes((0x23, 0x00)) + struct.pack("<Q", start_hz))
        device.write(bytes((0x23, 0x10)) + struct.pack("<Q", step_hz))
        device.write(bytes((0x21, 0x20)) + struct.pack("<H", points))
        device.write(bytes((0x21, 0x22)) + struct.pack("<H", 1))
        device.write(bytes((0x20, 0x30, 0)))
        measurements = {}
        deadline = time.monotonic() + 15
        while len(measurements) < points and time.monotonic() < deadline:
            device.write(bytes((0x18, 0x30, 1)))
            record = device.read(32)
            if len(record) != 32:
                raise TimeoutError("Incomplete measurement record.")
            fwd_re, fwd_im, _, _, tx_re, tx_im, index = struct.unpack("<6iH6x", record)
            if index >= points:
                continue
            forward = complex(fwd_re, fwd_im)
            if forward == 0:
                raise ValueError("Zero reference signal.")
            measurements[index] = complex(tx_re, tx_im) / forward
        if len(measurements) != points:
            raise TimeoutError(f"Received {len(measurements)} of {points} points.")

    result = []
    for index in range(points):
        value = measurements[index]
        gain = 20 * math.log10(abs(value)) if value else float("-inf")
        result.append((start_hz + index * step_hz, gain, math.degrees(cmath.phase(value))))
    return result

APP_DIR = Path(sys.executable).resolve().parent if getattr(sys, "frozen", False) else Path(__file__).resolve().parent
ASSET_DIR = Path(__file__).resolve().parent
REFERENCE_FILE = APP_DIR / "through_reference.json"
SWEEP_FILE = APP_DIR / "phase_sweep.csv"
REPEATABILITY_FILE = APP_DIR / "repeatability.csv"
CALIBRATION_FILE = APP_DIR / "phase_calibration.json"


def set_phase(device, word):
    device.write(f"{word}\n".encode("ascii"))
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        reply = device.readline().decode("ascii", errors="replace").strip()
        if reply == f"OK {word}":
            return
        if reply == "ERROR":
            raise RuntimeError(f"ESP32 rejected word {word}")
    raise RuntimeError(f"ESP32 response for {word}: timeout")


class Measurement(QThread):
    finished_measurement = pyqtSignal(object)
    failed = pyqtSignal(str)
    progress = pyqtSignal(int)

    def __init__(self, center_hz, span_hz):
        super().__init__()
        self.center_hz = center_hz
        self.span_hz = span_hz

    def run(self):
        try:
            sweeps = []
            for index in range(10):
                if self.isInterruptionRequested():
                    return
                rows = measure_s21(self.center_hz, self.span_hz)
                if sweeps and [row[0] for row in rows] != [row[0] for row in sweeps[0]]:
                    raise ValueError("Reference sweep frequencies do not match")
                sweeps.append(rows)
                self.progress.emit(index + 1)
            if self.isInterruptionRequested():
                return
            result = []
            for index, (frequency, _, _) in enumerate(sweeps[0]):
                values = [10 ** (rows[index][1] / 20) * cmath.exp(1j * math.radians(rows[index][2])) for rows in sweeps]
                average = sum(values) / len(values)
                if abs(average) == 0:
                    raise ValueError("Zero averaged reference signal")
                result.append((frequency, 20 * math.log10(abs(average)), math.degrees(cmath.phase(average))))
            self.finished_measurement.emit(result)
        except Exception as error:
            self.failed.emit(str(error))


class PhaseSweep(QThread):
    point = pyqtSignal(int, object)
    failed = pyqtSignal(str)
    complete = pyqtSignal()

    def __init__(self, center_hz, span_hz):
        super().__init__()
        self.center_hz = center_hz
        self.span_hz = span_hz

    def run(self):
        try:
            with serial.Serial(find_device_port("ESP32"), 115200, timeout=3) as device:
                device.reset_input_buffer()
                for word in range(256):
                    if self.isInterruptionRequested():
                        return
                    set_phase(device, word)
                    self.msleep(100)
                    self.point.emit(word, measure_s21(self.center_hz, self.span_hz)[CENTER_INDEX])
            self.complete.emit()
        except Exception as error:
            self.failed.emit(str(error))


class RepeatabilitySweep(QThread):
    point = pyqtSignal(int, int, object)
    failed = pyqtSignal(str)
    complete = pyqtSignal()

    def __init__(self, center_hz, span_hz):
        super().__init__()
        self.center_hz = center_hz
        self.span_hz = span_hz

    def run(self):
        try:
            with serial.Serial(find_device_port("ESP32"), 115200, timeout=3) as device:
                device.reset_input_buffer()
                for run in range(10):
                    for word in range(256):
                        if self.isInterruptionRequested():
                            return
                        set_phase(device, word)
                        self.msleep(100)
                        self.point.emit(run, word, measure_s21(self.center_hz, self.span_hz)[CENTER_INDEX])
            if self.isInterruptionRequested():
                return
            self.complete.emit()
        except Exception as error:
            self.failed.emit(str(error))


class PhaseSelector(QWidget):
    changed = pyqtSignal(float)
    released = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.angle = 0.0
        self.measured_text = "—"
        self.setMinimumSize(280, 280)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        center = QPointF(self.width() / 2, self.height() / 2)
        radius = min(self.width(), self.height()) * 0.32
        painter.setPen(QPen(QColor("#486276"), 2))
        painter.setBrush(QColor("#101a27"))
        painter.drawEllipse(center, radius, radius)
        painter.setFont(QFont("Segoe UI", 11))
        for angle, label in ((0, "0°"), (90, "90°"), (180, "180°"), (270, "270°")):
            radians = math.radians(angle)
            x = center.x() + (radius + 23) * math.sin(radians)
            y = center.y() - (radius + 23) * math.cos(radians)
            painter.setPen(QColor("#b9cddd"))
            painter.drawText(int(x - 23), int(y - 10), 46, 20, Qt.AlignmentFlag.AlignCenter, label)
        radians = math.radians(self.angle)
        point = QPointF(center.x() + radius * math.sin(radians), center.y() - radius * math.cos(radians))
        painter.setPen(QPen(QColor("#42d2ce"), 2))
        line_start = QPointF(center.x() + 90 * math.sin(radians), center.y() - 90 * math.cos(radians))
        painter.drawLine(line_start, point)
        painter.setBrush(QColor("#42d2ce"))
        painter.drawEllipse(point, 9, 9)
        label_point = QPointF(center.x() + (radius + 48) * math.sin(radians), center.y() - (radius + 48) * math.cos(radians))
        painter.setPen(QColor("#42d2ce"))
        painter.setFont(QFont("Segoe UI", 16, QFont.Weight.DemiBold))
        painter.drawText(int(label_point.x() - 38), int(label_point.y() - 16), 76, 32, Qt.AlignmentFlag.AlignCenter, f"{round(self.angle) % 360}°")
        painter.setPen(QColor("#f2f8fb"))
        painter.setFont(QFont("Segoe UI", 20, QFont.Weight.DemiBold))
        painter.drawText(int(center.x() - 100), int(center.y() - 21), 200, 42, Qt.AlignmentFlag.AlignCenter, self.measured_text)
        painter.setPen(QColor("#93a9bc"))
        painter.setFont(QFont("Segoe UI", 9))
        painter.drawText(int(center.x() - 80), int(center.y() + 22), 160, 20, Qt.AlignmentFlag.AlignCenter, "MEASURED PHASE")

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.set_from_position(event.position())

    def mouseMoveEvent(self, event):
        if event.buttons() & Qt.MouseButton.LeftButton:
            self.set_from_position(event.position())

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.set_from_position(event.position())
            self.released.emit()

    def set_from_position(self, point):
        x = point.x() - self.width() / 2
        y = self.height() / 2 - point.y()
        if math.hypot(x, y) > 5:
            self.angle = math.degrees(math.atan2(x, y)) % 360
            self.measured_text = "—"
            self.changed.emit(self.angle)
            self.update()


class StationDiagram(QWidget):
    """Simple block diagram of the intended dual-dish QO-100 uplink."""

    BOX_W, BOX_H = 96, 40

    def __init__(self):
        super().__init__()
        self.setFixedSize(600, 420)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(QColor("#f3f8fc"))
        p.setFont(QFont("Segoe UI", 13, QFont.Weight.DemiBold))
        p.drawText(QRectF(0, 0, 600, 28), Qt.AlignmentFlag.AlignLeft, "Example application: dual-dish QO-100 uplink")
        p.setPen(QColor("#a5b9ca"))
        p.setFont(QFont("Segoe UI", 10))
        p.drawText(QRectF(0, 32, 600, 44), Qt.AlignmentFlag.AlignLeft | Qt.TextFlag.TextWordWrap,
                   "The PE44820 shifts the phase of one path so that both signals add in phase at the satellite.")

        top, middle, bottom, control = 130, 225, 320, 395
        line = QPen(QColor("#93a9bc"), 2)
        p.setPen(line)
        branch_x = 232
        p.drawLine(QPointF(108, middle), QPointF(branch_x, middle))
        p.drawLine(QPointF(branch_x, top), QPointF(branch_x, bottom))
        for start, end in (((branch_x, top), (362, top)), ((branch_x, bottom), (252, bottom)),
                           ((348, bottom), (362, bottom)), ((458, top), (482, top)), ((458, bottom), (482, bottom))):
            p.drawLine(QPointF(*start), QPointF(*end))
            self.arrowhead(p, QPointF(*end))
        p.setPen(QPen(QColor("#42d2ce"), 2, Qt.PenStyle.DashLine))
        p.drawLine(QPointF(300, control - self.BOX_H / 2), QPointF(300, bottom + self.BOX_H / 2))
        p.setPen(QColor("#42d2ce"))
        p.setFont(QFont("Segoe UI", 9))
        p.drawText(QRectF(308, 345, 120, 20), Qt.AlignmentFlag.AlignLeft, "phase control")

        for x, y, label in ((60, middle, "PlutoSDR"), (184, middle, "Splitter"), (410, top, "PA 1"),
                            (530, top, "Dish 1"), (410, bottom, "PA 2"), (530, bottom, "Dish 2"),
                            (300, control, "ESP32")):
            self.box(p, x, y, label, "#486276", "#dce6ef")
        self.box(p, 300, bottom, "PE44820", "#42d2ce", "#42d2ce")

    def box(self, p, x, y, label, border, text):
        rect = QRectF(x - self.BOX_W / 2, y - self.BOX_H / 2, self.BOX_W, self.BOX_H)
        p.setPen(QPen(QColor(border), 2))
        p.setBrush(QColor("#182536"))
        p.drawRoundedRect(rect, 6, 6)
        p.setPen(QColor(text))
        p.setFont(QFont("Segoe UI", 10, QFont.Weight.DemiBold))
        p.drawText(rect, Qt.AlignmentFlag.AlignCenter, label)

    @staticmethod
    def arrowhead(p, tip):
        p.save()
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#93a9bc"))
        p.drawPolygon(QPolygonF([tip, QPointF(tip.x() - 9, tip.y() - 5), QPointF(tip.x() - 9, tip.y() + 5)]))
        p.restore()


class ControlMeasurement(QThread):
    result = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, center, span, word):
        super().__init__()
        self.center, self.span, self.word = center, span, word

    def run(self):
        try:
            with serial.Serial(find_device_port("ESP32"), 115200, timeout=3) as device:
                device.reset_input_buffer()
                set_phase(device, 0)
                self.msleep(100)
                baseline = measure_s21(self.center, self.span)[CENTER_INDEX]
                set_phase(device, self.word)
                self.msleep(100)
                measurement = measure_s21(self.center, self.span)[CENTER_INDEX]
            self.result.emit((baseline, measurement))
        except Exception as error:
            self.failed.emit(str(error))


class Window(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PE44820 Characterization")
        self.resize(1440, 920)
        self.setMinimumSize(950, 650)
        self.center = QDoubleSpinBox()
        self.center.setRange(1100, 3000)
        self.center.setDecimals(3)
        self.center.setValue(2406.5)
        self.center.setSuffix(" MHz")
        self.span = QDoubleSpinBox()
        self.span.setRange(0.001, 2999)
        self.span.setDecimals(3)
        self.span.setValue(7)
        self.span.setSuffix(" MHz")
        form = QHBoxLayout()
        form.addWidget(QLabel("Center frequency:"))
        form.addWidget(self.center)
        form.addSpacing(20)
        form.addWidget(QLabel("Span:"))
        form.addWidget(self.span)
        form.addStretch()
        self.sweep_button = QPushButton("Sweep all 256 phase settings")
        self.sweep_button.setObjectName("primaryButton")
        self.sweep_button.clicked.connect(self.start_phase_sweep)
        self.repeat_button = QPushButton("Build model (10 sweeps)")
        self.repeat_button.clicked.connect(self.start_repeatability)
        self.through_button = QPushButton("Set and Save THROUGH ref.")
        self.through_button.clicked.connect(self.start_reference)
        self.status = QLabel("Uncalibrated S21")
        self.data_summary = QLabel()
        self.data_summary.setObjectName("dataSummary")
        self.data_summary.setWordWrap(True)
        self.progress = QProgressBar()
        self.progress.setVisible(False)
        self.cancel_button = QPushButton("Cancel")
        self.cancel_button.setVisible(False)
        self.cancel_button.clicked.connect(self.cancel_measurement)
        self.progress_started = None
        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["Frequency (MHz)", "Gain (dB)", "Phase (°)"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(32)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.gain_plot = pg.PlotWidget(title="Gain at center frequency")
        self.gain_plot.setLabel("left", "Gain", units="dB")
        self.gain_plot.setLabel("bottom", "Nominal phase", units="°")
        self.gain_plot.showGrid(x=True, y=True)
        self.gain_curve = self.gain_plot.plot(pen=pg.mkPen("c", width=2))
        self.phase_plot = pg.PlotWidget(title="Phase relative to word 0")
        self.phase_plot.setLabel("left", "Measured phase", units="°")
        self.phase_plot.setLabel("bottom", "Nominal phase", units="°")
        self.phase_plot.showGrid(x=True, y=True)
        self.phase_curve = self.phase_plot.plot(pen=pg.mkPen("y", width=2))
        self.reference_gain_plot = pg.PlotWidget(title="THROUGH reference gain")
        self.reference_gain_plot.setLabel("left", "Gain", units="dB")
        self.reference_gain_plot.setLabel("bottom", "Frequency", units="MHz")
        self.reference_gain_plot.showGrid(x=True, y=True)
        self.reference_gain_curve = self.reference_gain_plot.plot(pen=pg.mkPen("c", width=2), symbol="o", symbolSize=5)
        self.reference_phase_plot = pg.PlotWidget(title="THROUGH reference phase")
        self.reference_phase_plot.setLabel("left", "Phase", units="°")
        self.reference_phase_plot.setLabel("bottom", "Frequency", units="MHz")
        self.reference_phase_plot.showGrid(x=True, y=True)
        self.reference_phase_curve = self.reference_phase_plot.plot(pen=pg.mkPen("y", width=2), symbol="o", symbolSize=5)
        self.plot_tabs = QTabWidget()
        sweep_plots = QWidget()
        sweep_layout = QVBoxLayout(sweep_plots)
        sweep_info = QLabel(
            "<b>Phase sweep</b><br>"
            "Connect the phase shifter between the NanoVNA ports, using the same RF cables as for the THROUGH reference.<br>"
            "NanoVNA CH0  ──  phase shifter  ──  NanoVNA CH1<br>"
            "The ESP32 changes all 256 settings while the NanoVNA measures gain and phase at the selected center frequency. "
            "The graphs show the signal loss and phase response for each setting.<br>"
            "Gain varies with the phase setting and does not follow a simple straight line. "
            "The Build model step saves measured gain and phase for each setting in a lookup table.<br>"
            "Next: go to the Build model tab."
        )
        sweep_info.setWordWrap(True)
        sweep_info.setStyleSheet("font-size: 16px;")
        sweep_layout.addWidget(sweep_info)
        sweep_layout.addWidget(self.sweep_button, alignment=Qt.AlignmentFlag.AlignLeft)
        sweep_layout.addWidget(self.gain_plot)
        sweep_layout.addWidget(self.phase_plot)
        reference_plots = QWidget()
        reference_layout = QVBoxLayout(reference_plots)
        reference_info = QLabel(
            "<b>THROUGH reference</b><br>"
            "Choose the center frequency and span for your measurements. "
            "The reference records the response of the RF connections without the phase shifter, "
            "so later measurements can be compared with it."
        )
        reference_info.setWordWrap(True)
        reference_info.setStyleSheet("font-size: 16px;")
        reference_layout.addWidget(reference_info)
        reference_layout.addLayout(form)
        frequency_note = QLabel("PE44820 nominal band: 1700–2200 MHz; extended narrowband operation: 1100–3000 MHz. The entire sweep must remain within the extended range.")
        frequency_note.setWordWrap(True)
        reference_layout.addWidget(frequency_note)
        reference_setup = QLabel(
            "Connect the NanoVNA ports together using the RF cables and adapter you will use for the measurement. "
            "Remove the phase shifter for this step.<br>"
            "NanoVNA CH0  ──  RF cables / adapter  ──  NanoVNA CH1<br>"
            "Then measure and save the reference."
        )
        reference_setup.setWordWrap(True)
        reference_setup.setStyleSheet("font-size: 16px;")
        reference_layout.addWidget(reference_setup)
        reference_layout.addWidget(self.through_button, alignment=Qt.AlignmentFlag.AlignLeft)
        next_step = QLabel("After the reference is saved, move to the next tab: Phase sweep.")
        next_step.setWordWrap(True)
        next_step.setStyleSheet("font-size: 16px;")
        reference_layout.addWidget(next_step)
        reference_layout.addWidget(self.reference_gain_plot)
        reference_layout.addWidget(self.reference_phase_plot)
        self.plot_tabs.addTab(reference_plots, "THROUGH reference")
        self.plot_tabs.addTab(sweep_plots, "Phase sweep")
        self.reference_tab = reference_plots
        self.sweep_tab = sweep_plots
        self.repeat_plot = pg.PlotWidget(title="Gain repeatability — 10 sweeps")
        self.repeat_plot.setLabel("left", "Gain", units="dB")
        self.repeat_plot.setLabel("bottom", "Nominal phase", units="°")
        self.repeat_plot.showGrid(x=True, y=True)
        self.repeat_curves = [self.repeat_plot.plot(pen=pg.mkPen(pg.intColor(i, hues=10), width=2)) for i in range(10)]
        self.repeat_phase_plot = pg.PlotWidget(title="Phase repeatability relative to word 0 — 10 sweeps")
        self.repeat_phase_plot.setLabel("left", "Relative phase", units="°")
        self.repeat_phase_plot.setLabel("bottom", "Nominal phase", units="°")
        self.repeat_phase_plot.showGrid(x=True, y=True)
        self.repeat_phase_curves = [self.repeat_phase_plot.plot(pen=pg.mkPen(pg.intColor(i, hues=10), width=2)) for i in range(10)]
        repeat_plots = QWidget()
        self.repeat_tab = repeat_plots
        repeat_layout = QVBoxLayout(repeat_plots)
        model_info = QLabel("<b>Build model</b><br>Run ten sweeps to average the measurements and fit the phase equation y = ax + b. The repeated sweeps also show how consistent the measurements are.<br>After the model is saved, go to the Test phase settings tab.")
        model_info.setWordWrap(True)
        model_info.setStyleSheet("font-size: 16px;")
        repeat_layout.addWidget(model_info)
        repeat_layout.addWidget(self.repeat_button, alignment=Qt.AlignmentFlag.AlignLeft)
        repeat_layout.addWidget(self.repeat_plot)
        repeat_layout.addWidget(self.repeat_phase_plot)
        self.plot_tabs.addTab(repeat_plots, "Build model")
        self.selector = PhaseSelector()
        self.selector.changed.connect(self.update_phase_selection)
        self.selector.released.connect(self.start_control_measurement)
        self.selector.changed.connect(self.sync_angle_box)
        self.angle_box = QSpinBox()
        self.angle_box.setRange(0, 359)
        self.angle_box.setWrapping(True)
        self.angle_box.setSuffix("°")
        self.angle_box.valueChanged.connect(self.set_angle_from_box)
        self.measure_button = QPushButton("Measure")
        self.measure_button.setObjectName("primaryButton")
        self.measure_button.clicked.connect(self.start_control_measurement)
        self.selected_phase_label = QLabel("Requested phase   0°")
        self.selected_phase_label.setObjectName("controlValue")
        self.word_label = QLabel("Control word: —")
        self.word_label.setObjectName("controlDetail")
        self.measured_phase_label = QLabel("Measured phase: —")
        self.measured_phase_label.setObjectName("controlValue")
        self.control_result = QLabel("Lookup insertion loss   —\nMeasured insertion loss   —")
        self.control_result.setObjectName("controlValue")
        control_tab = QWidget()
        control_layout = QHBoxLayout(control_tab)
        control_layout.addWidget(self.selector, 3)
        control_info = QVBoxLayout()
        control_info.setSpacing(12)
        control_info.addStretch()
        control_heading = QLabel("TEST PHASE SETTINGS")
        control_heading.setObjectName("sectionLabel")
        control_info.addWidget(control_heading)
        control_hint = QLabel("Drag the marker and release to measure, or type an angle and press Measure")
        control_hint.setObjectName("controlDetail")
        control_info.addWidget(control_hint)
        angle_row = QHBoxLayout()
        angle_row.addWidget(QLabel("Requested angle:"))
        angle_row.addWidget(self.angle_box)
        angle_row.addWidget(self.measure_button)
        angle_row.addStretch()
        control_info.addLayout(angle_row)
        model_explanation = QLabel("The fitted equation selects the control word closest to your requested phase. The saved lookup table supplies the expected insertion loss; the NanoVNA measures the actual result.\n\n"
                                   f"Model: {CALIBRATION_FILE.name}\nLookup table: {SWEEP_FILE.name}\nFolder: {APP_DIR}")
        model_explanation.setWordWrap(True)
        model_explanation.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        model_explanation.setStyleSheet("font-size: 16px;")
        control_info.addWidget(model_explanation)
        self.model_label = QLabel("Phase model: —")
        self.model_label.setWordWrap(True)
        self.model_label.setStyleSheet("font-size: 16px;")
        control_info.addWidget(self.model_label)
        control_info.addSpacing(12)
        phase_values = QVBoxLayout()
        phase_values.setSpacing(0)
        phase_values.addWidget(self.selected_phase_label)
        phase_values.addWidget(self.measured_phase_label)
        control_info.addLayout(phase_values)
        control_info.addWidget(self.word_label)
        control_info.addSpacing(18)
        control_info.addWidget(self.control_result)
        self.wave_plot = pg.PlotWidget(title="Ideal combination · equal amplitudes")
        self.wave_plot.setBackground("#101a27")
        self.wave_plot.setLabel("left", "Relative amplitude")
        self.wave_plot.setLabel("bottom", "Cycle", units="°")
        self.wave_plot.showGrid(x=True, y=True, alpha=0.2)
        self.wave_plot.setMouseEnabled(x=False, y=False)
        self.wave_plot.setMenuEnabled(False)
        self.wave_plot.getPlotItem().getAxis("bottom").enableAutoSIPrefix(False)
        self.wave_plot.getPlotItem().getAxis("left").enableAutoSIPrefix(False)
        self.wave_plot.setYRange(-2.2, 2.2, padding=0)
        self.wave_reference = self.wave_plot.plot(pen=pg.mkPen("#7799be", width=2))
        self.wave_shifted = self.wave_plot.plot(pen=pg.mkPen("#40d3cb", width=2))
        self.wave_sum = self.wave_plot.plot(pen=pg.mkPen("#f1c76b", width=3))
        control_info.addSpacing(12)
        legend = QLabel('<span style="color:#7799be">━━</span> 0° reference &nbsp;&nbsp; '
                        '<span style="color:#40d3cb">━━</span> Shifted &nbsp;&nbsp; '
                        '<span style="color:#f1c76b">━━</span> Sum')
        legend.setObjectName("controlDetail")
        control_info.addWidget(legend)
        wave_explanation = QLabel("How two equal signals add at the requested phase difference: "
                                  "0° doubles the amplitude (full reinforcement), 180° cancels completely.")
        wave_explanation.setObjectName("controlDetail")
        wave_explanation.setWordWrap(True)
        control_info.addWidget(wave_explanation)
        control_info.addWidget(self.wave_plot, 1)
        control_layout.addLayout(control_info, 2)
        self.plot_tabs.addTab(control_tab, "Test phase settings")
        introduction = QWidget()
        intro_layout = QVBoxLayout(introduction)
        intro_layout.setContentsMargins(32, 30, 32, 30)
        intro_layout.setSpacing(20)
        intro = QLabel(
            "<h2>What does this app do?</h2>"
            "<p>This app measures how your PE44820 phase shifter behaves at a frequency you choose.</p>"
            "<p>It uses the NanoVNA to measure phase and gain while the ESP32 changes the phase shifter’s settings.</p>"
            "<p>The measurements show how much each setting changes the phase and how much signal is lost "
            "through the phase shifter.</p>"
            "<p>From repeated measurements, the app builds a model of the phase response as a fitted equation, "
            "<b>y = ax + b</b>. It also saves a lookup table of measured phase and gain for the settings.</p>"
            "<p><b>Why do this?</b> The model and measurements can help us later control the phase shifter "
            "remotely, choosing a setting that produces the phase shift we want.</p>"
            "<p><b>What you need:</b> a NanoVNA V2, an ESP32 connected to the phase shifter, "
            "and the appropriate RF cables.</p>"
            "<p><b>Check the connections:</b> Connect the NanoVNA and ESP32 to the computer.</p>"
            "<p>At the top right, both device names should appear in green and say ‘detected’ before you measure.</p>"
            "<p>Red means the app cannot uniquely identify that device; check its USB connection.</p>"
            "<p>Detection confirms a USB port was found, but does not verify the RF wiring or communication.</p>"
            "<p><b>Next:</b> Move to the THROUGH reference tab.</p>"
        )
        intro.setWordWrap(True)
        intro.setTextFormat(Qt.TextFormat.RichText)
        intro.setStyleSheet("font-size: 20px;")
        intro_layout.addWidget(intro)
        intro_layout.addStretch()
        intro_scroll = QScrollArea()
        intro_scroll.setWidgetResizable(True)
        intro_scroll.setWidget(introduction)
        self.plot_tabs.insertTab(0, intro_scroll, "Start here")
        module_intro = QWidget()
        module_layout = QVBoxLayout(module_intro)
        module_layout.setContentsMargins(32, 24, 32, 24)
        module_text = QLabel(
            "<h2>About the phase shifter</h2>"
            "<p>The WYDZ-PE44820 is a module that changes the phase of an RF signal passing between its two SMA connectors.</p>"
            "<p>Different control settings produce different phase shifts. The module also reduces the signal level; this is called insertion loss.</p>"
            "<p>In this setup, an ESP32 controls the module and the NanoVNA measures how it responds. "
            "The app uses those measurements to build a model for this particular module and frequency.</p>"
            "<p><b>Next:</b> Open the Start here tab.</p>"
        )
        module_text.setWordWrap(True)
        module_text.setStyleSheet("font-size: 20px;")
        module_layout.addWidget(module_text)
        module_picture = QLabel()
        module_picture.setPixmap(QPixmap(str(ASSET_DIR / "doc" / "PhaseShifter" / "phase-shifter.jpg")).scaled(650, 420, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))
        pictures = QHBoxLayout()
        pictures.setSpacing(40)
        pictures.addWidget(module_picture, alignment=Qt.AlignmentFlag.AlignTop)
        pictures.addWidget(StationDiagram(), alignment=Qt.AlignmentFlag.AlignTop)
        pictures.addStretch()
        module_layout.addLayout(pictures)
        module_layout.addStretch()
        module_scroll = QScrollArea()
        module_scroll.setWidgetResizable(True)
        module_scroll.setWidget(module_intro)
        self.plot_tabs.insertTab(0, module_scroll, "Intro")
        self.plot_tabs.setCurrentWidget(module_scroll)
        self.plot_tabs.currentChanged.connect(lambda _: self.update_phase_selection(self.selector.angle))
        for plot in (self.gain_plot, self.phase_plot, self.reference_gain_plot,
                     self.reference_phase_plot, self.repeat_plot, self.repeat_phase_plot):
            plot.setBackground("#101a27")
            plot.setMouseEnabled(x=False, y=False)
            plot.setMenuEnabled(False)
            plot.getPlotItem().getAxis("bottom").enableAutoSIPrefix(False)
            plot.getPlotItem().getAxis("left").enableAutoSIPrefix(False)
            for axis in ("bottom", "left"):
                plot.getPlotItem().getAxis(axis).setPen(pg.mkPen("#60768c"))
                plot.getPlotItem().getAxis(axis).setTextPen(pg.mkPen("#aebfd0"))

        title = QLabel("PE44820 Characterization")
        title.setObjectName("title")
        byline = QLabel("By HB9IIU")
        byline.setObjectName("byline")
        header_text = QVBoxLayout()
        header_text.setSpacing(0)
        header_text.addWidget(title)
        header_text.addWidget(byline)
        self.vna_indicator = QLabel()
        self.vna_indicator.setObjectName("deviceIndicator")
        header = QHBoxLayout()
        header.addLayout(header_text)
        header.addStretch()
        header.addWidget(self.vna_indicator, alignment=Qt.AlignmentFlag.AlignVCenter)

        results = QFrame()
        results.setObjectName("card")
        results_layout = QVBoxLayout(results)
        results_layout.setContentsMargins(14, 14, 14, 14)
        results_title = QLabel("MEASUREMENTS")
        results_title.setObjectName("sectionLabel")
        results_layout.addWidget(results_title)
        results_layout.addWidget(self.table)
        self.results_panel = results
        self.plot_tabs.currentChanged.connect(
            lambda _: self.results_panel.setVisible(self.plot_tabs.currentWidget() not in (module_scroll, intro_scroll, control_tab))
        )
        self.results_panel.setVisible(False)
        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.addWidget(self.plot_tabs)
        splitter.addWidget(results)
        splitter.setStretchFactor(0, 4)
        splitter.setStretchFactor(1, 2)
        splitter.setSizes([950, 400])

        layout = QVBoxLayout()
        layout.setContentsMargins(22, 18, 22, 18)
        layout.setSpacing(14)
        layout.addLayout(header)
        layout.addWidget(self.data_summary)
        layout.addWidget(self.status)
        progress_row = QHBoxLayout()
        progress_row.addWidget(self.progress, 1)
        progress_row.addWidget(self.cancel_button)
        layout.addLayout(progress_row)
        layout.addWidget(splitter, 1)
        widget = QWidget()
        widget.setLayout(layout)
        self.setCentralWidget(widget)
        self.setStyleSheet("""
            QMainWindow, QWidget { background: #0c1420; color: #dce6ef; font-family: 'Segoe UI'; font-size: 10pt; }
            QFrame#card { background: #182536; border: 1px solid #304258; border-radius: 8px; }
            QFrame#card QLabel { background: transparent; }
            QLabel#title { font-size: 21pt; font-weight: 600; color: #f3f8fc; }
            QLabel#byline { color: #55c6c9; font-size: 10pt; padding-left: 4px; }
            QLabel#sectionLabel { color: #93a9bc; font-size: 9pt; font-weight: 600; }
            QLabel#controlValue { color: #f3f8fc; font-size: 14pt; font-weight: 600; }
            QLabel#controlDetail { color: #a5b9ca; font-size: 10pt; }
            QLabel#dataSummary { color: #b9cddd; font-size: 10pt; }
            QLabel#deviceIndicator { color: #b4d9d7; background: #1a3540; border: 1px solid #315d63; border-radius: 6px; padding: 9px 14px; font-weight: 600; }
            QDoubleSpinBox { background: #0e1927; border: 1px solid #43566c; border-radius: 5px; padding: 7px 10px; min-width: 145px; }
            QPushButton { background: #293c50; border: 1px solid #496075; border-radius: 5px; padding: 10px 14px; font-weight: 600; }
            QPushButton:hover { background: #354f65; }
            QPushButton:disabled { color: #71808d; background: #1b2835; border-color: #2d3c49; }
            QPushButton#primaryButton { background: #147f85; border-color: #36a9ac; color: white; }
            QPushButton#primaryButton:hover { background: #1d969b; }
            QPushButton#primaryButton:disabled { background: #24454a; color: #779296; border-color: #31565a; }
            QTabWidget::pane { border: 1px solid #304258; background: #101a27; border-radius: 6px; }
            QTabBar::tab { background: #182536; color: #9eb1c2; padding: 10px 18px; margin-right: 4px; border-top-left-radius: 5px; border-top-right-radius: 5px; }
            QTabBar::tab:selected { background: #243b4e; color: #ffffff; }
            QTableWidget { background: #101a27; alternate-background-color: #142131; border: 0; color: #e1eaf2; selection-background-color: #285267; }
            QHeaderView::section { background: #203347; color: #aec1d2; border: 0; padding: 8px 4px; font-weight: 600; }
            QProgressBar { background: #1c2d3e; border: 0; border-radius: 4px; text-align: center; min-height: 18px; }
            QProgressBar::chunk { background: #24a7a8; border-radius: 4px; }
            QSplitter::handle { background: #0c1420; width: 10px; }
        """)
        self.worker = None
        self.cancel_requested = False
        self.reference = None
        self.reference_settings = None
        self.sweep_first_phase = None
        self.sweep_rows = []
        self.sweep_frequency_hz = None
        self.sweep_normalized = False
        self.repeat_rows = [[] for _ in range(10)]
        self.port_timer = QTimer(self)
        self.port_timer.timeout.connect(self.update_vna_indicator)
        self.port_timer.start(3000)
        self.update_vna_indicator()
        if REFERENCE_FILE.exists():
            self.load_reference_file()
        if SWEEP_FILE.exists():
            self.load_sweep_csv()
        if REPEATABILITY_FILE.exists():
            self.load_repeatability_csv()
        self.update_phase_selection(0)
        self.center.valueChanged.connect(self.update_data_summary)
        self.span.valueChanged.connect(self.update_data_summary)
        self.update_data_summary()

    def update_data_summary(self):
        center = round(self.center.value() * 1e6)
        span = round(self.span.value() * 1e6)
        ok, other, missing = "#74e3a2", "#ffc86b", "#ff8c8c"

        def item(name, color, detail=""):
            return f'<span style="color:{color}">{name} {"✓" if color == ok else "✗"}{detail}</span>'

        if self.reference_settings is None:
            through = item("THROUGH reference", missing, " none saved")
        elif self.reference_settings != (center, span):
            saved_center, saved_span = self.reference_settings
            through = item("THROUGH reference", other, f" saved for {saved_center / 1e6:.3f} MHz · span {saved_span / 1e6:.3f} MHz")
        else:
            through = item("THROUGH reference", ok)

        try:
            with SWEEP_FILE.open(encoding="utf-8-sig", newline="") as file:
                first = next(csv.DictReader(file))
            lookup_hz = int(first["frequency_hz"])
            lookup_through = first["gain_reference"] == "through"
        except (OSError, StopIteration, KeyError, ValueError):
            lookup_hz = None
        try:
            with CALIBRATION_FILE.open(encoding="utf-8") as file:
                model_hz = int(json.load(file)["frequency_hz"])
        except (OSError, KeyError, TypeError, ValueError):
            model_hz = None

        if lookup_hz is None:
            lookup = item("Lookup table", missing, " none saved")
        elif lookup_hz != center:
            lookup = item("Lookup table", other, f" saved for {lookup_hz / 1e6:.3f} MHz")
        elif not lookup_through:
            lookup = item("Lookup table", other, " not THROUGH-normalized")
        else:
            lookup = item("Lookup table", ok)
        if model_hz is None:
            model = item("Model", missing, " none saved")
        elif model_hz != center:
            model = item("Model", other, f" saved for {model_hz / 1e6:.3f} MHz")
        else:
            model = item("Model", ok)
        if lookup_hz == center and model_hz == center and lookup_through:
            try:
                self.model_selection(0)
            except ValueError:
                lookup = item("Lookup table", missing, " invalid")
                model = item("Model", missing, " invalid")

        separator = '<span style="color:#486276">   |   </span>'
        self.data_summary.setText(separator.join((
            f"Selected: {center / 1e6:.3f} MHz · span {span / 1e6:.3f} MHz", through, lookup, model)))

    def update_vna_indicator(self):
        if self.worker is not None and self.worker.isRunning():
            return  # never touch serial ports while a measurement is using them
        descriptions = []
        for name in ("NanoVNA", "ESP32"):
            try:
                descriptions.append(f'<span style="color:#74e3a2">{name}  ·  {find_device_port(name)} detected</span>')
            except RuntimeError as error:
                descriptions.append(f'<span style="color:#ff8c8c">{error}</span>')
        self.vna_indicator.setText("     |     ".join(descriptions))

    def model_selection(self, angle):
        try:
            with CALIBRATION_FILE.open(encoding="utf-8") as file:
                model = json.load(file)
            equation = model["phase_equation"]
            slope = float(equation["slope"])
            intercept = float(equation["intercept_degrees"])
            frequency = round(self.center.value() * 1e6)
            if model["frequency_hz"] != frequency or not math.isfinite(slope) or not math.isfinite(intercept) or abs(slope) < 1e-9:
                raise ValueError("Model is invalid or for a different frequency.")
            with SWEEP_FILE.open(encoding="utf-8", newline="") as file:
                rows = list(csv.DictReader(file))
            if len(rows) != 256 or any(int(row["control_word"]) != i or int(row["frequency_hz"]) != frequency or row["gain_reference"] != "through" or not math.isfinite(float(row["gain_db"])) for i, row in enumerate(rows)):
                raise ValueError("Lookup table is invalid or for a different frequency.")
            rms = float(equation.get("rms_fit_error_degrees", "nan"))
            word = min(range(256), key=lambda n: abs((slope * (n * 360 / 256) + intercept - angle + 180) % 360 - 180))
            return word, slope, intercept, float(rows[word]["gain_db"]), rms
        except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
            raise ValueError("Build a model at the selected frequency to create a valid equation and lookup table.") from error

    def update_phase_selection(self, angle):
        self.selected_phase_label.setText(f"Requested phase   {round(angle) % 360}°")
        self.measured_phase_label.setText("Measured phase: —")
        self.update_wave_plot(angle)
        try:
            word, slope, intercept, gain, rms = self.model_selection(angle)
        except ValueError:
            self.model_label.setText("Phase model: — (build a model at this frequency)")
            self.word_label.setText("Control word: —")
            self.control_result.setText("Lookup insertion loss   —\nMeasured insertion loss   —")
            return
        predicted = (slope * word * 360 / 256 + intercept) % 360
        self.model_label.setText(f"Phase model: slope {slope:.4f} · offset {intercept:+.2f}° · RMS fit error {rms:.2f}°")
        self.word_label.setText(f"Control word: {word}  |  model: {predicted:.1f}°")
        self.control_result.setText(f"Lookup insertion loss   {-gain:.2f} dB\nMeasured insertion loss   —")

    def update_wave_plot(self, angle):
        x = np.linspace(0, 360, 361)
        reference = np.sin(np.radians(x))
        shifted = np.sin(np.radians(x + angle))
        self.wave_reference.setData(x, reference)
        self.wave_shifted.setData(x, shifted)
        self.wave_sum.setData(x, reference + shifted)

    def start_control_measurement(self):
        settings = (round(self.center.value() * 1e6), round(self.span.value() * 1e6))
        if not self.check_frequency_settings(settings):
            return
        if self.reference is None or settings != self.reference_settings:
            QMessageBox.warning(self, "THROUGH reference required", "Set a THROUGH reference for these frequency settings.")
            return
        angle = self.selector.angle
        try:
            word, _, _, self.control_lookup_gain, _ = self.model_selection(angle)
        except ValueError as error:
            QMessageBox.warning(self, "Model required", str(error))
            return
        self.control_requested_angle = angle
        self.set_controls_enabled(False)
        self.selector.measured_text = "Measuring…"
        self.selector.update()
        self.status.setText(f"Setting word {word} and measuring…")
        self.worker = ControlMeasurement(*settings, word)
        self.worker.result.connect(self.show_control_measurement)
        self.worker.failed.connect(self.show_error)
        self.worker.finished.connect(self.enable_controls)
        self.worker.start()

    def show_control_measurement(self, result):
        baseline, measurement = result
        phase = (measurement[2] - baseline[2]) % 360
        gain = measurement[1] - self.reference[CENTER_INDEX][1]
        self.selector.measured_text = f"{phase:.1f}°"
        self.selector.update()
        phase_error = (phase - self.control_requested_angle + 180) % 360 - 180
        self.measured_phase_label.setText(f"Measured phase: {phase:.1f}°  (error {phase_error:+.1f}°)")
        self.control_result.setText(f"Lookup insertion loss   {-self.control_lookup_gain:.2f} dB\n"
                                    f"Measured insertion loss   {-gain:.2f} dB\n"
                                    f"Difference   {self.control_lookup_gain - gain:+.2f} dB")
        self.status.setText("Phase control measurement complete")

    def load_repeatability_csv(self):
        try:
            with open(REPEATABILITY_FILE, newline="", encoding="utf-8-sig") as file:
                raw = list(csv.DictReader(file))
            if len(raw) != 2560:
                raise ValueError("Expected 10 complete sweeps")
            runs = [[] for _ in range(10)]
            frequency = None
            reference = None
            for index, row in enumerate(raw):
                run = int(row["run"]) - 1
                word = int(row["control_word"])
                f = int(row["frequency_hz"])
                gain = float(row["gain_db"])
                phase = float(row["raw_phase_deg"])
                ref = row["gain_reference"]
                if (run != index // 256 or word != index % 256 or
                        not math.isfinite(gain) or not math.isfinite(phase) or
                        ref not in ("through", "uncalibrated")):
                    raise ValueError("Invalid repeatability data")
                if frequency is None:
                    frequency, reference = f, ref
                if f != frequency or ref != reference:
                    raise ValueError("Inconsistent repeatability data")
                runs[run].append((word, gain, phase))
        except (OSError, ValueError, TypeError, KeyError) as error:
            self.status.setText(f"Could not load repeatability data: {error}")
            return
        self.repeat_rows = runs
        for run in range(10):
            self.update_repeat_curves(run)
        self.repeat_plot.enableAutoRange()
        self.repeat_phase_plot.enableAutoRange()
        self.repeat_plot.setTitle(f"Gain repeatability — 10 sweeps at {frequency / 1e6:.3f} MHz")
        self.repeat_phase_plot.setTitle(f"Phase repeatability relative to word 0 — 10 sweeps at {frequency / 1e6:.3f} MHz")

    def update_repeat_curves(self, run):
        rows = self.repeat_rows[run]
        if not rows:
            return
        x = [row[0] * 360 / 256 for row in rows]
        phases = np.degrees(np.unwrap(np.radians([row[2] for row in rows])))
        phases -= phases[0]
        self.repeat_curves[run].setData(x, [row[1] for row in rows])
        self.repeat_phase_curves[run].setData(x, phases)

    def save_reference_file(self):
        try:
            with open(REFERENCE_FILE, "w", encoding="utf-8") as file:
                json.dump({"version": 1, "center_hz": self.reference_settings[0],
                           "span_hz": self.reference_settings[1], "measurements": self.reference}, file, indent=2, allow_nan=False)
            self.status.setText("THROUGH reference saved")
        except (OSError, ValueError) as error:
            QMessageBox.warning(self, "Save failed", str(error))

    def load_reference_file(self):
        try:
            with open(REFERENCE_FILE, encoding="utf-8") as file:
                data = json.load(file)
            center = data["center_hz"]
            span = data["span_hz"]
            rows = data["measurements"]
            if isinstance(rows, list) and len(rows) == 11:
                self.status.setText("Previous 11-point reference: set a new 71-point THROUGH reference")
                return
            if data["version"] != 1 or type(center) is not int or type(span) is not int or span <= 0 or len(rows) != SWEEP_POINTS:
                raise ValueError("Invalid reference format")
            step = round(span / (SWEEP_POINTS - 1))
            if step <= 0 or not 50_000 <= center - CENTER_INDEX * step or center + CENTER_INDEX * step > 3_000_000_000:
                raise ValueError("Invalid reference frequency range")
            for index, row in enumerate(rows):
                if (len(row) != 3 or row[0] != center + (index - CENTER_INDEX) * step or
                        any(not isinstance(value, (int, float)) or not math.isfinite(value) for value in row)):
                    raise ValueError("Invalid reference measurement")
            if center % 1000 or span % 1000 or span < 1000 or span > 2_999_000_000:
                raise ValueError("Reference settings cannot be represented by the interface")
        except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError) as error:
            QMessageBox.warning(self, "Load failed", str(error))
            return
        self.center.setValue(center / 1e6)
        self.span.setValue(span / 1e6)
        self.reference = rows
        self.reference_settings = (center, span)
        self.update_reference_plots()
        self.table.setRowCount(0)
        self.status.setText("THROUGH reference loaded")

    def save_sweep_csv(self):
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", newline="", encoding="utf-8", dir=SWEEP_FILE.parent, delete=False) as file:
                temporary = Path(file.name)
                writer = csv.writer(file)
                writer.writerow(["frequency_hz", "control_word", "nominal_phase_deg", "gain_db", "phase_relative_to_word_0_deg", "gain_reference"])
                for word, gain, relative in self.sweep_rows:
                    writer.writerow([self.sweep_frequency_hz, word, word * 360 / 256, gain, relative,
                                     "through" if self.sweep_normalized else "uncalibrated"])
            os.replace(temporary, SWEEP_FILE)
        except OSError as error:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
            QMessageBox.warning(self, "Save failed", str(error))
            return False
        self.status.setText(f"Sweep complete — saved {SWEEP_FILE.name}")
        return True

    def load_sweep_csv(self):
        try:
            with open(SWEEP_FILE, newline="", encoding="utf-8-sig") as file:
                raw = list(csv.DictReader(file))
            if len(raw) != 256:
                raise ValueError("Expected 256 sweep points")
            rows = []
            for index, row in enumerate(raw):
                word = int(row["control_word"])
                frequency = int(row["frequency_hz"])
                gain = float(row["gain_db"])
                relative = float(row["phase_relative_to_word_0_deg"])
                reference = row["gain_reference"]
                if (word != index or not math.isfinite(gain) or not math.isfinite(relative)
                        or reference not in ("through", "uncalibrated")):
                    raise ValueError("Invalid sweep data")
                if rows and (frequency != rows[0][1] or reference != rows[0][4]):
                    raise ValueError("Inconsistent sweep data")
                rows.append((word, frequency, gain, relative, reference))
        except (OSError, ValueError, TypeError, KeyError) as error:
            self.status.setText(f"Could not load sweep: {error}")
            return
        self.sweep_frequency_hz = rows[0][1]
        self.sweep_normalized = rows[0][4] == "through"
        self.sweep_rows = [(word, gain, relative) for word, _, gain, relative, _ in rows]
        self.table.setRowCount(0)
        self.table.setColumnCount(4)
        self.table.setHorizontalHeaderLabels(["Control word", "Nominal (°)", "Gain (dB)", "Relative phase (°)"])
        for word, gain, relative in self.sweep_rows:
            self.table.insertRow(word)
            for column, value in enumerate((str(word), f"{word * 360 / 256:.2f}", f"{gain:.2f}", f"{relative:.2f}")):
                self.table.setItem(word, column, QTableWidgetItem(value))
        x = [word * 360 / 256 for word, _, _ in self.sweep_rows]
        self.gain_curve.setData(x, [gain for _, gain, _ in self.sweep_rows])
        self.phase_curve.setData(x, np.degrees(np.unwrap(np.radians([phase for _, _, phase in self.sweep_rows]))))
        self.gain_plot.enableAutoRange()
        self.phase_plot.enableAutoRange()
        self.status.setText(f"Loaded {SWEEP_FILE.name} — {self.sweep_frequency_hz / 1e6:.3f} MHz")

    def start_phase_sweep(self):
        settings = (round(self.center.value() * 1e6), round(self.span.value() * 1e6))
        if not self.check_frequency_settings(settings):
            return
        if self.reference is None:
            QMessageBox.warning(self, "THROUGH reference required", "Set and save a THROUGH reference before starting the sweep.")
            return
        if self.reference is not None and settings != self.reference_settings:
            QMessageBox.warning(self, "Reference mismatch", "Set a new THROUGH reference for these frequency settings.")
            return
        self.set_controls_enabled(False)
        self.table.clearContents()
        self.plot_tabs.setCurrentWidget(self.sweep_tab)
        self.table.setRowCount(0)
        self.table.setColumnCount(4)
        self.table.setHorizontalHeaderLabels(["Control word", "Nominal (°)", "Gain (dB)", "Relative phase (°)"])
        self.sweep_first_phase = None
        self.sweep_rows = []
        self.sweep_frequency_hz = settings[0]
        self.sweep_normalized = self.reference is not None
        self.start_progress(256)
        self.gain_curve.clear()
        self.phase_curve.clear()
        self.gain_plot.enableAutoRange()
        self.phase_plot.enableAutoRange()
        self.worker = PhaseSweep(*settings)
        self.worker.point.connect(self.show_sweep_point)
        self.worker.failed.connect(self.show_error)
        self.worker.complete.connect(lambda: self.status.setText("Single sweep complete"))
        self.worker.finished.connect(self.enable_controls)
        self.worker.start()

    def start_repeatability(self):
        settings = (round(self.center.value() * 1e6), round(self.span.value() * 1e6))
        if not self.check_frequency_settings(settings):
            return
        if self.reference is None:
            QMessageBox.warning(self, "THROUGH reference required", "Set and save a THROUGH reference before starting the repeatability test.")
            return
        if self.reference is not None and settings != self.reference_settings:
            QMessageBox.warning(self, "Reference mismatch", "Set a new THROUGH reference for these frequency settings.")
            return
        if not self.confirm_measurement(
                "Build model",
                "Connect the phase shifter between NanoVNA CH0 and CH1, using the same RF cables as for the THROUGH reference.\n\n"
                "This runs 10 sweeps of all 256 settings and replaces the saved lookup table and model.",
                (SWEEP_FILE, CALIBRATION_FILE)):
            return
        self.set_controls_enabled(False)
        self.repeat_rows = [[] for _ in range(10)]
        self.sweep_frequency_hz = settings[0]
        self.sweep_normalized = self.reference is not None
        self.start_progress(2560)
        for curve in self.repeat_curves:
            curve.clear()
        for curve in self.repeat_phase_curves:
            curve.clear()
        self.repeat_plot.enableAutoRange()
        self.repeat_phase_plot.enableAutoRange()
        self.repeat_plot.setTitle(f"Gain repeatability — 10 sweeps at {settings[0] / 1e6:.3f} MHz")
        self.repeat_phase_plot.setTitle(f"Phase repeatability relative to word 0 — 10 sweeps at {settings[0] / 1e6:.3f} MHz")
        self.plot_tabs.setCurrentWidget(self.repeat_tab)
        self.status.setText("Starting repeatability test…")
        self.worker = RepeatabilitySweep(*settings)
        self.worker.point.connect(self.show_repeat_point)
        self.worker.failed.connect(self.show_error)
        self.worker.complete.connect(self.finish_repeatability)
        self.worker.finished.connect(self.enable_controls)
        self.worker.start()

    def show_repeat_point(self, run, word, measurement):
        _, gain, phase = measurement
        if self.reference is not None:
            gain -= self.reference[CENTER_INDEX][1]
        self.repeat_rows[run].append((word, gain, phase))
        self.update_repeat_curves(run)
        self.status.setText(f"Repeatability: sweep {run + 1}/10, setting {word + 1}/256")
        self.update_progress(run * 256 + word + 1)

    def finish_repeatability(self):
        if any(len(rows) != 256 for rows in self.repeat_rows):
            self.show_error("Incomplete repeatability data")
            return
        try:
            with tempfile.NamedTemporaryFile(mode="w", newline="", encoding="utf-8", dir=REPEATABILITY_FILE.parent, delete=False) as file:
                temp = Path(file.name)
                writer = csv.writer(file)
                writer.writerow(["frequency_hz", "run", "control_word", "gain_db", "raw_phase_deg", "gain_reference"])
                for run, rows in enumerate(self.repeat_rows, 1):
                    for word, gain, phase in rows:
                        writer.writerow([self.sweep_frequency_hz, run, word, gain, phase,
                                         "through" if self.sweep_normalized else "uncalibrated"])
            os.replace(temp, REPEATABILITY_FILE)
        except OSError as error:
            self.show_error(f"Could not save repeatability data: {error}")
            return
        values = np.array([[10 ** (gain / 20) * np.exp(1j * np.radians(phase))
                            for _, gain, phase in rows] for rows in self.repeat_rows])
        average = np.mean(values, axis=0)
        gain = 20 * np.log10(np.abs(average))
        phase = np.degrees(np.unwrap(np.angle(average)))
        phase -= phase[0]
        self.sweep_rows = [(word, float(gain[word]), float((phase[word] + 180) % 360 - 180)) for word in range(256)]
        if not self.save_sweep_csv():
            return
        x = np.arange(256) * 360 / 256
        slope, intercept = np.polyfit(x, phase, 1)
        rms = np.sqrt(np.mean((phase - (slope * x + intercept)) ** 2))
        calibration = {
            "frequency_hz": self.sweep_frequency_hz,
            "measurement_runs": 10,
            "lookup_table": SWEEP_FILE.name,
            "phase_equation": {
                "input": "nominal phase in degrees",
                "output": "unwrapped phase relative to control word 0 in degrees",
                "slope": float(slope),
                "intercept_degrees": float(intercept),
                "rms_fit_error_degrees": float(rms),
            },
        }
        temp = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=CALIBRATION_FILE.parent, delete=False) as file:
                temp = Path(file.name)
                json.dump(calibration, file, indent=2, allow_nan=False)
                file.write("\n")
            os.replace(temp, CALIBRATION_FILE)
        except (OSError, ValueError) as error:
            if temp is not None:
                temp.unlink(missing_ok=True)
            self.show_error(f"Could not save phase equation: {error}")
            return
        self.load_sweep_csv()
        self.plot_tabs.setCurrentWidget(self.repeat_tab)
        self.status.setText(f"10 sweeps saved — phase fit: y = {slope:.4f}x {intercept:+.2f}°; RMS {rms:.2f}°")

    def show_sweep_point(self, word, measurement):
        _, gain, phase = measurement
        if self.sweep_first_phase is None:
            self.sweep_first_phase = phase
        relative = (phase - self.sweep_first_phase + 180) % 360 - 180
        if self.reference is not None:
            gain -= self.reference[CENTER_INDEX][1]
        self.sweep_rows.append((word, gain, relative))
        x = [item[0] * 360 / 256 for item in self.sweep_rows]
        self.gain_curve.setData(x, [item[1] for item in self.sweep_rows])
        self.phase_curve.setData(x, np.degrees(np.unwrap(np.radians([item[2] for item in self.sweep_rows]))))
        self.table.insertRow(word)
        for column, text in enumerate((str(word), f"{word * 360 / 256:.2f}", f"{gain:.2f}", f"{relative:.2f}")):
            self.table.setItem(word, column, QTableWidgetItem(text))
        self.status.setText(f"Measuring {word + 1}/256 — center frequency; " + ("THROUGH gain" if self.reference else "uncalibrated gain"))
        self.update_progress(word + 1)

    def start_progress(self, total):
        self.progress_started = time.monotonic()
        self.progress.setRange(0, total)
        self.progress.setValue(0)
        self.progress.setFormat("0% — estimating time")
        self.progress.setVisible(True)
        self.cancel_button.setEnabled(True)
        self.cancel_button.setVisible(True)

    def update_progress(self, done):
        total = self.progress.maximum()
        elapsed = time.monotonic() - self.progress_started
        remaining = max(0, round(elapsed * (total - done) / done))
        minutes, seconds = divmod(remaining, 60)
        self.progress.setValue(done)
        self.progress.setFormat(f"%p% — about {minutes}:{seconds:02d} remaining")

    def check_frequency_settings(self, settings):
        try:
            validate_frequency_range(*settings)
        except ValueError as error:
            QMessageBox.warning(self, "Frequency range", str(error))
            return False
        return True

    def start_reference(self):
        settings = (round(self.center.value() * 1e6), round(self.span.value() * 1e6))
        if not self.check_frequency_settings(settings):
            return
        if not self.confirm_measurement(
                "THROUGH reference",
                "Remove the phase shifter and connect NanoVNA CH0 directly to CH1 with the RF cables and adapter only.\n\n"
                "This replaces the saved THROUGH reference.",
                (REFERENCE_FILE,)):
            return
        self.set_controls_enabled(False)
        self.status.setText("Measuring THROUGH reference — sweep 0/10")
        self.start_progress(10)
        self.worker = Measurement(*settings)
        self.worker.progress.connect(self.show_reference_progress)
        self.worker.finished_measurement.connect(lambda rows: self.save_reference(rows, settings))
        self.worker.failed.connect(self.show_error)
        self.worker.finished.connect(self.enable_controls)
        self.worker.start()

    def show_reference_progress(self, count):
        self.status.setText(f"Measuring THROUGH reference — sweep {count}/10")
        self.update_progress(count)

    def set_controls_enabled(self, enabled):
        for control in (self.sweep_button, self.repeat_button, self.through_button, self.center, self.span,
                        self.selector, self.angle_box, self.measure_button):
            control.setEnabled(enabled)

    def enable_controls(self):
        self.set_controls_enabled(True)
        self.cancel_button.setVisible(False)
        if self.progress.isVisible() and self.progress.value() < self.progress.maximum():
            self.progress.setFormat("Stopped at %p%")
        if self.cancel_requested:
            self.cancel_requested = False
            self.status.setText("Cancelled — nothing was saved")
        self.update_data_summary()

    def cancel_measurement(self):
        if self.worker is not None and self.worker.isRunning():
            self.worker.requestInterruption()
            self.cancel_requested = True
            self.cancel_button.setEnabled(False)
            self.status.setText("Cancelling after the current measurement…")

    def confirm_measurement(self, title, instructions, files):
        saved = [f"{path.name}: saved {time.strftime('%d %b %Y, %H:%M', time.localtime(path.stat().st_mtime))}"
                 for path in files if path.exists()]
        text = instructions
        if saved:
            text += "\n\nCurrently saved:\n" + "\n".join(saved)
        answer = QMessageBox.question(self, title, text + "\n\nContinue?",
                                      QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
                                      QMessageBox.StandardButton.Cancel)
        return answer == QMessageBox.StandardButton.Yes

    def sync_angle_box(self, angle):
        self.angle_box.blockSignals(True)
        self.angle_box.setValue(round(angle) % 360)
        self.angle_box.blockSignals(False)

    def set_angle_from_box(self, value):
        self.selector.angle = float(value)
        self.selector.measured_text = "—"
        self.selector.update()
        self.update_phase_selection(self.selector.angle)

    def save_reference(self, rows, settings):
        if any(not math.isfinite(gain) for _, gain, _ in rows):
            self.show_error("Invalid THROUGH reference signal.")
            return
        self.reference = rows
        self.reference_settings = settings
        self.update_reference_plots()
        self.plot_tabs.setCurrentWidget(self.reference_tab)
        self.show_measurement(rows)
        self.save_reference_file()

    def update_reference_plots(self):
        frequencies = [row[0] / 1e6 for row in self.reference]
        self.reference_gain_curve.setData(frequencies, [row[1] for row in self.reference])
        self.reference_phase_curve.setData(frequencies, np.degrees(np.unwrap(np.radians([row[2] for row in self.reference]))))

    def show_measurement(self, rows):
        self.table.setColumnCount(3)
        self.table.setHorizontalHeaderLabels(["Frequency (MHz)", "Gain (dB)", "Phase (°)"])
        if self.reference is not None:
            rows = [(frequency, gain - ref_gain, (phase - ref_phase + 180) % 360 - 180)
                    for (frequency, gain, phase), (_, ref_gain, ref_phase) in zip(rows, self.reference)]
        self.table.setRowCount(len(rows))
        for row, (frequency, gain, phase) in enumerate(rows):
            for column, text in enumerate((f"{frequency / 1e6:.3f}", f"{gain:.2f}", f"{phase:.2f}")):
                self.table.setItem(row, column, QTableWidgetItem(text))
        self.status.setText("THROUGH normalized" if self.reference is not None else "Uncalibrated S21")

    def show_error(self, message):
        self.status.setText("Measurement failed")
        self.selector.measured_text = "—"
        self.selector.update()
        QMessageBox.warning(self, "Measurement failed", message)

    def closeEvent(self, event):
        if self.worker and self.worker.isRunning():
            self.worker.requestInterruption()
            self.worker.wait()
        event.accept()


if __name__ == "__main__":
    if sys.platform == "win32":
        import ctypes
        # Own taskbar identity, so Windows shows the app icon instead of the Python icon.
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("HB9IIU.PE44820Characterization")
    app = QApplication(sys.argv)
    app.setWindowIcon(QIcon(str(ASSET_DIR / "doc" / "app.ico")))
    window = Window()
    window.show()
    sys.exit(app.exec())

