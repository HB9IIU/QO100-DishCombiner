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
    QVBoxLayout, QHBoxLayout, QWidget, QTabWidget, QProgressBar, QFrame, QSplitter, QScrollArea, QSlider,
)

SWEEP_POINTS = 71
CENTER_INDEX = SWEEP_POINTS // 2


def validate_frequency_range(center_hz, span_hz):
    step_hz = round(span_hz / (SWEEP_POINTS - 1))
    if step_hz <= 0 or center_hz - CENTER_INDEX * step_hz < 1_100_000_000 or center_hz + CENTER_INDEX * step_hz > 3_000_000_000:
        raise ValueError("The full sweep must stay between 1100 and 3000 MHz.")


ESP32_IDENTITY = "PE43702-CTRL"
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
REFERENCE_FILE = APP_DIR / "attenuator_through_reference.json"
SWEEP_FILE = APP_DIR / "attenuator_characterization_sweep.csv"
REPEATABILITY_FILE = APP_DIR / "attenuator_repeatability.csv"
LOOKUP_FILE = APP_DIR / "attenuator_lookup_table.csv"
CALIBRATION_FILE = APP_DIR / "attenuator_calibration.json"
WORDS = 128
RUNS = 10
POLYNOMIAL_ORDER = 4


def fit_polynomial(attenuation):
    """Fit measured attenuation (per control word) against nominal; return coefficients (highest power first) and RMS error."""
    nominal = np.arange(WORDS) * 0.25
    coefficients = np.polyfit(nominal, attenuation, POLYNOMIAL_ORDER)
    rms = np.sqrt(np.mean((np.asarray(attenuation) - np.polyval(coefficients, nominal)) ** 2))
    return [float(c) for c in coefficients], float(rms)


def format_polynomial(coefficients):
    terms = []
    for power, value in zip(range(len(coefficients) - 1, -1, -1), coefficients):
        x = {0: "", 1: "·x", 2: "·x²", 3: "·x³", 4: "·x⁴"}[power]
        terms.append(f"{value:+.4g}{x}")
    return "y = " + "  ".join(terms)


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
                for word in range(128):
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
                for run in range(RUNS):
                    for word in range(WORDS):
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
        self.setWindowTitle("PE43702 Characterization")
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
        self.sweep_button = QPushButton("Sweep all 128 attenuation settings")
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
        self.gain_plot.setLabel("bottom", "Nominal attenuation", units="dB")
        self.gain_plot.showGrid(x=True, y=True)
        self.gain_curve = self.gain_plot.plot(pen=pg.mkPen("c", width=2))
        self.phase_plot = pg.PlotWidget(title="Phase relative to word 0")
        self.phase_plot.setLabel("left", "Measured phase", units="°")
        self.phase_plot.setLabel("bottom", "Nominal attenuation", units="dB")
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
            "<b>Attenuation sweep</b><br>"
            "Connect the attenuator between the NanoVNA ports, using the same RF cables as for the THROUGH reference.<br>"
            "NanoVNA CH0  ──  attenuator  ──  NanoVNA CH1<br>"
            "The ESP32 changes all 128 settings while the NanoVNA measures gain at the selected center frequency.<br>"
            "Gain is relative to the THROUGH reference; negative gain indicates signal loss."
        )
        sweep_info.setWordWrap(True)
        sweep_info.setStyleSheet("font-size: 16px;")
        sweep_layout.addWidget(sweep_info)
        sweep_layout.addWidget(self.sweep_button, alignment=Qt.AlignmentFlag.AlignLeft)
        sweep_layout.addWidget(self.gain_plot)

        reference_plots = QWidget()
        reference_layout = QVBoxLayout(reference_plots)
        reference_info = QLabel(
            "<b>THROUGH reference</b><br>"
            "Choose the center frequency and span for your measurements. "
            "The reference records the response of the RF connections without the attenuator, "
            "so later measurements can be compared with it."
        )
        reference_info.setWordWrap(True)
        reference_info.setStyleSheet("font-size: 16px;")
        reference_layout.addWidget(reference_info)
        reference_layout.addLayout(form)
        frequency_note = QLabel("PE43702 range: 9 kHz–4 GHz. This app uses the existing NanoVNA sweep range of 1100–3000 MHz.")
        frequency_note.setWordWrap(True)
        reference_layout.addWidget(frequency_note)
        reference_setup = QLabel(
            "Connect the NanoVNA ports together using the RF cables and adapter you will use for the measurement. "
            "Remove the attenuator for this step.<br>"
            "NanoVNA CH0  ──  RF cables / adapter  ──  NanoVNA CH1<br>"
            "Then measure and save the reference."
        )
        reference_setup.setWordWrap(True)
        reference_setup.setStyleSheet("font-size: 16px;")
        reference_layout.addWidget(reference_setup)
        reference_layout.addWidget(self.through_button, alignment=Qt.AlignmentFlag.AlignLeft)
        next_step = QLabel("After the reference is saved, move to the next tab: Attenuation sweep.")
        next_step.setWordWrap(True)
        next_step.setStyleSheet("font-size: 16px;")
        reference_layout.addWidget(next_step)
        reference_layout.addWidget(self.reference_gain_plot)

        self.plot_tabs.addTab(reference_plots, "THROUGH reference")
        self.plot_tabs.addTab(sweep_plots, "Attenuation sweep")
        self.reference_tab = reference_plots
        self.sweep_tab = sweep_plots
        self.error_plot = pg.PlotWidget(title="Averaged attenuation minus nominal")
        self.error_plot.setLabel("left", "Error (dB)")
        self.error_plot.setLabel("bottom", "Nominal attenuation (dB)")
        self.error_plot.showGrid(x=True, y=True)
        self.error_curve = self.error_plot.plot(pen=pg.mkPen("y", width=2))
        self.repeat_plot = pg.PlotWidget(title="Repeatability: each of the 10 sweeps minus their average")
        self.repeat_plot.setLabel("left", "Difference (dB)")
        self.repeat_plot.setLabel("bottom", "Nominal attenuation (dB)")
        self.repeat_plot.showGrid(x=True, y=True)
        self.repeat_curves = [self.repeat_plot.plot(pen=pg.mkPen(pg.intColor(i, hues=RUNS), width=1)) for i in range(RUNS)]
        repeat_plots = QWidget()
        self.repeat_tab = repeat_plots
        repeat_layout = QVBoxLayout(repeat_plots)
        model_info = QLabel("<b>Build model</b><br>Run ten sweeps of all 128 settings and average them into a lookup table "
                            "of measured attenuation, relative to control word 0.<br>After the model is saved, go to the Test attenuation tab.")
        model_info.setWordWrap(True)
        model_info.setStyleSheet("font-size: 16px;")
        repeat_layout.addWidget(model_info)
        repeat_layout.addWidget(self.repeat_button, alignment=Qt.AlignmentFlag.AlignLeft)
        self.model_label = QLabel("Model: —")
        self.model_label.setWordWrap(True)
        repeat_layout.addWidget(self.model_label)
        repeat_layout.addWidget(self.error_plot)
        repeat_layout.addWidget(self.repeat_plot)
        self.plot_tabs.addTab(repeat_plots, "Build model")

        self.target_box = QDoubleSpinBox()
        self.target_box.setRange(0, 31.75)
        self.target_box.setSingleStep(0.25)
        self.target_box.setDecimals(2)
        self.target_box.setSuffix(" dB")
        self.target_slider = QSlider(Qt.Orientation.Horizontal)
        self.target_slider.setRange(0, 3175)
        self.target_slider.setSingleStep(25)
        self.target_slider.setPageStep(100)
        self.target_box.valueChanged.connect(self.set_target_from_box)
        self.target_slider.valueChanged.connect(lambda value: self.target_box.setValue(value / 100))
        self.target_slider.sliderReleased.connect(self.start_control_measurement)
        self.measure_button = QPushButton("Set and measure")
        self.measure_button.setObjectName("primaryButton")
        self.measure_button.clicked.connect(self.start_control_measurement)
        self.word_label = QLabel("Control word: —")
        self.word_label.setObjectName("controlValue")
        self.control_result = QLabel("Measured attenuation: —")
        self.control_result.setObjectName("controlValue")
        control_tab = QWidget()
        self.control_tab = control_tab
        control_layout = QVBoxLayout(control_tab)
        control_layout.setContentsMargins(32, 24, 32, 24)
        control_layout.setSpacing(18)
        control_info = QLabel("<b>Test attenuation settings</b><br>Choose the attenuation you want <i>in addition to</i> the insertion loss "
                              "(control word 0 = 0 dB). The app calculates the control word from the fitted 4th-order polynomial model, "
                              "sets it and measures the result.<br>Drag the slider and release, or type a value and press Set and measure.")
        control_info.setWordWrap(True)
        control_info.setStyleSheet("font-size: 16px;")
        control_layout.addWidget(control_info)
        self.sweep_fit_label = QLabel("10-sweep model: not available")
        self.sweep_fit_label.setWordWrap(True)
        control_layout.addWidget(self.sweep_fit_label)
        target_row = QHBoxLayout()
        target_row.addWidget(QLabel("Requested attenuation:"))
        target_row.addWidget(self.target_box)
        target_row.addWidget(self.measure_button)
        target_row.addStretch()
        control_layout.addLayout(target_row)
        control_layout.addWidget(self.target_slider)
        control_layout.addWidget(self.word_label)
        control_layout.addWidget(self.control_result)
        control_layout.addStretch()
        self.plot_tabs.addTab(control_tab, "Test attenuation")
        introduction = QWidget()
        intro_layout = QVBoxLayout(introduction)
        intro_layout.setContentsMargins(32, 30, 32, 30)
        intro_layout.setSpacing(20)
        intro = QLabel(
            "<h2>What does this app do?</h2>"
            "<p>This app measures your PE43702 attenuator at a frequency you choose.</p>"
            "<p>The NanoVNA measures gain while the ESP32 changes the attenuation setting.</p>"
            "<p>First measure the THROUGH reference with only the RF cables and adapter. "
            "Then connect the attenuator and run the 128-setting sweep.</p>"
            "<p>Gain is referenced to the THROUGH connection.</p>"
            "<p><b>What you need:</b> a NanoVNA V2, ESP32, PE43702 module and RF cables.</p>"
            "<p>Connect both devices to the computer and check the indicators at the top right.</p>"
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
            "<h2>About the attenuator</h2>"
            "<p>The PE43702 module reduces the level of an RF signal passing between its SMA connectors.</p>"
            "<p>It has 128 settings from 0 to 31.75 dB in 0.25 dB steps; the module also has insertion loss.</p>"
            "<p>The ESP32 controls the module and the NanoVNA measures its response.</p>"
            "<p><b>Next:</b> Open the Start here tab.</p>"
        )
        module_text.setWordWrap(True)
        module_text.setStyleSheet("font-size: 20px;")
        module_layout.addWidget(module_text)
        module_picture = QLabel()
        module_picture.setPixmap(QPixmap(str(ASSET_DIR / "doc" / "Attenuator" / "DigitalAttenuator.png")).scaled(650, 420, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))
        pictures = QHBoxLayout()
        pictures.setSpacing(40)
        pictures.addWidget(module_picture, alignment=Qt.AlignmentFlag.AlignTop)

        pictures.addStretch()
        module_layout.addLayout(pictures)
        module_layout.addStretch()
        module_scroll = QScrollArea()
        module_scroll.setWidgetResizable(True)
        module_scroll.setWidget(module_intro)
        self.plot_tabs.insertTab(0, module_scroll, "Intro")
        self.plot_tabs.setCurrentWidget(module_scroll)
        for plot in (self.gain_plot, self.phase_plot, self.reference_gain_plot,
                     self.reference_phase_plot, self.repeat_plot, self.error_plot):
            plot.setBackground("#101a27")
            plot.setMouseEnabled(x=False, y=False)
            plot.setMenuEnabled(False)
            plot.getPlotItem().getAxis("bottom").enableAutoSIPrefix(False)
            plot.getPlotItem().getAxis("left").enableAutoSIPrefix(False)
            for axis in ("bottom", "left"):
                plot.getPlotItem().getAxis(axis).setPen(pg.mkPen("#60768c"))
                plot.getPlotItem().getAxis(axis).setTextPen(pg.mkPen("#aebfd0"))

        title = QLabel("PE43702 Characterization")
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
            lambda _: self.results_panel.setVisible(self.plot_tabs.currentWidget() not in (module_scroll, intro_scroll, control_tab, repeat_plots))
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
        self.repeat_rows = [[] for _ in range(RUNS)]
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
        self.update_model_view()
        self.center.valueChanged.connect(self.update_data_summary)
        self.span.valueChanged.connect(self.update_data_summary)
        self.center.valueChanged.connect(self.update_model_view)
        self.update_data_summary()

    def update_data_summary(self):
        center = round(self.center.value() * 1e6)
        span = round(self.span.value() * 1e6)
        if self.reference_settings is None:
            reference = '<span style="color:#ff8c8c">THROUGH reference: none saved</span>'
        elif self.reference_settings != (center, span):
            reference = '<span style="color:#ffc86b">THROUGH reference: frequency settings differ</span>'
        else:
            reference = '<span style="color:#74e3a2">THROUGH reference ✓</span>'
        try:
            self.load_model()
            model = '<span style="color:#74e3a2">Model ✓</span>'
        except ValueError as error:
            color = "#ffc86b" if CALIBRATION_FILE.exists() else "#ff8c8c"
            model = f'<span style="color:{color}">{error}</span>'
        self.data_summary.setText(f'Selected: {center / 1e6:.3f} MHz · span {span / 1e6:.3f} MHz   |   {reference}   |   {model}')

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

    def load_model(self):
        """Return (calibration, measured attenuation per word) for the selected frequency."""
        if not CALIBRATION_FILE.exists() or not LOOKUP_FILE.exists():
            raise ValueError("Model: none saved")
        try:
            with CALIBRATION_FILE.open(encoding="utf-8") as file:
                model = json.load(file)
            frequency = int(model["frequency_hz"])
            with LOOKUP_FILE.open(encoding="utf-8", newline="") as file:
                rows = list(csv.DictReader(file))
            attenuation = [float(row["attenuation_db"]) for row in rows]
            if (len(rows) != WORDS or not all(map(math.isfinite, attenuation))
                    or any(int(row["control_word"]) != i or int(row["frequency_hz"]) != frequency for i, row in enumerate(rows))):
                raise ValueError
            model["insertion_loss_db"] = float(model["insertion_loss_db"])
            model["polynomial"] = [float(c) for c in model["polynomial"]]
            model["rms_fit_error_db"] = float(model["rms_fit_error_db"])
            if len(model["polynomial"]) != POLYNOMIAL_ORDER + 1 or not all(map(math.isfinite, model["polynomial"])):
                raise ValueError
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise ValueError("Model: invalid files") from error
        if frequency != round(self.center.value() * 1e6):
            raise ValueError(f"Model: saved for {frequency / 1e6:.3f} MHz")
        return model, attenuation

    def update_model_view(self):
        """Refresh everything that depends on the saved model."""
        try:
            model, attenuation = self.load_model()
        except ValueError as error:
            self.model_label.setText(f"{error} — build a model at the selected frequency.")
            self.sweep_fit_label.setText(f"10-sweep model: {error}")
            self.error_curve.clear()
        else:
            equation = format_polynomial(model["polynomial"])
            self.model_label.setText(
                f"Insertion loss {model['insertion_loss_db']:.2f} dB · range {attenuation[-1]:.2f} dB\n"
                f"Model used for testing: {equation}   (RMS fit error {model['rms_fit_error_db']:.3f} dB)")
            self.sweep_fit_label.setText(
                f"10-sweep model at {model['frequency_hz'] / 1e6:.3f} MHz   (x = nominal, y = relative attenuation, dB)\n"
                f"{equation}\nRMS fit error {model['rms_fit_error_db']:.3f} dB")
            nominal = np.arange(WORDS) * 0.25
            self.error_curve.setData(nominal, np.array(attenuation) - nominal)
            maximum = round(max(attenuation), 2)
            self.target_box.setMaximum(maximum)
            self.target_slider.setMaximum(round(maximum * 100))
        self.set_target_from_box(self.target_box.value())

    def select_word(self, target):
        """Choose the control word whose polynomial prediction is closest to the target."""
        model, _ = self.load_model()
        predicted = np.polyval(model["polynomial"], np.arange(WORDS) * 0.25)
        word = int(np.abs(predicted - target).argmin())
        return word, float(predicted[word])

    def set_target_from_box(self, value):
        self.target_slider.blockSignals(True)
        self.target_slider.setValue(round(value * 100))
        self.target_slider.blockSignals(False)
        try:
            word, expected = self.select_word(value)
        except ValueError:
            self.word_label.setText("Control word: —  (no model for this frequency)")
        else:
            self.word_label.setText(f"Control word: {word}  (nominal {word * 0.25:.2f} dB)  ·  model predicts {expected:.2f} dB")
        self.control_result.setText("Measured attenuation: —")

    def start_control_measurement(self):
        settings = (round(self.center.value() * 1e6), round(self.span.value() * 1e6))
        if not self.check_frequency_settings(settings):
            return
        if self.reference is None or settings != self.reference_settings:
            QMessageBox.warning(self, "THROUGH reference required", "Set a THROUGH reference for these frequency settings.")
            return
        target = self.target_box.value()
        try:
            word, _ = self.select_word(target)
        except ValueError as error:
            QMessageBox.warning(self, "Model required", f"{error}. Build a model at the selected frequency.")
            return
        self.control_requested = target
        self.set_controls_enabled(False)
        self.control_result.setText("Measuring…")
        self.status.setText(f"Setting word {word} and measuring…")
        self.worker = ControlMeasurement(*settings, word)
        self.worker.result.connect(self.show_control_measurement)
        self.worker.failed.connect(self.show_error)
        self.worker.finished.connect(self.enable_controls)
        self.worker.start()

    def show_control_measurement(self, result):
        baseline, measurement = result
        attenuation = baseline[1] - measurement[1]
        total_loss = self.reference[CENTER_INDEX][1] - measurement[1]
        self.control_result.setText(f"Measured attenuation: {attenuation:.2f} dB  (error {attenuation - self.control_requested:+.2f} dB)\n"
                                    f"Total loss including insertion loss: {total_loss:.2f} dB")
        self.status.setText("Attenuation measurement complete")

    def load_repeatability_csv(self):
        try:
            with open(REPEATABILITY_FILE, newline="", encoding="utf-8-sig") as file:
                raw = list(csv.DictReader(file))
            if len(raw) != RUNS * WORDS:
                raise ValueError("Expected 10 complete sweeps")
            gains = np.array([float(row["gain_db"]) for row in raw]).reshape(RUNS, WORDS)
            if not np.isfinite(gains).all():
                raise ValueError("Invalid repeatability data")
        except (OSError, ValueError, TypeError, KeyError) as error:
            self.status.setText(f"Could not load repeatability data: {error}")
            return
        self.plot_repeatability(gains)

    def plot_repeatability(self, gains):
        average = 20 * np.log10(np.mean(10 ** (gains / 20), axis=0))
        nominal = np.arange(WORDS) * 0.25
        for curve, run in zip(self.repeat_curves, gains):
            curve.setData(nominal, run - average)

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
                writer.writerow(["frequency_hz", "control_word", "nominal_attenuation_db", "gain_db", "gain_reference"])
                for word, gain, relative in self.sweep_rows:
                    writer.writerow([self.sweep_frequency_hz, word, word * 0.25, gain,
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
            if len(raw) != 128:
                raise ValueError("Expected 128 sweep points")
            rows = []
            for index, row in enumerate(raw):
                word = int(row["control_word"])
                frequency = int(row["frequency_hz"])
                gain = float(row["gain_db"])
                relative = float(row.get("phase_relative_to_word_0_deg", 0))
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
        self.table.setColumnCount(3)
        self.table.setHorizontalHeaderLabels(["Control word", "Nominal (dB)", "Gain (dB)"])
        for word, gain, relative in self.sweep_rows:
            self.table.insertRow(word)
            for column, value in enumerate((str(word), f"{word * 0.25:.2f}", f"{gain:.2f}")):
                self.table.setItem(word, column, QTableWidgetItem(value))
        x = [word * 0.25 for word, _, _ in self.sweep_rows]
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
        if self.reference[CENTER_INDEX][1] < -40:
            QMessageBox.warning(self, "Weak THROUGH reference", f"The saved THROUGH gain at the center frequency is {self.reference[CENTER_INDEX][1]:.1f} dB. Check the NanoVNA connections and measure the THROUGH reference again before sweeping.")
            return
        if not self.confirm_measurement("Attenuation sweep", "Connect the attenuator between NanoVNA CH0 and CH1 using the same RF cables as the THROUGH reference.\n\nThis replaces the saved attenuator sweep.", (SWEEP_FILE,)):
            return
        self.set_controls_enabled(False)
        self.table.clearContents()
        self.plot_tabs.setCurrentWidget(self.sweep_tab)
        self.table.setRowCount(0)
        self.table.setColumnCount(3)
        self.table.setHorizontalHeaderLabels(["Control word", "Nominal (dB)", "Gain (dB)"])
        self.sweep_first_phase = None
        self.sweep_rows = []
        self.sweep_frequency_hz = settings[0]
        self.sweep_normalized = self.reference is not None
        self.start_progress(128)
        self.gain_curve.clear()
        self.phase_curve.clear()
        self.gain_plot.enableAutoRange()
        self.phase_plot.enableAutoRange()
        self.worker = PhaseSweep(*settings)
        self.worker.point.connect(self.show_sweep_point)
        self.worker.failed.connect(self.show_error)
        self.worker.complete.connect(self.save_sweep_csv)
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
        if self.reference[CENTER_INDEX][1] < -40:
            QMessageBox.warning(self, "Weak THROUGH reference", "Check the NanoVNA connections and measure the THROUGH reference again.")
            return
        if not self.confirm_measurement(
                "Build model",
                "Connect the attenuator between NanoVNA CH0 and CH1, using the same RF cables as for the THROUGH reference.\n\n"
                "This runs 10 sweeps of all 128 settings and replaces the saved lookup table and model.",
                (LOOKUP_FILE, CALIBRATION_FILE)):
            return
        self.set_controls_enabled(False)
        self.repeat_rows = [[] for _ in range(RUNS)]
        self.sweep_frequency_hz = settings[0]
        self.start_progress(RUNS * WORDS)
        for curve in self.repeat_curves:
            curve.clear()
        self.plot_tabs.setCurrentWidget(self.repeat_tab)
        self.status.setText("Starting model sweeps…")
        self.worker = RepeatabilitySweep(*settings)
        self.worker.point.connect(self.show_repeat_point)
        self.worker.failed.connect(self.show_error)
        self.worker.complete.connect(self.finish_repeatability)
        self.worker.finished.connect(self.enable_controls)
        self.worker.start()

    def show_repeat_point(self, run, word, measurement):
        gain = measurement[1] - self.reference[CENTER_INDEX][1]
        self.repeat_rows[run].append(gain)
        self.status.setText(f"Build model: sweep {run + 1}/{RUNS}, setting {word + 1}/{WORDS}")
        self.update_progress(run * WORDS + word + 1)

    def finish_repeatability(self):
        if any(len(rows) != WORDS for rows in self.repeat_rows):
            self.show_error("Incomplete model data")
            return
        gains = np.array(self.repeat_rows)
        average = 20 * np.log10(np.mean(10 ** (gains / 20), axis=0))
        attenuation = average[0] - average
        nominal = np.arange(WORDS) * 0.25
        coefficients, rms = fit_polynomial(attenuation)
        frequency = self.sweep_frequency_hz
        calibration = {
            "frequency_hz": frequency,
            "measurement_runs": RUNS,
            "lookup_table": LOOKUP_FILE.name,
            "insertion_loss_db": float(-average[0]),
            "polynomial": coefficients,
            "polynomial_note": "attenuation_db = polyval(polynomial, nominal_db), highest power first",
            "rms_fit_error_db": rms,
        }
        try:
            self.write_csv(REPEATABILITY_FILE, ["frequency_hz", "run", "control_word", "gain_db"],
                           [[frequency, run + 1, word, gains[run, word]] for run in range(RUNS) for word in range(WORDS)])
            self.write_csv(LOOKUP_FILE, ["frequency_hz", "control_word", "nominal_attenuation_db", "attenuation_db", "total_loss_db", "std_db"],
                           [[frequency, word, nominal[word], attenuation[word], -average[word], gains[:, word].std()] for word in range(WORDS)])
            CALIBRATION_FILE.write_text(json.dumps(calibration, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        except (OSError, ValueError) as error:
            self.show_error(f"Could not save the model: {error}")
            return
        self.plot_repeatability(gains)
        self.update_model_view()
        self.status.setText(f"Model saved — {LOOKUP_FILE.name}")

    @staticmethod
    def write_csv(path, header, rows):
        with tempfile.NamedTemporaryFile(mode="w", newline="", encoding="utf-8", dir=path.parent, delete=False) as file:
            writer = csv.writer(file)
            writer.writerow(header)
            writer.writerows(rows)
        os.replace(file.name, path)

    def show_sweep_point(self, word, measurement):
        _, gain, phase = measurement
        if self.sweep_first_phase is None:
            self.sweep_first_phase = phase
        relative = (phase - self.sweep_first_phase + 180) % 360 - 180
        if self.reference is not None:
            gain -= self.reference[CENTER_INDEX][1]
        self.sweep_rows.append((word, gain, relative))
        x = [item[0] * 0.25 for item in self.sweep_rows]
        self.gain_curve.setData(x, [item[1] for item in self.sweep_rows])
        self.phase_curve.setData(x, np.degrees(np.unwrap(np.radians([item[2] for item in self.sweep_rows]))))
        self.table.insertRow(word)
        for column, text in enumerate((str(word), f"{word * 0.25:.2f}", f"{gain:.2f}")):
            self.table.setItem(word, column, QTableWidgetItem(text))
        self.status.setText(f"Measuring {word + 1}/128 — center frequency; " + ("THROUGH gain" if self.reference else "uncalibrated gain"))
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
                "Remove the attenuator and connect NanoVNA CH0 directly to CH1 with the RF cables and adapter only.\n\n"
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
                        self.target_box, self.target_slider, self.measure_button):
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
        self.table.setColumnCount(2)
        self.table.setHorizontalHeaderLabels(["Frequency (MHz)", "Gain (dB)"])
        if self.reference is not None:
            rows = [(frequency, gain - ref_gain, (phase - ref_phase + 180) % 360 - 180)
                    for (frequency, gain, phase), (_, ref_gain, ref_phase) in zip(rows, self.reference)]
        self.table.setRowCount(len(rows))
        for row, (frequency, gain, phase) in enumerate(rows):
            for column, text in enumerate((f"{frequency / 1e6:.3f}", f"{gain:.2f}")):
                self.table.setItem(row, column, QTableWidgetItem(text))
        self.status.setText("THROUGH normalized" if self.reference is not None else "Uncalibrated S21")

    def show_error(self, message):
        self.status.setText("Measurement failed")
        self.control_result.setText("Measured attenuation: —")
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
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("HB9IIU.PE43702Characterization")
    app = QApplication(sys.argv)
    app.setWindowIcon(QIcon(str(ASSET_DIR / "doc" / "app.ico")))
    window = Window()
    window.show()
    sys.exit(app.exec())

