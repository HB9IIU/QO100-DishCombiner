"""Manual control of the dish combiner over USB: attenuation (path 1) and phase (path 2).

The ESP32-C6 runs src/combiner_usb.cpp. This app finds it, turns the requested attenuation and phase into
control words with the measured models, and sends them. Nothing is adjusted automatically.
"""
import collections
import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import serial
from serial.tools import list_ports
from PyQt6.QtCore import QPointF, QRectF, Qt, QThread, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QIcon, QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import (QApplication, QComboBox, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel,
                             QPushButton, QSlider, QVBoxLayout, QWidget)

# Same NanoVNA V2 binary protocol code as the characterization apps.
from attenuator import CENTER_INDEX, measure_s21
from spectrum import SpectrumPanel

APP_DIR = Path(sys.executable).resolve().parent if getattr(sys, "frozen", False) else Path(__file__).resolve().parent
ASSET_DIR = Path(__file__).resolve().parent
ATTENUATOR_MODEL = APP_DIR / "attenuator_calibration.json"
PHASE_MODEL = APP_DIR / "phase_calibration.json"
IDENTITY = "DISHCOMBINER-CTRL"
ATT_WORDS, PHASE_WORDS = 128, 256
FINE_RANGE = 15        # fine tune slider: plus and minus this many degrees
SPAN_HZ = 1_000_000
AVERAGE = 5          # readings averaged for the displayed measurement


def load_models():
    """Return (attenuation per control word in dB, phase per control word in degrees, attenuation model Hz, phase model Hz).

    Attenuation: 4th-order polynomial of the nominal attenuation. Phase: straight line of the nominal phase;
    control word 0 is the reference, so it is 0 degrees.
    """
    with ATTENUATOR_MODEL.open(encoding="utf-8") as file:
        attenuator = json.load(file)
    with PHASE_MODEL.open(encoding="utf-8") as file:
        phase = json.load(file)
    polynomial = [float(c) for c in attenuator["polynomial"]]
    equation = phase["phase_equation"]
    slope, intercept = float(equation["slope"]), float(equation["intercept_degrees"])
    if not all(map(math.isfinite, polynomial + [slope, intercept])):
        raise ValueError("model contains invalid numbers")
    attenuation = np.polyval(polynomial, np.arange(ATT_WORDS) * 0.25)
    degrees = (slope * np.arange(PHASE_WORDS) * 360 / 256 + intercept) % 360
    degrees[0] = 0.0
    return attenuation, degrees, int(attenuator["frequency_hz"]), int(phase["frequency_hz"])


def wrap(degrees):
    return (degrees + 180) % 360 - 180


def attenuation_word(attenuation, target):
    return int(np.abs(attenuation - target).argmin())


def phase_word(degrees, target):
    return int(np.abs((degrees - target + 180) % 360 - 180).argmin())


class Link(QThread):
    """Keeps the USB connection to the ESP32: finds it, sends the latest requested words, checks it still answers."""

    status = pyqtSignal(bool, str)   # connected, text
    restarted = pyqtSignal()         # the ESP32 starts with both words at 0 whenever a connection is made

    def __init__(self):
        super().__init__()
        self.lock = threading.Lock()
        self.pending = {}            # "A" / "P" -> latest word still to send

    def request(self, kind, word):
        with self.lock:
            self.pending[kind] = word

    def run(self):
        device = None
        last_contact = 0.0
        while not self.isInterruptionRequested():
            try:
                if device is None:
                    device = self.connect()
                    if device is None:
                        self.msleep(2000)
                        continue
                    last_contact = time.monotonic()
                with self.lock:
                    pending, self.pending = self.pending, {}
                for kind, word in pending.items():
                    self.command(device, f"{kind}{word}", f"OK {kind}{word}")
                    last_contact = time.monotonic()
                if not pending and time.monotonic() - last_contact > 2:
                    self.command(device, "ID", IDENTITY)
                    last_contact = time.monotonic()
            except (serial.SerialException, OSError, RuntimeError) as error:
                if device is not None:
                    device.close()
                    device = None
                self.status.emit(False, f"Connection lost ({error})")
                self.msleep(1000)
                continue
            self.msleep(20)
        if device is not None:
            device.close()

    def connect(self):
        """Open the first Espressif USB port that answers the ID command like the combiner firmware."""
        for port in list_ports.comports():
            if port.vid != 0x303A:
                continue
            try:
                device = serial.Serial(port.device, 115200, timeout=0.3)
            except serial.SerialException:
                self.status.emit(False, f"{port.device} is busy (another program uses it?)")
                continue
            time.sleep(2)            # opening the port can restart the ESP32-C6
            try:
                self.command(device, "ID", IDENTITY)
            except (serial.SerialException, RuntimeError):
                device.close()
                continue
            with self.lock:
                self.pending = {}
            self.status.emit(True, f"Connected · {port.device}")
            self.restarted.emit()
            return device
        self.status.emit(False, "ESP32 not found")
        return None

    @staticmethod
    def command(device, text, expected):
        """Send one line and wait for the reply that starts with expected (other lines, such as the welcome, are skipped)."""
        device.reset_input_buffer()
        device.write(f"{text}\n".encode("ascii"))
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            reply = device.readline().decode("ascii", errors="replace").strip()
            if reply.startswith(expected):
                return
            if reply == "ERROR":
                raise RuntimeError(f"ESP32 rejected {text}")
        raise RuntimeError(f"no answer to {text}")


class Reader(QThread):
    """Reads gain and phase between the NanoVNA ports continuously."""

    reading = pyqtSignal(float, float)
    failed = pyqtSignal(str)

    def __init__(self, center_hz):
        super().__init__()
        self.center_hz = center_hz

    def run(self):
        while not self.isInterruptionRequested():
            try:
                _, gain, phase = measure_s21(self.center_hz, SPAN_HZ)[CENTER_INDEX]
                self.reading.emit(gain, phase)
            except Exception as error:  # keep running: the NanoVNA may be unplugged and replugged
                self.failed.emit(str(error))
                self.msleep(1000)


class StationDiagram(QWidget):
    """Block diagram of the dual-dish uplink, showing the live attenuation and phase."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(150)
        self.attenuation, self.phase = "–", "–"

    def show_values(self, attenuation, phase):
        self.attenuation, self.phase = attenuation, phase
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        scale = min(self.width() / 660, self.height() / 200)
        p.translate((self.width() - 660 * scale) / 2, (self.height() - 200 * scale) / 2)
        p.scale(scale, scale)
        p.setPen(QPen(QColor("#93a9bc"), 2))
        for points in (((100, 100), (128, 100)), ((228, 100), (245, 100)), ((245, 45), (245, 155)),
                       ((245, 45), (278, 45)), ((245, 155), (278, 155)), ((388, 45), (418, 45)),
                       ((508, 45), (548, 45)), ((388, 155), (418, 155)), ((508, 155), (548, 155))):
            p.drawLine(QPointF(*points[0]), QPointF(*points[1]))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#93a9bc"))
        for x, y in ((128, 100), (278, 45), (278, 155), (418, 45), (548, 45), (418, 155), (548, 155)):
            p.drawPolygon(QPolygonF([QPointF(x, y), QPointF(x - 8, y - 4), QPointF(x - 8, y + 4)]))
        for x, y, w, h, label in ((8, 80, 92, 40, "PlutoSDR"), (136, 80, 92, 40, "Splitter"), (426, 25, 82, 40, "PA 1"),
                                  (426, 135, 82, 40, "PA 2"), (556, 25, 92, 40, "Dish 1"), (556, 135, 92, 40, "Dish 2")):
            self.box(p, QRectF(x, y, w, h), label, None, "#486276", "#dce6ef")
        self.box(p, QRectF(286, 20, 102, 50), "ATT", self.attenuation, "#42d2ce", "#42d2ce")
        self.box(p, QRectF(286, 130, 102, 50), "Phase", self.phase, "#42d2ce", "#42d2ce")

    @staticmethod
    def box(p, rect, label, value, border, text):
        p.setPen(QPen(QColor(border), 2))
        p.setBrush(QColor("#182536"))
        p.drawRoundedRect(rect, 6, 6)
        p.setPen(QColor(text))
        p.setFont(QFont("Segoe UI", 10, QFont.Weight.DemiBold))
        if value is None:
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, label)
        else:
            p.drawText(QRectF(rect.x(), rect.y() + 2, rect.width(), 24), Qt.AlignmentFlag.AlignCenter, label)
            p.drawText(QRectF(rect.x(), rect.y() + 24, rect.width(), 24), Qt.AlignmentFlag.AlignCenter, value)


class Card(QWidget):
    """A title, the current value, a slider and a small note."""

    def __init__(self, title, maximum):
        super().__init__()
        self.setObjectName("card")
        self.value = QLabel("–")
        self.value.setStyleSheet("font-size: 26px; font-weight: 600; color: #42d2ce;")
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, maximum)
        self.note = QLabel("–")
        self.note.setStyleSheet("color: #93a9bc; font-size: 9pt;")
        self.top = top = QHBoxLayout()
        heading = QLabel(title)
        heading.setStyleSheet("font-weight: 600;")
        top.addWidget(heading)
        top.addStretch()
        top.addWidget(self.value)
        self.box = layout = QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.slider)
        layout.addWidget(self.note)


class Window(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("QO-100 Dish Combiner")
        self.resize(860, 1020)
        self.att_word = self.phase_word = 0
        self.zero = None             # (gain, phase, model value of the tested path at that moment)
        self.latest = None
        self.deltas = collections.deque(maxlen=AVERAGE)
        self.reader = None
        try:
            self.attenuation, self.degrees, self.att_hz, self.phase_hz = load_models()
            description = (f"Attenuation model {self.att_hz / 1e6:.1f} MHz · phase model {self.phase_hz / 1e6:.1f} MHz")
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.attenuation = self.degrees = None
            self.att_hz = self.phase_hz = 2400_000_000
            description = f"No usable model ({error}): run the characterization apps first"

        title = QLabel("QO-100 Dish Combiner")
        title.setStyleSheet("font-size: 22px; font-weight: 600;")
        by = QLabel("By HB9IIU")
        by.setStyleSheet("color: #55c6c9;")
        self.status = QLabel("Looking for the ESP32…")
        self.status.setStyleSheet("color: #93a9bc;")
        self.led = QLabel()
        self.set_led("#647483")
        head = QVBoxLayout()
        head.addWidget(title)
        head.addWidget(by)
        header = QHBoxLayout()
        header.addLayout(head)
        header.addStretch()
        header.addWidget(self.status, alignment=Qt.AlignmentFlag.AlignTop)
        header.addWidget(self.led, alignment=Qt.AlignmentFlag.AlignTop)

        maximum = math.floor(float(self.attenuation.max()) * 4) if self.attenuation is not None else 0
        self.att_card = Card("Attenuation", maximum)           # slider unit: 0.25 dB
        self.model_maximum = maximum
        self.scale = QComboBox()                               # what the right end of the attenuation slider means
        self.scale.addItems([f"{n} dB" for n in range(5, 30)])
        self.scale.setCurrentText("10 dB")
        self.scale.setToolTip("Attenuation at the right end of the slider")
        self.scale.currentIndexChanged.connect(self.scale_changed)
        self.att_card.top.insertWidget(2, QLabel("Slider range 0 to"))
        self.att_card.top.insertWidget(3, self.scale)
        self.att_card.top.insertSpacing(4, 12)
        self.phase_card = Card("Phase", 359)                   # slider unit: 1 degree
        self.fine = QSlider(Qt.Orientation.Horizontal)         # fine tune around the main slider, in degrees
        self.fine.setRange(-FINE_RANGE, FINE_RANGE)
        self.fine.setFixedWidth(260)
        self.fine_value = QLabel("+0°")
        self.fine_value.setMinimumWidth(40)
        fine_row = QHBoxLayout()
        fine_row.addWidget(QLabel("Fine tune"))
        fine_row.addWidget(self.fine)
        fine_row.addWidget(self.fine_value)
        fine_row.addStretch()
        self.phase_card.box.insertLayout(2, fine_row)
        self.diagram = StationDiagram()
        self.build_measure_card()
        footer = QLabel(description)
        footer.setStyleSheet("color: #93a9bc; font-size: 9pt;")

        layout = QVBoxLayout(self)
        layout.addLayout(header)
        self.spectrum_panel = SpectrumPanel()
        layout.addWidget(self.spectrum_panel)
        layout.addWidget(self.att_card)
        layout.addWidget(self.phase_card)
        layout.addWidget(self.measure_card)
        layout.addWidget(self.diagram, 1)
        layout.addWidget(footer)
        self.setStyleSheet("QWidget { background: #0c1420; color: #dce6ef; font-family: 'Segoe UI'; font-size: 11pt; }"
                           "#card { background: #182536; border: 1px solid #304258; border-radius: 8px; }"
                           "#card QWidget { background: transparent; }"
                           "QSlider::groove:horizontal { height: 6px; background: #43566c; border-radius: 3px; }"
                           "QSlider::sub-page:horizontal { background: #42d2ce; border-radius: 3px; }"
                           "QSlider::handle:horizontal { background: #42d2ce; width: 16px; margin: -6px 0; border-radius: 8px; }")

        self.link = Link()
        self.link.status.connect(self.show_status)
        self.link.restarted.connect(self.reset_sliders)
        self.att_card.slider.valueChanged.connect(self.attenuation_changed)
        self.phase_card.slider.valueChanged.connect(self.main_phase_moved)
        self.fine.valueChanged.connect(self.phase_changed)
        if self.attenuation is None:
            self.att_card.setEnabled(False)
            self.phase_card.setEnabled(False)
        self.scale_changed()
        self.reset_sliders()
        self.link.start()

    # ---- Test with the NanoVNA: the connected path is tested with its own slider ----

    def build_measure_card(self):
        self.measure_card = QWidget()
        self.measure_card.setObjectName("card")
        self.path = QComboBox()
        self.path.addItems(["Attenuation path", "Phase path"])
        self.frequency = QDoubleSpinBox()
        self.frequency.setRange(1101, 2999)
        self.frequency.setDecimals(3)
        self.frequency.setSuffix(" MHz")
        self.frequency.setKeyboardTracking(False)
        self.frequency.setValue(self.att_hz / 1e6)
        self.measure_button = QPushButton("Start measuring")
        self.measure_button.setCheckable(True)
        self.zero_button = QPushButton("Set zero here")
        self.fold = QPushButton("▸  Test with the NanoVNA")     # click to open or close this section
        self.fold.setCheckable(True)
        self.fold.setStyleSheet("QPushButton { border: none; background: transparent; font-weight: 600; text-align: left; padding: 2px; }")
        top = QHBoxLayout()
        for widget in (self.path, self.frequency, self.measure_button, self.zero_button):
            top.addWidget(widget)
        top.addStretch()
        grid = QGridLayout()
        self.expected_label, self.measured_label, self.difference_label = QLabel("–"), QLabel("–"), QLabel("–")
        self.titles = []
        for column, label in enumerate((self.expected_label, self.measured_label, self.difference_label)):
            title = QLabel()
            title.setStyleSheet("color: #93a9bc; font-size: 9pt;")
            label.setStyleSheet("font-size: 26px; font-weight: 600; color: #42d2ce;")
            grid.addWidget(title, 0, column, Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(label, 1, column, Qt.AlignmentFlag.AlignCenter)
            self.titles.append(title)
        self.measure_status = QLabel("Not measuring")
        self.measure_status.setStyleSheet("color: #93a9bc; font-size: 9pt;")
        self.measure_body = QWidget()
        body = QVBoxLayout(self.measure_body)
        body.setContentsMargins(0, 0, 0, 0)
        body.addLayout(top)
        body.addLayout(grid)
        body.addWidget(self.measure_status)
        self.measure_body.setVisible(False)                      # closed at the start
        layout = QVBoxLayout(self.measure_card)
        layout.addWidget(self.fold)
        layout.addWidget(self.measure_body)
        self.fold.toggled.connect(self.fold_toggled)
        self.path.currentIndexChanged.connect(self.path_changed)
        self.frequency.valueChanged.connect(self.frequency_changed)
        self.measure_button.toggled.connect(self.toggle_measuring)
        self.zero_button.clicked.connect(self.set_zero)
        if self.attenuation is None:
            self.measure_card.setEnabled(False)
        self.refresh_titles()

    def fold_toggled(self, open_):
        self.fold.setText(("▾" if open_ else "▸") + "  Test with the NanoVNA")
        self.measure_body.setVisible(open_)
        if not open_:
            self.measure_button.setChecked(False)               # closing the section also frees the NanoVNA

    def testing_attenuation(self):
        return self.path.currentIndex() == 0

    def refresh_titles(self):
        unit = "dB" if self.testing_attenuation() else "°"
        what = "attenuation" if self.testing_attenuation() else "phase"
        self.titles[0].setText(f"Expected {what} change ({unit}), from the model")
        self.titles[1].setText(f"Measured {what} change ({unit})")
        self.titles[2].setText("Difference (measured − expected)")

    def path_changed(self):
        self.refresh_titles()
        self.frequency.blockSignals(True)
        self.frequency.setValue((self.att_hz if self.testing_attenuation() else self.phase_hz) / 1e6)
        self.frequency.blockSignals(False)
        self.frequency_changed()

    def frequency_changed(self):
        self.stop_reader()
        self.latest = None
        self.remove_zero()               # a zero is only valid for one path at one frequency
        if self.measure_button.isChecked():
            self.start_reader()

    def toggle_measuring(self, on):
        if on:
            self.measure_button.setText("Stop measuring")
            self.measure_status.setText("Starting…")
            self.start_reader()
        else:
            self.measure_button.setText("Start measuring")
            self.measure_status.setText("Not measuring")
            self.stop_reader()
            self.latest = None

    def start_reader(self):
        self.reader = Reader(round(self.frequency.value() * 1e6))
        self.reader.reading.connect(self.show_reading)
        self.reader.failed.connect(lambda message: self.measure_status.setText(f"NanoVNA problem: {message}"))
        self.reader.start()

    def stop_reader(self):
        if self.reader is not None:
            self.reader.reading.disconnect()
            self.reader.requestInterruption()
            self.reader.wait()
            self.reader = None

    def model_value(self):
        """What the model says for the tested path at the present slider position."""
        if self.testing_attenuation():
            return float(self.attenuation[self.att_word])
        return float(self.degrees[self.phase_word])

    def set_zero(self):
        if self.latest is not None:
            self.zero = (*self.latest, self.model_value())
            self.deltas.clear()
            self.update_measure()

    def remove_zero(self):
        self.zero = None
        self.deltas.clear()
        self.update_measure()

    def tested_value_changed(self, attenuation):
        """The slider of the path under test moved: older readings no longer describe it."""
        if attenuation == self.testing_attenuation():
            self.deltas.clear()
            self.update_measure()

    def show_reading(self, gain, phase):
        self.latest = (gain, phase)
        if self.zero:
            # attenuation: more attenuation lowers the gain; phase: relative to the zero point
            self.deltas.append(self.zero[0] - gain if self.testing_attenuation() else wrap(phase - self.zero[1]))
        self.measure_status.setText("Reading continuously" if self.zero else
                                    f"Reading continuously · raw {gain:+.1f} dB, {phase:+.1f}° (includes cables) · set the zero first")
        self.update_measure()

    def update_measure(self):
        if not self.zero or not self.deltas:
            for label in (self.expected_label, self.measured_label, self.difference_label):
                label.setText("–")
            return
        measured = sum(self.deltas) / len(self.deltas)
        if self.testing_attenuation():
            expected = self.model_value() - self.zero[2]
            self.expected_label.setText(f"{expected:+.1f} dB")
            self.measured_label.setText(f"{measured:+.1f} dB")
            self.difference_label.setText(f"{measured - expected:+.1f} dB")
        else:
            expected = wrap(self.model_value() - self.zero[2])
            self.expected_label.setText(f"{expected:+.1f}°")
            self.measured_label.setText(f"{measured:+.1f}°")
            self.difference_label.setText(f"{wrap(measured - expected):+.1f}°")

    def set_led(self, color):
        self.led.setFixedSize(14, 14)
        self.led.setStyleSheet(f"background: {color}; border-radius: 7px;")

    def show_status(self, connected, text):
        self.status.setText(text)
        self.set_led("#3ddc84" if connected else "#ff4d5e")

    def reset_sliders(self):
        """The ESP32 starts with both words at 0, so the sliders start there too."""
        for slider in (self.att_card.slider, self.phase_card.slider, self.fine):
            slider.blockSignals(True)
            slider.setValue(0)
            slider.blockSignals(False)
        self.attenuation_changed(0, send=False)
        self.phase_changed(0, send=False)

    def scale_changed(self):
        """The slider's right end is the chosen number of dB (never more than the model reaches)."""
        if self.attenuation is not None:
            # a value above the new end moves back to it, which also sends the matching word
            self.att_card.slider.setMaximum(min(self.model_maximum, int(self.scale.currentText().split()[0]) * 4))

    def attenuation_changed(self, quarter_db, send=True):
        if self.attenuation is None:
            return
        word = attenuation_word(self.attenuation, quarter_db / 4)
        self.att_word = word
        self.tested_value_changed(True)
        text = f"{max(0.0, float(self.attenuation[word])):.1f} dB"
        self.att_card.value.setText(text)
        self.att_card.note.setText(f"Added to the insertion loss of about 2.8 dB. Control word {word}")
        self.diagram.show_values(text, self.diagram.phase)
        if send:
            self.link.request("A", word)

    def main_phase_moved(self):
        """Moving the main slider puts the fine tune back to the middle, so no offset stays hidden."""
        self.fine.blockSignals(True)
        self.fine.setValue(0)
        self.fine.blockSignals(False)
        self.phase_changed()

    def phase_changed(self, _=None, send=True):
        if self.degrees is None:
            return
        fine = self.fine.value()
        self.fine_value.setText(f"{fine:+d}°")
        word = phase_word(self.degrees, (self.phase_card.slider.value() + fine) % 360)
        self.phase_word = word
        self.tested_value_changed(False)
        text = f"{round(float(self.degrees[word])) % 360}°"
        self.phase_card.value.setText(text)
        self.phase_card.note.setText(f"Control word {word}")
        self.diagram.show_values(self.diagram.attenuation, text)
        if send:
            self.link.request("P", word)

    def closeEvent(self, event):
        self.stop_reader()
        self.spectrum_panel.stop()
        self.link.requestInterruption()
        self.link.wait()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setWindowIcon(QIcon(str(ASSET_DIR / "doc" / "app.ico")))
    window = Window()
    window.show()
    sys.exit(app.exec())
