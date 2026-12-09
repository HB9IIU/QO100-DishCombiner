"""Live NanoVNA readout of gain and phase between CH0 and CH1 (does not talk to the ESP32)."""
import collections
import sys

import pyqtgraph as pg
from PyQt6.QtCore import QThread, Qt, pyqtSignal
from PyQt6.QtGui import QIcon
from PyQt6.QtWidgets import (QApplication, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel,
                             QPushButton, QVBoxLayout, QWidget)

# Same NanoVNA V2 binary protocol code as the characterization app.
from attenuator import ASSET_DIR, CENTER_INDEX, measure_s21

SPAN_HZ = 1_000_000
HISTORY = 200


def wrap(degrees):
    return (degrees + 180) % 360 - 180


class Reader(QThread):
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


class Monitor(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("NanoVNA live gain and phase")
        self.resize(900, 700)
        self.zero = None     # (gain, phase) subtracted from the readings
        self.latest = None
        self.gains = collections.deque(maxlen=HISTORY)
        self.phases = collections.deque(maxlen=HISTORY)

        self.frequency = QDoubleSpinBox()
        self.frequency.setRange(1101, 2999)
        self.frequency.setDecimals(3)
        self.frequency.setValue(2400)
        self.frequency.setSuffix(" MHz")
        self.frequency.setKeyboardTracking(False)
        self.frequency.valueChanged.connect(self.change_frequency)
        self.zero_button = QPushButton("Set zero here")
        self.zero_button.clicked.connect(self.set_zero)
        self.clear_button = QPushButton("Remove zero")
        self.clear_button.clicked.connect(self.remove_zero)
        top = QHBoxLayout()
        top.addWidget(QLabel("Frequency:"))
        top.addWidget(self.frequency)
        top.addWidget(self.zero_button)
        top.addWidget(self.clear_button)
        top.addStretch()

        values = QGridLayout()
        self.gain_value, self.phase_value = QLabel("—"), QLabel("—")
        for column, (title, label) in enumerate((("Gain", self.gain_value), ("Phase", self.phase_value))):
            values.addWidget(QLabel(title), 0, column, Qt.AlignmentFlag.AlignCenter)
            label.setStyleSheet("font-size: 64px; font-weight: 600; color: #42d2ce;")
            values.addWidget(label, 1, column, Qt.AlignmentFlag.AlignCenter)
        self.mode = QLabel()
        self.status = QLabel("Starting…")

        self.gain_plot = pg.PlotWidget(title="Gain (dB)")
        self.phase_plot = pg.PlotWidget(title="Phase (°)")
        self.gain_curve = self.gain_plot.plot(pen=pg.mkPen("c", width=2))
        self.phase_curve = self.phase_plot.plot(pen=pg.mkPen("y", width=2))
        for plot in (self.gain_plot, self.phase_plot):
            plot.setBackground("#101a27")
            plot.showGrid(x=True, y=True)
            plot.setLabel("bottom", "Reading number")

        layout = QVBoxLayout(self)
        layout.addLayout(top)
        layout.addLayout(values)
        layout.addWidget(self.mode, alignment=Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.gain_plot, 1)
        layout.addWidget(self.phase_plot, 1)
        layout.addWidget(self.status)
        self.setStyleSheet("QWidget { background: #0c1420; color: #dce6ef; font-family: 'Segoe UI'; font-size: 11pt; }"
                           "QPushButton { background: #293c50; border: 1px solid #496075; border-radius: 5px; padding: 7px 14px; }"
                           "QDoubleSpinBox { background: #0e1927; border: 1px solid #43566c; padding: 5px; }")
        self.update_mode()
        self.reader = None
        self.start_reader()

    def start_reader(self):
        self.reader = Reader(round(self.frequency.value() * 1e6))
        self.reader.reading.connect(self.show_reading)
        self.reader.failed.connect(lambda message: self.status.setText(f"Problem: {message}"))
        self.reader.start()

    def stop_reader(self):
        self.reader.reading.disconnect()
        self.reader.requestInterruption()
        self.reader.wait()

    def change_frequency(self):
        self.stop_reader()
        self.latest = None
        self.remove_zero()  # a zero is only valid at the frequency where it was taken
        self.start_reader()

    def set_zero(self):
        if self.latest is not None:
            self.zero = self.latest
            self.reset_history()

    def remove_zero(self):
        self.zero = None
        self.reset_history()

    def reset_history(self):
        self.gains.clear()
        self.phases.clear()
        self.gain_curve.setData([])
        self.phase_curve.setData([])
        self.update_mode()

    def update_mode(self):
        self.mode.setText("Relative to the zero point" if self.zero else "Raw NanoVNA reading (includes cables, not calibrated)")

    def show_reading(self, gain, phase):
        self.latest = (gain, phase)
        if self.zero:
            gain, phase = gain - self.zero[0], wrap(phase - self.zero[1])
        self.gains.append(gain)
        self.phases.append(phase)
        self.gain_value.setText(f"{gain:+.2f} dB")
        self.phase_value.setText(f"{phase:+.1f}°")
        self.gain_curve.setData(list(self.gains))
        self.phase_curve.setData(list(self.phases))
        self.status.setText("Reading continuously")

    def closeEvent(self, event):
        self.stop_reader()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setWindowIcon(QIcon(str(ASSET_DIR / "doc" / "app.ico")))
    window = Monitor()
    window.show()
    sys.exit(app.exec())
