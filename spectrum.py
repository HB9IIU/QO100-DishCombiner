"""BATC QO-100 wideband spectrum with every signal's level against the beacon, and a time plot of one clicked signal.

The data comes from the public BATC server (wss://eshail.batc.org.uk/wb/fft, binary frames of 16-bit values).
Ported from the display used in QOCAST. Everything is display only.
"""
import collections
import math
import time

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import QObject, Qt, QTimer, QUrl, pyqtSignal
from PyQt6.QtNetwork import QNetworkRequest
from PyQt6.QtWebSockets import QWebSocket, QWebSocketHandshakeOptions
from PyQt6.QtWidgets import QHBoxLayout, QLabel, QVBoxLayout, QWidget

FEED_URL = "wss://eshail.batc.org.uk/wb/fft"
F0, F1 = 10490.5, 10499.5            # MHz covered by the feed
UNITS_PER_DB = 3276.8                # feed units per dB
TOP_DB, BOTTOM_DB = 1.6, -8.9       # vertical range of the plot (10.5 dB): the beacon plateau sits near the top, with room for labels
BEACON = (10490.8, 10492.2)          # MHz range of the beacon, used as the 0 dB reference
SMOOTH_S = 10                        # seconds the beacon reference takes to follow changes
HISTORY_S = 120                      # seconds shown in the trend plot
GREEN, RED, TEAL = "#3ddc84", "#ff4d5e", "#42d2ce"


class Feed(QObject):
    """Receives the FFT frames and reconnects when the connection drops."""

    frame = pyqtSignal(object)       # numpy array of uint16
    state = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.socket = None
        self.stopped = False
        self.retry = QTimer(self)
        self.retry.setSingleShot(True)
        self.retry.timeout.connect(self.connect_feed)

    def connect_feed(self):
        self.stopped = False
        self.state.emit("Connecting…")
        self.socket = QWebSocket()
        self.socket.connected.connect(lambda: self.state.emit("Live"))
        self.socket.binaryMessageReceived.connect(self.received)
        self.socket.disconnected.connect(self.lost)
        options = QWebSocketHandshakeOptions()
        options.setSubprotocols(["fft"])
        self.socket.open(QNetworkRequest(QUrl(FEED_URL)), options)

    def received(self, data):
        self.frame.emit(np.frombuffer(bytes(data), dtype="<u2"))

    def lost(self):
        if not self.stopped:
            self.state.emit("No connection to BATC, retrying…")
            self.retry.start(3000)

    def stop(self):
        self.stopped = True
        self.retry.stop()
        if self.socket is not None:
            self.socket.close()


def styled_plot():
    plot = pg.PlotWidget()
    plot.setBackground("#101a27")
    plot.setMenuEnabled(False)
    plot.setMouseEnabled(False, False)
    plot.hideButtons()
    plot.showGrid(x=True, y=True, alpha=0.25)
    return plot


class SpectrumPanel(QWidget):
    def __init__(self):
        super().__init__()
        self.plateau = None          # beacon level in feed units, followed slowly
        self.plateau_time = 0.0
        self.levels = []             # signals found in the last frame: dicts with mhz, width, db
        self.labels = []             # text items, reused from frame to frame
        self.tracked = None          # (centre MHz, width MHz) of the clicked signal
        self.history = collections.deque()   # (time, dB) of the tracked signal

        # --- spectrum ---
        self.spectrum_state = QLabel("Connecting…")
        self.spectrum_state.setStyleSheet("color: #93a9bc; font-size: 9pt;")
        self.spectrum = styled_plot()
        self.spectrum.setFixedHeight(230)
        self.spectrum.setXRange(F0, F1, padding=0)
        self.spectrum.setYRange(BOTTOM_DB, TOP_DB, padding=0)
        self.spectrum.getAxis("bottom").setTicks([[(f, f"{f:.1f}") for f in (10490.5, 10492.5, 10494.5, 10496.5, 10498.5)]])
        self.spectrum.setLabel("left", "dB vs beacon")
        self.spectrum.setLabel("bottom", "MHz")
        self.spectrum.setCursor(Qt.CursorShape.CrossCursor)
        self.trace = self.spectrum.plot(pen=pg.mkPen("#ffd43b", width=1.5), fillLevel=BOTTOM_DB,
                                        brush=pg.mkBrush(255, 212, 59, 70))
        self.band = pg.LinearRegionItem(values=(F0, F0), movable=False, pen=pg.mkPen(None),
                                        brush=pg.mkBrush(66, 210, 206, 50))
        self.band.setVisible(False)
        self.spectrum.addItem(self.band)
        self.spectrum.scene().sigMouseClicked.connect(self.clicked)

        # --- trend of the clicked signal ---
        self.trend_title = QLabel("Click a signal in the spectrum to track it")
        self.trend_title.setStyleSheet("font-weight: 600;")
        self.trend_value = QLabel("")
        self.trend_value.setStyleSheet("font-size: 26px; font-weight: 600; color: #42d2ce;")
        self.trend = styled_plot()
        self.trend.setFixedHeight(170)
        self.trend.setXRange(-HISTORY_S, 0, padding=0)
        self.trend.setLabel("left", "dB vs beacon")
        self.trend.setLabel("bottom", "seconds ago")
        self.trend_curve = self.trend.plot(pen=pg.mkPen(TEAL, width=2))

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.card("BATC QO-100 wideband spectrum", self.spectrum_state, self.spectrum))
        layout.addWidget(self.card(self.trend_title, self.trend_value, self.trend))

        self.feed = Feed()
        self.feed.frame.connect(self.show_frame)
        self.feed.state.connect(self.spectrum_state.setText)
        self.feed.connect_feed()

    @staticmethod
    def card(title, right, plot):
        card = QWidget()
        card.setObjectName("card")
        heading = QLabel(title) if isinstance(title, str) else title
        if isinstance(title, str):
            heading.setStyleSheet("font-weight: 600;")
        top = QHBoxLayout()
        top.addWidget(heading)
        top.addStretch()
        top.addWidget(right)
        layout = QVBoxLayout(card)
        layout.addLayout(top)
        layout.addWidget(plot)
        return card

    def stop(self):
        self.feed.stop()

    # ---- every new frame ----

    def show_frame(self, frame):
        n = len(frame)
        if n < 100:
            return
        index = lambda mhz: round((mhz - F0) * (n - 1) / (F1 - F0))
        values = frame.astype(float)
        noise = float(np.median(values))
        beacon = np.sort(values[index(BEACON[0]):index(BEACON[1])])
        top = float(beacon[int(len(beacon) * 0.75)])        # the plateau, not its spikes
        now = time.monotonic()
        if self.plateau is None:
            self.plateau = top
        elif top - noise > 2 * UNITS_PER_DB:                 # only follow a real beacon
            keep = math.exp(-(now - self.plateau_time) / SMOOTH_S)
            self.plateau = top + (self.plateau - top) * keep
        self.plateau_time = now

        self.trace.setData(F0 + np.arange(n) * (F1 - F0) / (n - 1), (values - self.plateau) / UNITS_PER_DB)
        self.find_signals(values, noise, n)
        self.update_trend(values, index, now)

    def find_signals(self, values, noise, n):
        """Every signal above the noise (except the beacon): its level against the beacon plateau."""
        per_bin = (F1 - F0) / (n - 1)
        above = np.concatenate(([False], values > noise + 2 * UNITS_PER_DB, [False]))
        edges = np.flatnonzero(above[1:] != above[:-1])
        found = []
        for start, end in zip(edges[::2], edges[1::2]):      # the run values[start:end]
            if end >= n:                                     # touches the edge of the band: not a whole signal
                continue
            mhz, width = F0 + (start + end - 1) / 2 * per_bin, (end - start) * per_bin
            if width < 0.04 or mhz < 10492.3:                # noise spikes, and the beacon itself
                continue
            margin = int((end - start) * 0.15)
            core = np.sort(values[start + margin:end - margin])
            top = float(core[int(len(core) * 0.75)])
            db = (top - self.plateau) / UNITS_PER_DB
            before = next((s for s in self.levels if abs(s["mhz"] - mhz) < 0.05), None)
            if before:
                db = before["db"] + (db - before["db"]) * 0.2   # steadier digits
            found.append({"mhz": mhz, "width": width, "db": db, "top": (top - self.plateau) / UNITS_PER_DB})
        self.levels = found
        while len(self.labels) < len(found):
            label = pg.TextItem(anchor=(0.5, 1))
            self.spectrum.addItem(label)
            self.labels.append(label)
        for label, signal in zip(self.labels, found):
            label.setVisible(True)
            label.setText(f"{signal['db']:+.1f} dB", color=RED if signal["db"] > 0 else GREEN)
            label.setPos(signal["mhz"], min(signal["top"] + 0.3, 0.5))
        for label in self.labels[len(found):]:
            label.setVisible(False)

    # ---- the clicked signal ----

    def clicked(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        mhz = self.spectrum.getPlotItem().vb.mapSceneToView(event.scenePos()).x()
        hit = next((s for s in self.levels if abs(s["mhz"] - mhz) <= s["width"] / 2 + 0.03), None)
        if hit is None:
            return
        self.tracked = (hit["mhz"], hit["width"])
        self.history.clear()
        self.band.setRegion((hit["mhz"] - hit["width"] / 2, hit["mhz"] + hit["width"] / 2))
        self.band.setVisible(True)
        self.trend_title.setText(f"Level vs beacon at {hit['mhz']:.2f} MHz")

    def update_trend(self, values, index, now):
        if self.tracked is None:
            return
        mhz, width = self.tracked                             # a fixed band, so the signal is still followed when it drops
        core = np.sort(values[index(mhz - 0.35 * width):index(mhz + 0.35 * width) + 1])
        db = (float(core[int(len(core) * 0.75)]) - self.plateau) / UNITS_PER_DB
        self.history.append((now, db))
        while self.history[0][0] < now - HISTORY_S:
            self.history.popleft()
        ages = np.array([t - now for t, _ in self.history])
        levels = np.array([d for _, d in self.history])
        self.trend_curve.setData(ages, levels)
        middle, span = (levels.min() + levels.max()) / 2, max(3.0, (levels.max() - levels.min()) * 1.2)
        self.trend.setYRange(middle - span / 2, middle + span / 2, padding=0)   # at least 3 dB tall: noise does not fill it
        self.trend_value.setText(f"{db:+.1f} dB")
