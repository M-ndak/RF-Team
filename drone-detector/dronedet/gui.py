"""The desktop window (Qt). It only shows what session.py has worked out."""
import os
import sys
import threading
import time
import traceback
from collections import deque
import numpy as np
from PySide6 import QtCore, QtGui, QtWidgets as W
import pyqtgraph as pg
from . import __version__, ble, droneid, engine, live, native, pcradio, session
from .params import PRESETS, SPEC

Qt = QtCore.Qt
BG, PANEL, FIELD, LINE, INK, MUT = "#11161b", "#192027", "#222b34", "#303b46", "#e4eaee", "#93a1ad"
ACC, RED, AMB, OK = "#56b6c9", "#ff6b5e", "#f0b454", "#74cf9a"
COL = {"drone_control": RED, "drone_video": RED, "drone_wifi": RED, "drone_rc": RED, "drone_analog": RED, "drone_weak": "#ff9d6b", "drone_id": "#ff5ce1", "rc": AMB, "hopper?": AMB,
       "wifi": "#5aa9ff", "bluetooth": "#a3afc2"}
MONO = "Consolas" if os.name == "nt" else "DejaVu Sans Mono"
TICK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tick.svg").replace("\\", "/")
CSS = f"""
* {{ font-family: "Segoe UI", "DejaVu Sans", sans-serif; font-size: 13px; color: {INK}; }}
QMainWindow, QWidget#body {{ background: {BG}; }}
QWidget#side, QScrollArea, QScrollArea > QWidget > QWidget#side {{ background: {PANEL}; border: 0; }}
QLabel#mut, QCheckBox#mut {{ color: {MUT}; }} QLabel#h1 {{ font-size: 16px; font-weight: 600; }} QLabel#h2 {{ font-size: 14px; font-weight: 600; padding-top: 6px; }}
QLabel#err {{ color: {RED}; }}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QListWidget {{ background: {FIELD}; border: 1px solid {LINE}; border-radius: 4px; padding: 4px 6px; selection-background-color: {ACC}; selection-color: #06222a; }}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QListWidget:focus, QTableWidget:focus {{ border-color: {ACC}; }}
QComboBox QAbstractItemView {{ background: {FIELD}; selection-background-color: {ACC}; selection-color: #06222a; }}
QCheckBox::indicator, QRadioButton::indicator {{ width: 13px; height: 13px; border: 1px solid #66747f; background: {FIELD}; }} QCheckBox::indicator {{ border-radius: 3px; }} QRadioButton::indicator {{ border-radius: 7px; }}
QCheckBox::indicator:checked {{ background: {ACC}; border-color: {ACC}; image: url("{TICK}"); }} QRadioButton::indicator:checked {{ background: qradialgradient(cx:.5, cy:.5, radius:.5, fx:.5, fy:.5, stop:0 {ACC}, stop:.55 {ACC}, stop:.6 {FIELD}, stop:1 {FIELD}); border-color: {ACC}; }}
QCheckBox:focus, QRadioButton:focus {{ color: {ACC}; }} QCheckBox::indicator:disabled {{ background: {PANEL}; border-color: {LINE}; }}
QPushButton {{ background: {FIELD}; border: 1px solid {LINE}; border-radius: 4px; padding: 6px 12px; }} QPushButton:hover, QPushButton:focus {{ border-color: {ACC}; }}
QPushButton:disabled, QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled, QCheckBox:disabled {{ color: #5f6c78; }}
QPushButton#go {{ background: {ACC}; color: #06222a; border-color: {ACC}; font-weight: 600; }} QPushButton#go:disabled {{ background: {FIELD}; color: #5f6c78; border-color: {LINE}; }}
QPushButton:checked {{ background: {ACC}; color: #06222a; }}
QTabWidget::pane {{ border: 0; }} QTabBar::tab {{ background: transparent; color: {MUT}; padding: 8px 4px; margin-right: 20px; border-bottom: 2px solid transparent; }}
QTabBar::tab:selected {{ color: {INK}; border-color: {ACC}; }} QTabBar::tab:hover {{ color: {INK}; }}
QTableWidget {{ background: {PANEL}; alternate-background-color: #1c242c; border: 1px solid {LINE}; border-radius: 4px; gridline-color: transparent; selection-background-color: #2b4752; selection-color: {INK}; }}
QHeaderView::section {{ background: {PANEL}; color: {MUT}; border: 0; border-bottom: 1px solid {LINE}; padding: 5px 6px; }}
QTableCornerButton::section {{ background: {PANEL}; border: 0; }}
QFrame#ban {{ background: {PANEL}; border: 1px solid {LINE}; border-radius: 6px; }} QFrame#ban[s="al"] {{ background: #46191a; border-color: {RED}; }} QFrame#ban[s="po"] {{ background: #3a2d14; border-color: {AMB}; }}
QLabel#bt {{ font-size: 20px; font-weight: 600; }}
QFrame#card {{ background: {PANEL}; border: 1px solid {LINE}; border-radius: 6px; }} QLabel#num {{ font-size: 21px; font-weight: 600; }}
QToolButton {{ border: 0; padding: 4px 0; font-weight: 600; text-align: left; }} QToolButton:focus {{ color: {ACC}; }}
QProgressBar {{ background: {FIELD}; border: 0; border-radius: 3px; height: 6px; }} QProgressBar::chunk {{ background: {ACC}; border-radius: 3px; }}
QSplitter::handle {{ background: {LINE}; }} QToolTip {{ background: {FIELD}; color: {INK}; border: 1px solid {LINE}; padding: 4px; }}
QScrollBar:vertical {{ background: transparent; width: 10px; }} QScrollBar::handle:vertical {{ background: {LINE}; border-radius: 5px; min-height: 30px; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; }} QScrollBar::handle:horizontal {{ background: {LINE}; border-radius: 5px; min-width: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
"""
DARKMAP = [(10, 14, 26), (24, 52, 110), (20, 130, 140), (120, 200, 90), (250, 230, 80), (255, 255, 235)]
fmt = lambda v, d=1, unit="": "-" if v is None or v == "" else f"{v:.{d}f}{unit}"
pct = lambda v: "-" if v is None else f"{v * 100:.1f}%"
WIFI = {n: 2407e6 + 5e6 * n for n in range(1, 14)}


def label(t="", name="", wrap=False, tip=""):
    q = W.QLabel(t)
    q.setObjectName(name)
    q.setWordWrap(wrap)
    q.setToolTip(tip)
    return q


def row(*w, stretch=None):
    """widgets side by side"""
    b = W.QHBoxLayout()
    b.setContentsMargins(0, 0, 0, 0)
    b.setSpacing(6)
    for i, q in enumerate(w):
        if q is None:
            b.addStretch(1)
        elif isinstance(q, str):
            b.addWidget(label(q))
        else:
            b.addWidget(q, 1 if i == stretch else 0)
    return b


def box(layout):
    w = W.QWidget()
    w.setLayout(layout)
    layout.setContentsMargins(0, 0, 0, 0)
    return w


def spin(v, lo, hi, step=1, dec=0, suffix="", tip=""):
    q = W.QDoubleSpinBox() if dec else W.QSpinBox()
    if dec:
        q.setDecimals(dec)
    q.setRange(lo, hi)
    q.setSingleStep(step)
    q.setValue(v)
    q.setSuffix(suffix)
    q.setToolTip(tip)
    q.setKeyboardTracking(False)
    q.setButtonSymbols(W.QAbstractSpinBox.NoButtons)      # the arrow keys and the wheel still step it
    return q


def combo(items, tip=""):
    q = W.QComboBox()
    for i in items:
        q.addItem(*(i if isinstance(i, tuple) else (i,)))
    q.setToolTip(tip)
    return q


class Table(W.QTableWidget):
    """rows of text that can be refreshed many times a second without losing the selection or the scroll position"""

    def __init__(self, heads, stretch=None, height=None):
        super().__init__(0, len(heads))
        self.setHorizontalHeaderLabels(heads)
        self.verticalHeader().hide()
        self.setAlternatingRowColors(True)
        self.setShowGrid(False)
        self.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        self.setSelectionMode(W.QAbstractItemView.SingleSelection)
        self.verticalHeader().setDefaultSectionSize(26)
        self.horizontalHeader().setDefaultAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self.horizontalHeader().setHighlightSections(False)
        self.setHorizontalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        if stretch is not None:
            self.horizontalHeader().setSectionResizeMode(stretch, W.QHeaderView.Stretch)
        if height:
            self.setMinimumHeight(height)
        self.keys, self.wide = [], {}

    def fill(self, rows, keys=None):
        """rows: lists of cells; a cell is text or (text, colour)"""
        self.setUpdatesEnabled(False)
        k = self.selected()
        self.blockSignals(True)
        if self.rowCount() != len(rows):
            self.setRowCount(len(rows))
        self.keys = list(keys) if keys else list(range(len(rows)))
        for i, r in enumerate(rows):
            for j, c in enumerate(r):
                t, col = c if isinstance(c, tuple) else (c, INK)
                t = "" if t is None else str(t)
                q = self.item(i, j)
                if q is None:
                    q = W.QTableWidgetItem()
                    self.setItem(i, j, q)
                if q.text() != t:
                    q.setText(t)
                    q.setToolTip(t if len(t) > 18 else "")
                    if len(t) > self.wide.get(j, 0):
                        self.wide[j] = len(t)
                        if self.horizontalHeader().sectionResizeMode(j) != W.QHeaderView.Stretch:
                            self.setColumnWidth(j, min(360, max(self.fontMetrics().horizontalAdvance(t) + 22, self.columnWidth(j))))
                if q.data(Qt.UserRole) != col:
                    q.setData(Qt.UserRole, col)
                    q.setForeground(QtGui.QColor(col))
        if k in self.keys and k is not None:
            self.selectRow(self.keys.index(k))
        self.blockSignals(False)
        self.setUpdatesEnabled(True)

    def selected(self):
        r = self.currentRow()
        return self.keys[r] if 0 <= r < len(self.keys) and self.selectedItems() else None

    def fit_heads(self):
        for j in range(self.columnCount()):
            t = self.horizontalHeaderItem(j).text()
            self.setColumnWidth(j, max(self.columnWidth(j) if self.wide else 0, self.fontMetrics().horizontalAdvance(t) + 24))
        return self


class Fold(W.QWidget):
    """a heading that opens and closes what is under it"""

    def __init__(self, title, is_open=False):
        super().__init__()
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(2)
        self.b = W.QToolButton(text=title, checkable=True, checked=is_open)
        self.b.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.b.toggled.connect(self.show_)
        self.w = W.QWidget()
        self.v = W.QVBoxLayout(self.w)
        self.v.setContentsMargins(2, 0, 2, 8)
        v.addWidget(self.b)
        v.addWidget(self.w)
        self.show_(is_open)

    def show_(self, on):
        self.b.setArrowType(Qt.DownArrow if on else Qt.RightArrow)
        self.w.setVisible(on)


class Job(QtCore.QObject):
    """runs something slow away from the window, then calls back in the window's thread"""
    done = QtCore.Signal(object, object)

    def __init__(self, parent, fn, then):
        super().__init__(parent)
        self.done.connect(lambda r, e: (then(r, e), self.deleteLater()))
        threading.Thread(target=self.work, args=(fn,), daemon=True).start()

    def work(self, fn):
        try:
            r, e = fn(), None
        except Exception as x:
            if not isinstance(x, (live.LiveError, ValueError)):
                traceback.print_exc()
            r, e = None, x
        try:
            self.done.emit(r, e)
        except RuntimeError:                              # the window was closed meanwhile
            pass


def plot(**k):
    p = pg.PlotWidget(background=PANEL, **k)
    p.getPlotItem().setMenuEnabled(False)
    p.hideButtons()
    for a in ("left", "bottom"):
        q = p.getAxis(a)
        q.setPen(LINE)
        q.setTextPen(MUT)
    return p


def colours(name="Drone detector"):
    if name == "Drone detector":
        return pg.ColorMap(np.linspace(0, 1, len(DARKMAP)), np.array(DARKMAP, np.ubyte)).getLookupTable(0, 1, 256)
    if name == "Grey":
        return np.repeat(np.arange(256, dtype=np.ubyte)[:, None], 3, 1)
    return pg.colormap.get(name.lower()).getLookupTable(0, 1, 256)


# ------------------------------------------------------------------ RF spectrum and waterfall
class Store:
    """the last ROWS lines of one view, newest first"""
    ROWS = 300

    def __init__(self, f, dt):
        self.f, self.dt = f, dt                           # Hz of every column, seconds per line
        self.d = {k: np.full((self.ROWS, len(f)), np.nan, np.float32) for k in ("peak", "avg")}
        self.n, self.hold, self.marks = 0, np.full(len(f), -np.inf, np.float32), deque(maxlen=1500)

    def push(self, avg, top):
        """several lines, oldest first"""
        k = min(len(avg), self.ROWS)
        for n, v in (("avg", avg), ("peak", top)):
            d = self.d[n]
            d[k:] = d[:-k].copy() if k < self.ROWS else d[k:]
            d[:k] = v[-k:][::-1]
        self.n += len(avg)
        self.hold = np.fmax(self.hold, np.nanmax(top, 0) if np.isfinite(top).any() else self.hold)


class SpectrumTab(W.QWidget):
    def __init__(self):
        super().__init__()
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 8, 0, 0)
        self.view = combo([], "The whole band, or one receiver channel in more detail")
        self.level = combo([("Peak", "peak"), ("Average", "avg")], "Peak shows short bursts. Average shows steady power")
        self.cmap = combo(["Drone detector", "Viridis", "Inferno", "Turbo", "Grey"], "Waterfall colours")
        self.hold = W.QCheckBox("Max hold", checked=True)
        self.mean = W.QCheckBox("Average", checked=True)
        self.dets = W.QCheckBox("Detections", checked=True)
        self.chan = combo(["Wi-Fi channels", "Bluetooth advertising", "DJI DroneID", "No markers"], "Lines on both plots")
        self.lo, self.hi = spin(-100, -200, 50, 5, 0, " dB"), spin(-30, -200, 80, 5, 0, " dB")
        self.auto = W.QCheckBox("Auto", checked=True)
        self.auto.setToolTip("Set the colour range from the signal")
        self.freeze = W.QPushButton("Freeze", checkable=True)
        clr = W.QPushButton("Clear hold")
        v.addLayout(row(self.view, self.level, self.hold, self.mean, self.dets, self.chan, None, self.freeze, clr))
        v.addLayout(row(self.cmap, label("from"), self.lo, label("to"), self.hi, self.auto, None))
        self.read = label("", "mut")
        self.g = pg.GraphicsLayoutWidget()
        self.g.setBackground(PANEL)
        self.p1 = self.g.addPlot(row=0, col=0)
        self.p2 = self.g.addPlot(row=1, col=0)
        self.g.ci.layout.setRowStretchFactor(0, 2)
        self.g.ci.layout.setRowStretchFactor(1, 3)
        for p in (self.p1, self.p2):
            p.setMenuEnabled(False)
            p.hideButtons()
            for a in ("left", "bottom"):
                p.getAxis(a).setPen(LINE)
                p.getAxis(a).setTextPen(MUT)
            p.getAxis("left").setWidth(56)
        self.p1.setLabel("left", "Level", "", **{"color": MUT})
        self.p1.showGrid(x=True, y=True, alpha=.18)
        self.p1.getAxis("bottom").setStyle(showValues=False)
        self.p2.setLabel("left", "Seconds ago", **{"color": MUT})
        self.p2.setLabel("bottom", "Frequency (MHz)", **{"color": MUT})
        self.p2.setXLink(self.p1)
        self.p2.invertY(True)
        self.p2.getViewBox().setBackgroundColor("#0a0e1a")
        self.leg = self.p1.addLegend(offset=(-8, 6), labelTextColor=MUT, brush=pg.mkBrush(PANEL), pen=pg.mkPen(LINE))
        self.c_hold = self.p1.plot(pen=pg.mkPen(AMB, width=1), name="Max hold")
        self.c_mean = self.p1.plot(pen=pg.mkPen(OK, width=1), name="Average")
        self.c_now = self.p1.plot(pen=pg.mkPen(INK, width=1), name="Now")
        self.img = pg.ImageItem()
        self.p2.addItem(self.img)
        self.dots = pg.ScatterPlotItem(pxMode=True)
        self.p2.addItem(self.dots)
        self.cross = [pg.InfiniteLine(angle=90, pen=pg.mkPen(ACC, style=Qt.DashLine)) for _ in range(2)]
        for p, c in zip((self.p1, self.p2), self.cross):
            c.hide()
            p.addItem(c, ignoreBounds=True)
        self.lines = []
        v.addWidget(self.g, 1)
        self.key = label("", "mut")
        self.key.setText("Marks on the waterfall: " + "  ".join(f"<span style='color:{c}'>\u25a0</span> {t}" for t, c in
                         (("drone link", RED), ("DroneID", COL["drone_id"]), ("weak drone match", COL["drone_weak"]), ("Wi-Fi", COL["wifi"]), ("Bluetooth", COL["bluetooth"]), ("unknown hopper", AMB))))
        v.addLayout(row(self.key, None, self.read))
        self.view.currentIndexChanged.connect(self.reframe)
        self.chan.currentIndexChanged.connect(self.markers)
        self.cmap.currentTextChanged.connect(lambda t: (self.img.setLookupTable(colours(t)), self.draw(True)))
        for q in (self.level, self.hold, self.mean, self.dets, self.auto):
            (q.currentIndexChanged if isinstance(q, W.QComboBox) else q.toggled).connect(lambda *_: self.draw(True))
        for q in (self.lo, self.hi):
            q.valueChanged.connect(lambda *_: self.draw(True))
            q.editingFinished.connect(lambda: self.auto.setChecked(False))
        clr.clicked.connect(self.clear_hold)
        self.freeze.toggled.connect(lambda on: self.freeze.setText("Frozen" if on else "Freeze"))
        self.proxy = pg.SignalProxy(self.g.scene().sigMouseMoved, rateLimit=30, slot=self.mouse)
        self.img.setLookupTable(colours())
        self.stores, self.info, self.dirty = {}, None, False

    def begin(self, info):
        """a new run: what will be received"""
        self.info, self.stores = info, {}
        fs, half, plan = info["fs"], info["half"], info["plan"]
        a = np.fft.fftshift(np.fft.fftfreq(engine.BINS, 1 / fs))
        a = a[np.abs(a) <= half + fs / engine.BINS]
        self.bins = a
        if len(plan) > 1:
            n = 2048
            f = np.linspace(info["lo"], info["hi"], n)
            near = np.argmin(np.abs(f[:, None] - np.array(plan)[None]), 1)
            self.part = {}
            for i, c in enumerate(plan):                  # every column belongs to the channel whose centre is nearest
                ix = np.flatnonzero((near == i) & (np.abs(f - c) <= half))
                self.part[c] = (ix, np.clip(np.searchsorted(a, f[ix] - c), 0, len(a) - 1))
            self.stores["band"] = Store(f, info["dwell"] * len(plan))
            self.cur = [np.full(n, np.nan, np.float32) for _ in range(2)]
            self.count, self.pend = 0, []
        for c in plan:
            self.stores[c] = Store(c + a, 5e-3)
        self.view.blockSignals(True)
        self.view.clear()
        if len(plan) > 1:
            self.view.addItem(f"Whole band, {info['lo'] / 1e6:.0f} to {info['hi'] / 1e6:.0f} MHz", "band")
        for c in plan:
            self.view.addItem(f"Channel at {c / 1e6:.1f} MHz", c)
        self.view.blockSignals(False)
        self.reframe()

    def add(self, b):
        if not b.get("spec") or self.freeze.isChecked() or b["fc"] not in self.stores:
            return
        avg, top = b["spec"]
        if avg.shape[1] != len(self.bins):
            return
        if b["gain"] is not None:                         # levels stay comparable when the gain changes
            avg, top = avg - b["gain"], top - b["gain"]
        s = self.stores[b["fc"]]
        n0, dt = s.n, (b["t1"] - b["t0"]) / len(avg)
        s.dt = dt
        s.push(avg, top)
        for t, f, k, bw in b["marks"]:
            s.marks.append((n0 + (t - b["t0"]) / dt, b["fc"] / 1e6 + f, k))
        w = self.stores.get("band")
        if w:
            ix, src = self.part[b["fc"]]
            self.cur[0][ix], self.cur[1][ix] = avg.mean(0)[src], top.max(0)[src]
            self.pend += [(b["fc"] / 1e6 + f, k) for t, f, k, bw in b["marks"]]
            self.count += not b.get("extra")
            if not b.get("extra") and self.count % len(self.info["plan"]) == 0:  # one line for each pass over the plan
                w.marks.extend((w.n + .5, f, k) for f, k in dict.fromkeys((round(f, 1), k) for f, k in self.pend))
                w.push(self.cur[0][None], self.cur[1][None])
                self.pend = []
        self.dirty = True

    def store(self):
        return self.stores.get(self.view.currentData())

    def reframe(self, *_):
        s = self.store()
        if s is None:
            return
        self.p1.setXRange(s.f[0] / 1e6, s.f[-1] / 1e6, padding=0)
        self.p2.setYRange(0, s.dt * s.ROWS, padding=0)
        self.p2.setLimits(yMin=0, yMax=s.dt * s.ROWS)
        self.markers()
        self.draw(True)

    def markers(self, *_):
        for p, q in self.lines:
            p.removeItem(q)
        self.lines, s = [], self.store()
        if s is None:
            return
        m = self.chan.currentText()
        at = [(f, str(n)) for n, f in WIFI.items()] if m.startswith("Wi-Fi") else [(f, str(c)) for f, c in ble.ADV.items()] if m.startswith("Blue") else \
            [(f, f"{f / 1e6:g}") for f in droneid.CHANNELS if f < 2.6e9] if m.startswith("DJI") else []
        for f, t in at:
            if s.f[0] <= f <= s.f[-1]:
                for p in (self.p1, self.p2):
                    q = pg.InfiniteLine(f / 1e6, 90, pen=pg.mkPen((230, 240, 245, 70)), label=t if p is self.p1 else None, labelOpts={"position": .04, "color": MUT})
                    p.addItem(q, ignoreBounds=True)
                    self.lines.append((p, q))

    def clear_hold(self):
        for s in self.stores.values():
            s.hold[:] = -np.inf
        self.draw(True)

    def draw(self, force=False):
        s = self.store()
        if s is None or not (self.dirty or force) or not self.isVisible():
            return
        self.dirty = False
        d = s.d[self.level.currentData()]
        x, ok = s.f / 1e6, np.isfinite(d)
        if not ok[0].any() and not ok.any():
            self.img.clear()
            return
        for c, y, on in ((self.c_now, d[0], True), (self.c_mean, None, self.mean.isChecked()), (self.c_hold, s.hold, self.hold.isChecked())):
            c.setVisible(on)
            if on:
                if y is None:
                    k = min(max(s.n, 1), 60)
                    with np.errstate(all="ignore"):
                        y = 10 * np.log10(np.nan_to_num(10 ** (s.d["avg"][:k] / 10), nan=0.).sum(0) / np.maximum(np.isfinite(s.d["avg"][:k]).sum(0), 1) + 1e-20)
                    y[~np.isfinite(s.d["avg"][:k]).any(0)] = np.nan
                c.setData(x, np.where(np.isfinite(y), y, np.nan).astype(float), connect="finite")
        if self.auto.isChecked():
            z = d[:60][ok[:60]]
            if len(z):
                a, b = np.percentile(z, [5, 99.8])
                b = max(b, a + 25)
                for q, v in ((self.lo, a - 3), (self.hi, b + 3)):
                    if abs(q.value() - v) > 2.5:
                        q.blockSignals(True)
                        q.setValue(int(round(v)))
                        q.blockSignals(False)
        lo, hi = self.lo.value(), max(self.hi.value(), self.lo.value() + 1)
        top = np.nanmax(np.where(np.isfinite(s.hold), s.hold, np.nan)) if self.hold.isChecked() and np.isfinite(s.hold).any() else hi
        bottom = np.nanpercentile(s.d["avg"][0], 5) if np.isfinite(s.d["avg"][0]).any() else lo
        self.p1.setYRange(float(min(lo, bottom)) - 4, float(max(hi, top)) + 4, padding=0)
        self.img.setImage(np.nan_to_num(d, nan=-400.).T, autoLevels=False, levels=(lo, hi))
        self.img.setRect(QtCore.QRectF(x[0], 0, x[-1] - x[0], s.dt * s.ROWS))
        pts = []
        if self.dets.isChecked():
            for n, f, k in s.marks:
                y = (s.n - n) * s.dt
                if 0 <= y <= s.dt * s.ROWS and k in COL:
                    drone = k.startswith("drone")
                    pts.append({"pos": (f, y), "size": 11 if drone else 3, "symbol": "s", "pen": pg.mkPen(COL[k], width=2) if drone else None, "brush": None if drone else pg.mkBrush(COL[k])})
        self.dots.setData(pts)

    def mouse(self, e):
        s = self.store()
        if s is None:
            return
        for p in (self.p1, self.p2):
            if p.sceneBoundingRect().contains(e[0]):
                q = p.getViewBox().mapSceneToView(e[0])
                f = q.x()
                if not s.f[0] <= f * 1e6 <= s.f[-1]:
                    break
                j = int(np.argmin(np.abs(s.f / 1e6 - f)))
                i = min(int(max(q.y(), 0) / s.dt), s.ROWS - 1) if p is self.p2 else 0
                z = s.d[self.level.currentData()][i, j]
                c = min(WIFI, key=lambda n: abs(WIFI[n] - f * 1e6))
                self.read.setText(f"{f:.2f} MHz" + (f", Wi-Fi channel {c}" if abs(WIFI[c] - f * 1e6) < 11e6 else "") + (f", {z:.0f} dB" if np.isfinite(z) else "") + (f", {q.y():.2f} s ago" if p is self.p2 else ""))
                for c_ in self.cross:
                    c_.setPos(f)
                    c_.show()
                return
        self.read.setText("")
        for c_ in self.cross:
            c_.hide()


# ------------------------------------------------------------------ Monitor
class Timeline(W.QWidget):
    """two seconds of signal from left to right with a box round everything recognised"""
    SPAN, COLS, ROWS = 2., 1000, 320

    def __init__(self):
        super().__init__()
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        self.p = plot()
        self.p.getPlotItem().getViewBox().setBackgroundColor("#0a0e1a")
        self.p.setLabel("left", "MHz", **{"color": MUT})
        self.p.setMouseEnabled(False, False)
        self.p.setMinimumHeight(240)
        self.img = pg.ImageItem()
        self.img.setLookupTable(colours())
        self.box = pg.PlotCurveItem(connect="finite")
        self.p.addItem(self.img)
        self.shapes = {c: pg.PlotCurveItem(pen=pg.mkPen(c, width=2 if c in (RED, COL["drone_id"]) else 1), connect="finite") for c in dict.fromkeys(COL.values())}
        for q in self.shapes.values():
            self.p.addItem(q)
        v.addWidget(self.p)
        self.begin({"lo": 2.4e9, "hi": 2.484e9, "half": 9e6, "plan": [2.437e9], "live": False, "start": 0})

    def begin(self, info):
        self.info, self.page, self.k, self.ref, self.d = info, None, 0, {}, np.zeros((self.COLS, self.ROWS), np.ubyte)
        self.pts = {c: [] for c in self.shapes}
        self.p.setYRange(info["lo"] / 1e6, info["hi"] / 1e6, padding=0)
        self.p.setXRange(0, self.SPAN, padding=0)
        self.dirty = True

    def add(self, b):
        n = self.info
        sweep = n.get("sweep") if n["live"] and len(n["plan"]) > 1 else None
        if sweep:                                         # all snapshots of one pass over the plan share the same stretch of time
            t0 = max(0, self.k - (1 if b.get("extra") else 0)) // len(n["plan"]) * sweep
            t1 = t0 + sweep
        else:
            t0 = b["t0"] - n.get("start", 0)
            t1 = b["t1"] - n.get("start", 0)
        self.k += not b.get("extra")
        page = int(t0 / self.SPAN + 1e-6)
        if page != self.page:
            self.page, self.d[:] = page, 0
            self.pts = {c: [] for c in self.shapes}
            self.p.getAxis("bottom").setTickSpacing(.5, .1)
            self.p.setLabel("bottom", f"Seconds of signal, from {page * self.SPAN + n.get('start', 0):.0f} s", **{"color": MUT})
        t0, t1 = t0 - page * self.SPAN, t1 - page * self.SPAN
        if b["img"] is not None:
            im = b["img"]
            lo = self.ref.setdefault(b["fc"], float(np.percentile(im, 5)))
            if n.get("live"):                             # the gain may have changed since
                lo = float(np.percentile(im, 5))
            u = np.clip((im - lo + 2) * 4.6, 1, 255).astype(np.ubyte)
            a, z = int(t0 / self.SPAN * self.COLS), min(self.COLS, max(int(t0 / self.SPAN * self.COLS) + 1, int(round(t1 / self.SPAN * self.COLS))))
            Y = lambda f: (f - n["lo"]) / (n["hi"] - n["lo"]) * self.ROWS
            p, q = max(0, int(round(Y(b["fc"] - n["half"])))), min(self.ROWS, int(round(Y(b["fc"] + n["half"]))))
            if z > a and q > p:
                ci = (np.arange(z - a) * im.shape[0] / (z - a)).astype(int)
                ri = (np.arange(q - p) * im.shape[1] / (q - p)).astype(int)
                self.d[a:z, p:q] = u[np.ix_(ci, ri)]
        s = max(b["t1"] - b["t0"], 1e-9)
        tick = (n["hi"] - n["lo"]) / 1e6
        for t, f, k, w in b["marks"]:
            if k not in COL:
                continue
            x, y = t0 + (t - b["t0"]) / s * (t1 - t0), b["fc"] / 1e6 + f
            big = k.startswith("drone") or k == "hopper?"
            dx, dy = (.007, max(w, tick * .02) / 2) if big else (.001, tick * .003)
            self.pts[COL[k]] += [(x - dx, y - dy), (x + dx, y - dy), (x + dx, y + dy), (x - dx, y + dy), (x - dx, y - dy), (np.nan, np.nan)]
        self.dirty = True

    def draw(self):
        if not self.dirty:
            return
        self.dirty = False
        self.img.setImage(self.d, autoLevels=False, levels=(0, 255))
        self.img.setRect(QtCore.QRectF(0, self.info["lo"] / 1e6, self.SPAN, (self.info["hi"] - self.info["lo"]) / 1e6))
        for c, q in self.shapes.items():
            a = np.array(self.pts[c]) if self.pts[c] else np.zeros((0, 2))
            q.setData(a[:, 0], a[:, 1])


class Card(W.QFrame):
    def __init__(self, title):
        super().__init__()
        self.setObjectName("card")
        v = W.QVBoxLayout(self)
        v.setContentsMargins(12, 8, 12, 8)
        v.setSpacing(0)
        self.t, self.n, self.s = label(title, "mut"), label("-", "num"), label("", "mut")
        for q in (self.t, self.n, self.s):
            v.addWidget(q)

    def set(self, n, s=None):
        self.n.setText(n)
        if s is not None:
            self.s.setText(s)


class MonitorTab(W.QWidget):
    def __init__(self, params):
        super().__init__()
        self.P, self.sess = params, {}
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 8, 0, 0)
        self.k = [Card("Accuracy, this recording"), Card("Accuracy, this session"), Card("Evidence now")]
        h = W.QHBoxLayout()
        h.setSpacing(8)
        for q in self.k:
            h.addWidget(q, 1)
        v.addLayout(h)
        sp = W.QSplitter(Qt.Vertical)
        self.tl = Timeline()
        self.ev = plot()
        self.ev.setMouseEnabled(False, False)
        self.ev.setMinimumHeight(90)
        self.ev.setLabel("left", "Evidence", **{"color": MUT})
        self.ev.getAxis("bottom").setStyle(showValues=False)
        self.ev.setToolTip("Evidence in each decision window. The dashed line is the alarm level. Red bars raised an alarm")
        self.bars = pg.BarGraphItem(x=[], height=[], width=.8)
        self.th = pg.InfiniteLine(angle=0, pen=pg.mkPen(INK, style=Qt.DashLine))
        self.ev.addItem(self.bars)
        self.ev.addItem(self.th)
        for a in ("left",):
            self.tl.p.getAxis(a).setWidth(56)
            self.ev.getAxis(a).setWidth(56)
        sp.addWidget(self.tl)
        sp.addWidget(self.ev)
        lo = W.QTabWidget()
        self.cand = Table(["Verdict", "What", "Why", "Bursts", "Match", "SNR", "Length", "Width", "Evidence", "Channels (MHz)"], None, 120).fit_heads()
        self.cand.setColumnWidth(1, 260)
        self.cand.horizontalHeader().setStretchLastSection(True)
        self.log = Table(["Time", "Source", "At", "Event", "Evidence", "What"], 5).fit_heads()
        lo.addTab(self.cand, "Signals")
        lo.addTab(self.log, "Alarm log")
        sp.addWidget(lo)
        sp.setSizes([330, 100, 230])
        v.addWidget(sp, 1)

    def update_(self, s):
        P, info, wins = self.P(), s["info"], s["windows"]
        t = info.get("truth")
        w = wins[(1 if len(wins) < 1.5 * P["confirm_m"] and (info.get("duration") or 0) < .6 else P["confirm_m"]) - 1:]
        if t is None:
            self.k[0].set("-", "say what is really there to score it" if info.get("live") else "the file name does not say what it holds")
        else:
            ok = sum(x["alarm"] == bool(t) for x in w)
            self.k[0].set(f"{ok / len(w) * 100:.1f}%" if w else "...", f"{ok} of {len(w)} decisions correct" if w else "waiting for the first decision")
            if w:
                self.sess["live" if info.get("live") else info["id"]] = (ok, len(w))
        a, b = (sum(q[i] for q in self.sess.values()) for i in (0, 1))
        self.k[1].set(f"{a / b * 100:.1f}%" if b else "-", f"{a} of {b} decisions, {len(self.sess)} recording{'s' if len(self.sess) != 1 else ''}" if b else "all recordings played")
        self.k[2].set(fmt(wins[-1]["score"], 0) if wins else "-", f"alarm level {P['alarm_min_score']:g}")
        v = wins[-200:]
        n = max(10, len(v))
        self.bars.setOpts(x=np.arange(len(v)) + .5, height=np.log1p([max(q["score"], 0) for q in v]) + .03, width=.8, brushes=[RED if q["alarm"] else "#5b6a78" for q in v], pen=pg.mkPen((0, 0, 0, 0)))
        self.th.setPos(float(np.log1p(P["alarm_min_score"])))
        self.ev.setXRange(0, n, padding=0)
        top = float(np.log1p(max([q["score"] for q in v] + [2 * P["alarm_min_score"], 1])))
        self.ev.setYRange(0, top * 1.05, padding=0)
        self.ev.getAxis("left").setTicks([[(float(np.log1p(q)), str(q)) for q in (0, 5, 20, 100, 500) if np.log1p(q) <= top]])
        c = {"DRONE": RED, "possible": AMB}
        self.cand.fill([[(q["verdict"].capitalize() if q["verdict"] != "DRONE" else "DRONE", c.get(q["verdict"], MUT)), q["label"], q["why"], q["bursts"], fmt(q["rho"] or None, 2), fmt(q["snr"] or None, 0, " dB"),
                         fmt(q["us"] or None, 0, " \u00b5s"), fmt(q["bw"] or None, 1, " MHz"), q["score"] or "-", ", ".join(map(str, q["freqs"])) + (f" +{q['nfreq'] - 8}" if q["nfreq"] > 8 else "")] for q in s["candidates"]],
                       [q["key"] for q in s["candidates"]])
        self.log.fill([[e["time"], e["source"], "-" if e["at"] is None else f"{e['at']:.1f} s", ("Alarm", RED) if e["event"] == "alarm" else ("Also heard", AMB) if e["event"] == "also heard" else "Cleared", fmt(e["score"], 0), e["what"]] for e in s["events"]])


# ------------------------------------------------------------------ Decoded IDs
KINDS = [("droneid", "DJI DroneID"), ("remoteid", "Remote ID"), ("mac", "Drone MAC address"), ("rc", "Hobby remote")]
own = lambda e: e["class"] not in ("Wi-Fi", "BLE", "Remote control")          # an identity the drone itself broadcasts, with flight data
ago = lambda t: "now" if t < 2 else f"{t:.0f} s ago" if t < 90 else f"{t / 60:.0f} min ago"
pos = lambda e, a: f"{e[a + 'lat']:.6f}, {e[a + 'lon']:.6f}" if e.get(a + "lat") is not None and e.get(a + "lon") is not None else "-"
deg = lambda v: "-" if v is None else f"{v:.0f}\u00b0 {('N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW')[int((v + 22.5) // 45) % 8]}"


class TrackPlot(W.QWidget):
    """path of the drone in metres from its pilot, or from where it was first heard"""

    def __init__(self):
        super().__init__()
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        self.p = plot()
        self.p.setAspectLocked(True)
        self.p.showGrid(x=True, y=True, alpha=.18)
        self.p.setLabel("bottom", "East (m)", **{"color": MUT})
        self.p.setLabel("left", "North (m)", **{"color": MUT})
        self.path = self.p.plot(pen=pg.mkPen(ACC, width=2))
        self.now = pg.ArrowItem(angle=90, headLen=22, tipAngle=40, brush=RED, pen=None)
        self.pilot = pg.ScatterPlotItem(symbol="o", size=12, brush=AMB, pen=None)
        self.home = pg.ScatterPlotItem(symbol="t1", size=12, brush=OK, pen=None)
        self.names = [pg.TextItem(t, color=c, anchor=(0, 1.2)) for t, c in (("drone", RED), ("pilot", AMB), ("home", OK))]
        for q in (self.pilot, self.home, self.now, *self.names):
            self.p.addItem(q)
        v.addWidget(self.p)
        self.show_(None)

    def show_(self, e):
        tr = [q for q in (e or {}).get("track", [])]
        for q in (self.now, self.pilot, self.home, *self.names):
            q.setVisible(False)
        if not tr:
            self.path.setData([], [])
            return
        la0, lo0 = (e["pilot_lat"], e["pilot_lon"]) if e.get("pilot_lat") is not None else tr[0][1:3]
        xy = lambda la, lo: ((lo - lo0) * 111320 * np.cos(np.radians(la0)), (la - la0) * 110540)
        q = np.array([xy(a, o) for _, a, o, _ in tr])
        self.path.setData(q[:, 0], q[:, 1])
        h = e.get("heading") if e.get("heading") is not None else e.get("course")
        self.now.setPos(*q[-1])
        self.now.setStyle(angle=90 + (h or 0))
        self.now.setVisible(True)
        allp = [q]
        for item, name, a, at in ((None, self.names[0], None, q[-1]), (self.pilot, self.names[1], "pilot_", None), (self.home, self.names[2], "home_", None)):
            if a:
                if e.get(a + "lat") is None:
                    continue
                at = np.array(xy(e[a + "lat"], e[a + "lon"]))
                item.setData([at[0]], [at[1]])
                item.setVisible(True)
                allp.append(at[None])
            name.setPos(*at)
            name.setVisible(True)
        z = np.concatenate(allp)
        c, r = (z.max(0) + z.min(0)) / 2, max(float(np.ptp(z, axis=0).max()) * .65, 15.)
        self.p.setRange(xRange=(c[0] - r, c[0] + r), yRange=(c[1] - r, c[1] + r), padding=0)


class IdsTab(W.QWidget):
    HEAD = ["Type", "Serial number or ID", "Model", "State", "Latitude", "Longitude", "Altitude", "Height", "Heading", "Moving towards", "Speed", "Climb", "Pilot at", "Home point", "GPS time", "Frames", "Last heard"]
    FORM = [("Type", "class"), ("Serial number", "serial"), ("Model", "model"), ("State", "state"), ("Drone position", "@"), ("Altitude above sea level", "altitude_m"), ("Height above take-off", "height_m"),
            ("Heading (where the nose points)", "heading"), ("Moving towards", "course"), ("Ground speed", "speed_ms"), ("Speed north, east", "#"), ("Climb rate", "v_up"), ("Pitch, roll", "%"), ("Pilot position", "@pilot_"),
            ("Home point", "@home_"), ("GPS time", "gps_time"), ("Operator ID", "operator_id"), ("Description", "description"), ("Received by", "via"), ("Note", "note")]

    def __init__(self):
        super().__init__()
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 8, 0, 0)
        self.now = label("Now playing: nothing yet", "mut")
        self.csv = W.QPushButton("Export positions")
        self.csv.clicked.connect(self.export)
        v.addLayout(row(self.now, None, self.csv))
        h = W.QHBoxLayout()
        h.setSpacing(8)
        self.cards = {}
        for k, n in KINDS:
            self.cards[k] = Card(n)
            h.addWidget(self.cards[k], 1)
        v.addLayout(h)
        sp = W.QSplitter(Qt.Vertical)
        self.t = Table(self.HEAD, None, 90).fit_heads()
        self.t.itemSelectionChanged.connect(self.detail)
        sp.addWidget(self.t)
        mid = W.QSplitter(Qt.Horizontal)
        f = W.QWidget()
        g = W.QGridLayout(f)
        g.setContentsMargins(12, 8, 12, 8)
        g.setVerticalSpacing(3)
        g.setColumnStretch(1, 1)
        self.v = {}
        for i, (n, k) in enumerate(self.FORM):
            g.addWidget(label(n, "mut"), i, 0, Qt.AlignTop)
            q = label("-", wrap=True)
            q.setTextInteractionFlags(Qt.TextSelectableByMouse)
            g.addWidget(q, i, 1)
            self.v[k] = q
        g.setRowStretch(len(self.FORM), 1)
        sc = W.QScrollArea(widgetResizable=True)
        f.setObjectName("side")
        sc.setWidget(f)
        mid.addWidget(sc)
        self.map = TrackPlot()
        mid.addWidget(self.map)
        mid.setSizes([420, 420])
        sp.addWidget(mid)
        low = W.QWidget()
        lv = W.QVBoxLayout(low)
        lv.setContentsMargins(0, 0, 0, 0)
        self.only = W.QCheckBox("Only drone-related", checked=True)
        self.only.toggled.connect(lambda *_: self.others())
        self.mine = W.QPushButton("This is my own device")
        self.mine.setToolTip("Adds the selected address to known_devices.txt. It is still listed, but its address raises no alarm")
        self.mine.clicked.connect(self.add_known)
        self.cnt = label("", "mut")
        lv.addLayout(row(label("Addresses and remotes", "h2"), self.only, self.cnt, None, self.mine))
        self.o = Table(["Type", "Address or ID", "Name or maker", "Frames", "Last heard", "Details"], 5, 90).fit_heads()
        lv.addWidget(self.o)
        sp.addWidget(low)
        sp.setSizes([130, 330, 190])
        v.addWidget(sp, 1)
        self.known, self.live, self.map_of = {}, False, None

    def update_(self, s):
        info, d = s["info"], s.get("dec")
        self.known, self.live = s["known"], bool(info.get("live"))
        what = ("no Pluto, other radios only" if info.get("nopluto") else "simulated Pluto" if info.get("sim") else "live Pluto") if self.live else os.path.basename(str(info.get("id") or "").replace("\\", "/")) or "nothing yet"
        self.now.setText(f"Now playing: {what}" + (f", {info['drone']}" if info.get("truth") == 1 and not self.live else ""))
        for k, c in self.cards.items():
            n = [e for e in self.known.values() if (e["class"] == "DroneID" if k == "droneid" else e["class"] == "Remote control" if k == "rc" else own(e) and e["class"] != "DroneID" if k == "remoteid"
                 else e["class"] in ("Wi-Fi", "BLE") and e.get("vendor"))]
            one = next((e.get("serial") or e.get("model") or e.get("rc") or e.get("vendor") or "" for e in n), "")
            c.set(str(len(n)) if n else "None", one if n else ("listening" if s["state"] == "playing" else "") if self.live or not (info.get("expect") or {}).get(k) else "")
            c.setToolTip((info.get("expect") or {}).get(k, ""))
        k = sorted((k for k, e in self.known.items() if own(e)), key=lambda k: (self.known[k].get("lat") is None, -self.known[k]["n"]))
        self.t.fill([self.line(self.known[q]) for q in k], k)
        if k and self.t.selected() is None:
            self.t.selectRow(0)
        self.others()
        self.detail()

    def heard(self, e):
        return ago(time.time() - e["wall"]) if self.live else f"at {e['last']:.2f} s"

    def line(self, e):
        c = MUT if e.get("encrypted") else INK
        q = lambda a: f"{e[a]:.6f}" if e.get(a) is not None else "-"
        return [(e["class"], COL["drone_id"] if e["class"] == "DroneID" else RED), (e.get("serial") or ("encrypted" + (f", session {e['session']}" if e.get("session") else "") if e.get("encrypted") else "no telemetry in the frame"), c), e.get("model") or e.get("ua_type") or "-",
                "in the air" if "in the air" in e.get("state", "") else "motors on" if "motors on" in e.get("state", "") else (e["state"] if e["class"] != "DroneID" else "on the ground") if e.get("state") else "-", q("lat"), q("lon"), fmt(e.get("altitude_m"), 1, " m"), fmt(e.get("height_m"), 1, " m"), deg(e.get("heading")), deg(e.get("course")) if e.get("course") is not None or not e.get("speed_ms") is not None else "hovering",
                fmt(e.get("speed_ms"), 1, " m/s"), fmt(e.get("v_up"), 1, " m/s"), pos(e, "pilot_"), pos(e, "home_"), e.get("gps_time") or "-", e["n"], self.heard(e)]

    def others(self):
        rel = lambda e: bool(e.get("vendor")) or e["class"] == "Remote control"
        l = [(k, e) for k, e in self.known.items() if not own(e)]
        show = sorted((q for q in l if rel(q[1]) or not self.only.isChecked()), key=lambda q: (not rel(q[1]), -q[1]["n"]))[:300]
        self.cnt.setText(f"{sum(not rel(e) for _, e in l)} other Wi-Fi and Bluetooth devices were also read")
        det = lambda e: "; ".join(filter(None, [e.get("phy"), ", ".join(e.get("types", {})) if e["class"] != "Remote control" else "", f"channel {e['channel']}" if e.get("channel") else "", e.get("note"), f"sent by the {e['side']}" if e.get("side") else "",
                                                 f"{e['rssi']} dBm" if e.get("rssi") is not None else "", "random address" if e.get("random_addr") else ""]))
        self.o.fill([[(e["class"], RED if rel(e) else INK), k.removeprefix("to ") if e["class"] != "Remote control" else ("ID " + e["id"] if e.get("id") else "no ID read"), e.get("rc") or " ".join(filter(None, [e.get("vendor"), e.get("model") or e.get("ssid")])) or "-",
                      e["n"], self.heard(e), det(e)] for k, e in show], [k for k, _ in show])

    def detail(self):
        k = self.t.selected()
        e = self.known.get(k)
        U = {"altitude_m": " m", "height_m": " m", "speed_ms": " m/s", "v_up": " m/s"}
        for n, q in self.v.items():
            if not e:
                t = "-"
            elif n[0] == "@":
                t = pos(e, n[1:])
            elif n == "#":
                t = f"{e['v_north']:.1f}, {e['v_east']:.1f} m/s" if e.get("v_north") is not None else "-"
            elif n == "%":
                t = f"{e['pitch']:.1f}\u00b0, {e['roll']:.1f}\u00b0" if e.get("pitch") is not None else "-"
            elif n in ("heading", "course"):
                t = deg(e.get(n)) if e.get(n) is not None else "hovering, or not sent" if n == "course" and e.get("lat") is not None else "-"
            elif n in U:
                t = fmt(e.get(n), 1, U[n]) + (f" ({e[n] * 3.6:.0f} km/h)" if n == "speed_ms" and e.get(n) is not None else "")
            else:
                t = str(e.get(n) or "-")
            if q.text() != t:
                q.setText(t)
        self.map.show_(e)

    def add_known(self):
        k = (self.o.selected() or "").removeprefix("to ")
        if k.count(":") != 5:
            W.QMessageBox.information(self, "Drone detector", "Select a Wi-Fi or Bluetooth address in this table first.")
            return
        p = os.path.join(session.ROOT, "known_devices.txt")
        old = open(p, encoding="utf8").read() if os.path.exists(p) else ""
        if k not in old.lower():
            with open(p, "a", encoding="utf8") as f:
                f.write(("" if not old or old.endswith("\n") else "\n") + f"{k}  # {self.known.get(self.o.selected(), {}).get('model') or 'added from the app'}\n")
        W.QMessageBox.information(self, "Drone detector", f"{k} is in known_devices.txt. It counts from the next start.")

    def export(self):
        rows = [(k, e) for k, e in self.known.items() if own(e)]
        if not rows:
            W.QMessageBox.information(self, "Drone detector", "No drone identity has been decoded yet.")
            return
        p, _ = W.QFileDialog.getSaveFileName(self, "Export positions", os.path.join(session.ROOT, "positions.csv"), "CSV (*.csv)")
        if p:
            self.write_csv(p)

    def write_csv(self, p):
        import csv
        with open(p, "w", encoding="utf8", newline="") as f:
            w = csv.writer(f)
            w.writerow(["received", "kind", "id", "model", "lat", "lon", "height_m", "altitude_m", "heading", "course", "speed_ms", "pilot_lat", "pilot_lon", "gps_time"])
            for k, e in self.known.items():
                if own(e):
                    last = [e.get(q, "") for q in ("altitude_m", "heading", "course", "speed_ms", "pilot_lat", "pilot_lon", "gps_time")]
                    tr = e.get("track") or [(e["wall"], "", "", "")]
                    for i, (t, la, lo, hh) in enumerate(tr):
                        w.writerow([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)), e["class"], e.get("serial") or k, e.get("model", ""), la, lo, hh, *(last if i == len(tr) - 1 else [""] * 7)])


# ------------------------------------------------------------------ Accuracy
class AccuracyTab(W.QWidget):
    def __init__(self, main):
        super().__init__()
        self.main = main
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 8, 0, 0)
        v.addWidget(label("Runs many recordings with the current parameters and compares the result with what each file name says it holds. Reserved recordings were never opened while building the detector, so they give the honest score. "
                          "Moving the Alarm rule values re-scores what has been measured at once.", "mut", True))
        self.which = combo([("Reserved (never seen in development)", "test"), ("Development (already seen)", "dev"), ("All", "")])
        self.mix = combo([("Half drone, half clean", 1), ("All listed", 0)])
        self.most, self.sec = spin(40, 1, 100000), spin(1, 0, 60, .5, 1, " s", "0 means the whole file")
        self.go, stop = W.QPushButton("Measure accuracy"), W.QPushButton("Stop")
        self.go.setObjectName("go")
        self.go.clicked.connect(self.start)
        stop.clicked.connect(lambda: setattr(session.EVAL, "halt", True))
        v.addLayout(row(self.which, self.mix, "up to", self.most, "recordings,", self.sec, "each", self.go, stop, None))
        self.bar = W.QProgressBar(textVisible=False)
        self.bar.hide()
        self.st = label("", "mut", True)
        v.addWidget(self.st)
        v.addWidget(self.bar)
        h = W.QHBoxLayout()
        self.k = [Card(t) for t in ("Detection rate", "False alarm rate", "Accuracy", "False alarms an hour")]
        for q in self.k:
            h.addWidget(q, 1)
        v.addLayout(h)
        t = W.QTabWidget()
        self.groups = Table(["Group", "Files alarmed", "Decisions alarmed", "Middle peak evidence"], 0).fit_heads()
        self.sweep = Table(["alarm_min_score", "Detection rate", "False alarm rate", "Balanced accuracy"]).fit_heads()
        self.bad = Table(["Recording", "Should be", "Result", "Peak evidence"], 0).fit_heads()
        self.ids = Table(["Drone", "Recordings", *[n for _, n in KINDS], "Other devices"], None).fit_heads()
        self.each = Table(["Recording", *[n for _, n in KINDS]], 0).fit_heads()
        for q, n in ((self.groups, "By drone, mode and interference"), (self.sweep, "Other alarm levels"), (self.bad, "Mistakes"), (self.ids, "IDs by drone"), (self.each, "IDs by recording")):
            t.addTab(q, n)
        v.addWidget(t, 1)
        self.last = None

    def pick(self):
        wh, n = self.which.currentData(), self.most.value()
        l = [f for f in self.main.shown() if f["truth"] is not None and (not wh or f["split"] == wh)]
        sp = lambda a, k: a if len(a) <= k else [a[i * len(a) // k] for i in range(k)]
        if self.mix.currentData():
            return sp([f for f in l if f["truth"]], n // 2) + sp([f for f in l if not f["truth"]], n // 2)
        return sp(l, n)

    def start(self):
        l = self.pick()
        if not l:
            self.st.setText("No matching recordings are listed. Load the folder, clear the filter, or choose another set.")
            return
        session.EVAL.start({"ids": [f["id"] for f in l], "params": self.main.P, "seconds": self.sec.value(), "cores": self.main.cores.value()})
        self.poll()

    def poll(self):
        s = session.EVAL.view(self.main.P)
        run = s["state"] == "running"
        self.go.setEnabled(not run)
        self.bar.setVisible(run)
        self.bar.setRange(0, 1000)
        self.bar.setValue(int(s["sec"] / max(s["total"], 1e-9) * 1000))
        left = s["elapsed"] / s["sec"] * (s["total"] - s["sec"]) if s["sec"] else 0
        self.st.setText(f"File {s['done'] + 1} of {s['n']}: {s['now']}" + (f", about {left:.0f} s left" if left < 90 else f", about {left / 60:.0f} min left") if run else s["error"] if s["state"] == "error"
                        else f"Finished {s['done']} files. Saved in the results folder." + (" Shown with your changed alarm settings." if s["rescored"] else "") if s["n"] else "")
        m = s["metrics"]
        if not m:
            return
        ci = lambda c: f"95% sure: {c[0] * 100:.0f} to {c[1] * 100:.0f}%"
        self.k[0].set(pct(m["detection"]), f"{m['files']['detected']} of {m['files']['drone']} drone recordings")
        self.k[1].set(pct(m["false_alarm"]), f"{m['files']['false']} of {m['files']['clean']} clean recordings")
        self.k[2].set(pct(m["accuracy"]), f"balanced {pct(m['balanced'])}")
        self.k[3].set(fmt(m["fa_per_hour"], 0), f"at most {m['fa_per_hour_max']:.0f}, from {m['clean_seconds']:.0f} s of clean signal" if m["fa_per_hour_max"] is not None else "")
        self.k[0].setToolTip(ci(m["detection_ci"]))
        self.k[1].setToolTip(ci(m["false_alarm_ci"]))
        self.groups.fill([[g["name"] or "-", f"{g['file_alarms']} of {g['files']}", f"{g['window_alarms']} of {g['windows']}", fmt(g["median_peak"])] for g in m["groups"]])
        self.sweep.fill([[f"{q['min_score']}", pct(q["detection"]), pct(q["false_alarm"]), pct(q["balanced"])] for q in s["sweep"]])
        bad = [f for f in s["files"] if f["error"] or (f["truth"] is not None and bool(f["alarm"]) != bool(f["truth"]))]
        self.bad.fill([[f["name"], f["drone"] if f["truth"] else "no drone", (f["error"] or ("false alarm" if f["alarm"] else "missed"), RED), fmt(f["peak"])] for f in bad])
        one = lambda i: (i["id"] or i["name"] or "frame without telemetry") + (f" ({i['n']})" if i.get("n") else "")
        self.ids.fill([[q["drone"], q["files"], *[(f"in {q[k]['files']} of {q['files']}: " + ", ".join(one(i) for i in q[k]["ids"][:4]), OK) if q[k]["files"] else ("not decoded" if q["truth"] else "none", MUT) for k, _ in KINDS], q["other_macs"]] for q in s["identities"]])
        self.each.fill([[f["name"], *[(", ".join(one(i) for i in f["dec"][k][:4]), OK) if f["dec"][k] else ("not decoded", MUT) for k, _ in KINDS]] for f in s["files"] if f["dec"]])


# ------------------------------------------------------------------ Features
FEATURES = [("bursts", "Bursts", "How many were seen", 0), ("bw", "Bandwidth (MHz)", "Width of the signal", 2), ("us", "Burst length (\u00b5s)", "Typical on-time", 0), ("us_sd", "Length variation (\u00b5s)", "Low means fixed-size bursts", 0),
            ("rate", "Bursts per second", "", 1), ("gap", "Gap between bursts (ms)", "Typical time from one start to the next", 2), ("duty", "Duty cycle (%)", "Share of time on air", 1), ("nfreq", "Channels used", "Different 1 MHz steps", 0),
            ("span", "Hop span (MHz)", "Lowest to highest channel", 0), ("hops", "Hops per second", "Channel changes", 1), ("snr", "SNR (dB)", "Strength above noise", 1), ("cv", "Envelope variation", "Bluetooth low (about 0.2), OFDM high (about 0.45)", 2),
            ("papr", "Peak-to-average (dB)", "High for OFDM", 1), ("kurt", "Power kurtosis", "1 is constant power, 2 is noise-like OFDM", 2), ("flat", "Spectral flatness", "1 is a perfectly flat top", 2), ("fdev", "Frequency deviation (kHz)", "Typical swing of the tone", 0),
            ("rho", "Symbol-pattern match", "The drone fingerprint, 0 to 1", 2), ("ctrl", "Wrong-timing match", "Should be much lower than the line above", 2), ("ev", "Evidence per burst", "-log10 of the odds it is chance", 1)]


class FeaturesTab(W.QWidget):
    def __init__(self):
        super().__init__()
        v = W.QVBoxLayout(self)
        v.setContentsMargins(0, 8, 0, 0)
        b = W.QPushButton("Save every burst as CSV")
        b.clicked.connect(self.save)
        v.addLayout(row(label("Everything the detector measures about each kind of signal in the current run.", "mut"), None, b))
        self.t = Table(["Feature", "Meaning"])
        v.addWidget(self.t, 1)

    def update_(self, l):
        n = 2 + len(l)
        if self.t.columnCount() != n:
            self.t.setColumnCount(n)
        self.t.setHorizontalHeaderLabels(["Feature", "Meaning", *[q["label"] for q in l]])
        for i, q in enumerate(l):
            self.t.horizontalHeaderItem(2 + i).setForeground(QtGui.QColor(RED if q["drone"] else MUT))
            self.t.setColumnWidth(2 + i, max(110, min(260, self.fontMetrics().horizontalAdvance(q["label"]) + 24)))
        self.t.fill([[a, (h, MUT), *[fmt(None if q[k] is None else q[k] * (100 if k == "duty" else 1), d) for q in l]] for k, a, h, d in FEATURES])

    def save(self):
        tr = session.PLAYER.tr
        if not tr or not tr.rows:
            W.QMessageBox.information(self, "Drone detector", "Play a recording first.")
            return
        p, _ = W.QFileDialog.getSaveFileName(self, "Save bursts", os.path.join(session.ROOT, "features.csv"), "CSV (*.csv)")
        if p:
            session.save_features(tr.rows, p)


# ------------------------------------------------------------------ parameters
class ParamPanel(W.QWidget):
    changed = QtCore.Signal(str)

    def __init__(self, P):
        super().__init__()
        self.P, self.w = P, {}
        self.setObjectName("side")
        v = W.QVBoxLayout(self)
        self.save, self.rst = W.QPushButton("Save"), W.QPushButton("Reset")
        v.addLayout(row(label("Parameters", "h1"), None, self.save, self.rst))
        self.pre = combo(list(PRESETS) + ["Custom"])
        v.addLayout(row("Ready-made", self.pre, stretch=1))
        v.addWidget(label("Changes count from the next start.", "mut", True))
        v.addWidget(label("" if native.lib else "The fast C++ core did not load. Running the slower Python version, without the channel scan.", "err", True))
        self.pre.activated.connect(lambda *_: self.preset(self.pre.currentText()))
        self.rst.clicked.connect(lambda: self.preset("Never miss (DJI)"))
        inner = W.QWidget()
        inner.setObjectName("side")
        iv = W.QVBoxLayout(inner)
        iv.setContentsMargins(0, 0, 6, 0)
        groups = {}
        for s in SPEC:
            groups.setdefault(s[5], []).append(s)
        for i, (n, l) in enumerate(groups.items()):
            f = Fold(n, i < 1)
            for k, d, a, b, st, _, tip in l:
                if isinstance(d, bool):
                    q = W.QCheckBox(k, checked=self.P[k])
                    q.toggled.connect(lambda v_, k=k: self.set(k, v_))
                    f.v.addWidget(q)
                    name = q
                else:
                    dec = 0 if isinstance(d, int) else max(1, len(str(st).split(".")[-1]) if "." in str(st) else 1)
                    q = spin(self.P[k], a, b, st, dec)
                    q.setFixedWidth(92)
                    q.valueChanged.connect(lambda v_, k=k: self.set(k, v_))
                    name = label(k)
                    f.v.addLayout(row(name, None, q))
                q.setAccessibleName(k)
                q.setFocusPolicy(Qt.StrongFocus)
                q.installEventFilter(self)
                f.v.addWidget(label(tip, "mut", True))
                self.w[k] = (q, name)
            iv.addWidget(f)
        iv.addStretch(1)
        sc = W.QScrollArea(widgetResizable=True, horizontalScrollBarPolicy=Qt.ScrollBarAlwaysOff)
        sc.setWidget(inner)
        v.addWidget(sc, 1)
        self.sync()

    def eventFilter(self, o, e):
        if e.type() == QtCore.QEvent.Wheel and not o.hasFocus():       # scrolling the list must not change a value it passes over
            e.ignore()
            return True
        return super().eventFilter(o, e)

    def set(self, k, v):
        d = next(s[1] for s in SPEC if s[0] == k)
        self.P[k] = bool(v) if isinstance(d, bool) else int(v) if isinstance(d, int) else float(v)
        self.sync()
        self.changed.emit(k)

    def preset(self, n):
        if n in PRESETS:
            for s in SPEC:
                self.P[s[0]] = PRESETS[n].get(s[0], s[1])
            self.sync()
            self.changed.emit("")

    def sync(self):
        for s in SPEC:
            q, name = self.w[s[0]]
            q.blockSignals(True)
            q.setChecked(self.P[s[0]]) if isinstance(q, W.QCheckBox) else q.setValue(self.P[s[0]])
            q.blockSignals(False)
            name.setStyleSheet("" if self.P[s[0]] == s[1] else f"color: {ACC}; font-weight: 600")
        m = next((n for n, o in PRESETS.items() if all(self.P[s[0]] == o.get(s[0], s[1]) for s in SPEC)), "Custom")
        self.pre.setCurrentText(m)


# ------------------------------------------------------------------ window
class Main(W.QMainWindow):
    def __init__(self, folder=None):
        super().__init__()
        self.setWindowTitle(f"Drone detector {__version__}")
        self.cfg = session.load_settings()
        self.P = dict(session.Params(self.cfg.get("params")))
        self.files, self.cur, self.seen, self.gen, self.slow = [], None, 0, None, 0.
        body = W.QWidget(objectName="body")
        self.setCentralWidget(body)
        h = W.QHBoxLayout(body)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(0)
        self.split = W.QSplitter(Qt.Horizontal)
        h.addWidget(self.split)
        self.split.addWidget(self.source_panel())
        mid = W.QWidget()
        v = W.QVBoxLayout(mid)
        v.setContentsMargins(12, 12, 12, 8)
        self.ban = W.QFrame(objectName="ban")
        bl = W.QVBoxLayout(self.ban)
        bl.setContentsMargins(14, 8, 14, 8)
        bl.setSpacing(0)
        self.bt, self.bs = label("Ready", "bt"), label("Pick a recording, or choose Live and press Start.", "mut", True)
        bl.addWidget(self.bt)
        bl.addWidget(self.bs)
        v.addWidget(self.ban)
        self.tabs = W.QTabWidget()
        self.mon, self.spec, self.ids, self.feat = MonitorTab(lambda: self.P), SpectrumTab(), IdsTab(), FeaturesTab()
        self.acc = AccuracyTab(self)
        for w, n in ((self.mon, "Monitor"), (self.spec, "RF spectrum"), (self.ids, "Decoded IDs"), (self.acc, "Accuracy"), (self.feat, "Features")):
            self.tabs.addTab(w, n)
        self.tabs.currentChanged.connect(lambda *_: (self.refresh(True), self.spec.draw(True), self.acc.poll()))
        v.addWidget(self.tabs, 1)
        self.split.addWidget(mid)
        self.par = ParamPanel(self.P)
        self.par.save.clicked.connect(self.save)
        self.par.changed.connect(lambda k: self.acc.poll() if self.tabs.currentWidget() is self.acc else None)
        self.split.addWidget(self.par)
        self.split.setStretchFactor(1, 1)
        self.split.setSizes([300, 860, 300])
        self.split.setCollapsible(1, False)
        self.setMinimumSize(1000, 640)
        self.restore(folder)
        for k, f in ((Qt.Key_F5, self.start), (Qt.Key_Escape, self.stop)):
            QtGui.QShortcut(QtGui.QKeySequence(k), self, f)
        self.timer = QtCore.QTimer(self, interval=50)
        self.timer.timeout.connect(self.tick)
        self.timer.start()
        self.state = None

    # ---- left side
    def source_panel(self):
        w = W.QWidget(objectName="side")
        w.setMinimumWidth(270)
        v = W.QVBoxLayout(w)
        self.r_file, self.r_live = W.QRadioButton("Recording", checked=True), W.QRadioButton("Live")
        v.addLayout(row(label("Source", "h1"), None, self.r_file, self.r_live))
        self.folder = W.QLineEdit()
        self.folder.setPlaceholderText("Folder with recordings")
        pick, load = W.QPushButton("..."), W.QPushButton("Load")
        pick.setToolTip("Choose a folder")
        pick.setFixedWidth(34)
        pick.clicked.connect(self.choose)
        load.clicked.connect(self.scan)
        self.folder.returnPressed.connect(self.scan)
        v.addLayout(row(self.folder, pick, load, stretch=0))
        self.flt = W.QLineEdit(clearButtonEnabled=True)
        self.flt.setPlaceholderText("Filter, for example AIR or NIST")
        self.flt.textChanged.connect(self.show_files)
        v.addWidget(self.flt)
        self.cnt = label("", "mut", True)
        v.addWidget(self.cnt)
        self.list = W.QListWidget()
        self.list.setUniformItemSizes(True)
        self.list.currentItemChanged.connect(self.chosen)
        self.list.itemDoubleClicked.connect(lambda *_: self.start())
        v.addWidget(self.list, 1)
        self.sel = label("", "mut", True)
        v.addWidget(self.sel)
        # recording
        f = W.QVBoxLayout()
        self.fs, self.fc = spin(20, .1, 200, .1, 3, " MS/s", "Sample rate"), spin(2437, 1, 6000, .1, 2, " MHz", "Centre frequency")
        self.t0 = spin(0, 0, 100000, .5, 1, " s")
        self.pace = combo([("Full speed", 0.), ("Real time", 1.), ("1/4 speed", .25), ("1/20 speed", .05)])
        f.addLayout(row("Rate", self.fs, "at", self.fc, None))
        f.addLayout(row("From", self.t0, self.pace, None))
        self.p_file = box(f)
        v.addWidget(self.p_file)
        # live
        f = W.QVBoxLayout()
        self.input = combo([("ADALM-Pluto", "pluto"), ("No Pluto, only the radios below", "none"), ("Replay the recording as if live", "sim")])
        f.addWidget(self.input)
        self.uri, self.test = W.QLineEdit("ip:192.168.2.1"), W.QPushButton("Test")
        self.uri.setToolTip("Address of the Pluto")
        self.test.clicked.connect(self.check)
        f.addLayout(row(self.uri, self.test, stretch=0))
        self.plan = combo([("Scan 2401 to 2484 MHz", 1), ("Stay on one frequency", 0)])
        self.lfc = spin(2437, 325, 3800, 1, 1, " MHz", "Centre frequency")
        f.addLayout(row(self.plan, self.lfc, stretch=0))
        self.gain, self.agc = spin(50, 0, 71, 1, 0, " dB", "Gain"), W.QCheckBox("Automatic gain", checked=True)
        f.addLayout(row(self.agc, self.gain, None))
        self.lfs, self.dwell = spin(20, 3, 61.44, .5, 2, " MS/s", "Sample rate"), spin(50, 20, 200, 10, 0, " ms", "Length of one snapshot")
        f.addLayout(row(self.lfs, self.dwell, None))
        self.truth = combo([("Not known", ""), ("A drone is flying", "drone"), ("No drone", "clean")], "What is really there, to score the result")
        f.addLayout(row("Really there", self.truth, stretch=1))
        self.savecap = W.QCheckBox("Save snapshots that alarm")
        self.savecap.setToolTip("Up to 100 for each start, about 4 MB each")
        f.addWidget(self.savecap)
        f.addWidget(label("Always-on radios", "h2"))
        self.pcwifi, self.pcbt = W.QCheckBox("This computer's Wi-Fi"), W.QCheckBox("This computer's Bluetooth")
        self.pcwifi.setToolTip("Reads the beacons of nearby networks, with any Remote ID in them. Windows needs Location turned on")
        self.pcbt.setToolTip("Reads Bluetooth advertisements, with any Remote ID in them")
        f.addLayout(row(self.pcwifi))
        f.addLayout(row(self.pcbt))
        self.esp = combo([], "An ESP32 with the wifi_listener sketch on it")
        ref = W.QPushButton("Look again")
        ref.clicked.connect(self.ports)
        f.addLayout(row("ESP32", self.esp, ref, stretch=1))
        self.radio = label("", "mut", True)
        f.addWidget(self.radio)
        self.p_live = box(f)
        v.addWidget(self.p_live)
        self.cores = spin(session.CORES, 1, 16, 1, 0, "", "More cores are faster and use more memory")
        v.addLayout(row("CPU cores", self.cores, None))
        self.go, self.halt = W.QPushButton("Play"), W.QPushButton("Stop")
        self.go.setObjectName("go")
        self.go.setToolTip("F5")
        self.halt.setToolTip("Esc")
        self.go.clicked.connect(self.start)
        self.halt.clicked.connect(self.stop)
        v.addLayout(row(self.go, self.halt, stretch=0))
        self.err = label("", "err", True)
        v.addWidget(self.err)
        for q in (self.r_live, self.agc):
            q.toggled.connect(self.mode)
        for q in (self.input, self.plan):
            q.currentIndexChanged.connect(self.mode)
        self.ports()
        return w

    def ports(self):
        k = self.esp.currentData()
        self.esp.clear()
        self.esp.addItem("None", "")
        for d, n in pcradio.serial_ports():
            self.esp.addItem(n if d in n else f"{d} {n}", d)
        self.esp.setCurrentIndex(max(0, self.esp.findData(k)))

    def mode(self, *_):
        lv, i = self.r_live.isChecked(), self.input.currentData()
        self.p_file.setVisible(not lv)
        self.p_live.setVisible(lv)
        pluto = i == "pluto"
        for q in (self.uri, self.test, self.agc):
            q.setEnabled(pluto)
        for q in (self.lfs, self.dwell, self.plan):
            q.setEnabled(i != "none")
        self.gain.setEnabled(pluto and not self.agc.isChecked())
        self.lfc.setEnabled(i != "none" and not self.plan.currentData())
        for q in (self.pcwifi, self.pcbt, self.esp):
            q.setEnabled(i != "sim")
        self.go.setText("Start" if lv else "Play")
        self.go.setEnabled(bool(self.cur) if not lv or i == "sim" else True)

    def choose(self):
        d = W.QFileDialog.getExistingDirectory(self, "Folder with recordings", self.folder.text())
        if d:
            self.folder.setText(d)
            self.scan()

    def scan(self):
        d = self.folder.text().strip()
        self.cnt.setText("Looking...")

        def then(r, e):
            if e:
                self.cnt.setText("No recordings loaded. " + str(e))
            else:
                self.files = r
                self.show_files()
        Job(self, lambda: session.recordings(d), then)

    def shown(self):
        q = self.flt.text().lower()
        return [f for f in self.files if q in (f["name"] + f["drone"] + f["mode"] + f["interference"] + f["set"] + (" reserved" if f["split"] == "test" else "")).lower()]

    def show_files(self, *_):
        l = self.shown()
        self.cnt.setText(f"{len(l)} of {len(self.files)} recordings" + (", first 800 listed" if len(l) > 800 else "") if self.files else "No recordings found in that folder.")
        self.list.blockSignals(True)
        self.list.clear()
        for f in l[:800]:
            what = (f["drone"] + (", " + f["mode"] if f["mode"] else "")) if f["truth"] == 1 else "No drone" if f["truth"] == 0 else "Unknown content"
            q = W.QListWidgetItem(f"{os.path.basename(f['name'].replace(chr(92), '/'))}\n{what}, {f['interference']} interference" + (", reserved" if f["split"] == "test" else ""))
            q.setData(Qt.UserRole, f)
            q.setSizeHint(QtCore.QSize(10, 42))
            q.setToolTip(f["name"])
            self.list.addItem(q)
            if self.cur and self.cur["id"] == f["id"]:
                self.list.setCurrentItem(q)
        self.list.blockSignals(False)

    def chosen(self, q, *_):
        if q is None:
            return
        self.cur = q.data(Qt.UserRole)
        self.fs.setValue(self.cur["guess"][0] / 1e6)
        self.fc.setValue(self.cur["guess"][1] / 1e6)
        self.sel.setText(self.cur["name"])
        self.mode()

    def check(self):
        self.err.setText("")
        self.test.setEnabled(False)
        session.PLAYER.gen += 1

        def look():
            session.PLAYER.stop()
            return live.check(self.uri.text().strip())

        def then(r, e):
            self.test.setEnabled(True)
            self.sel.setText("" if e else f"Pluto found: {r['model']}, firmware {r['firmware'] or 'unknown'}, signal level {r['level_db']:.0f} dB")
            self.err.setText(str(e) if e else "")
        Job(self, look, then)

    # ---- running
    def query(self):
        lv, i = self.r_live.isChecked(), self.input.currentData()
        q = {"params": self.P, "cores": self.cores.value(), "folder": self.folder.text().strip(), "id": self.cur and self.cur["id"]}
        if lv:
            return {**q, "live": {"sim": i == "sim", "nopluto": i == "none", "uri": self.uri.text().strip(), "scan": bool(self.plan.currentData()), "fc": self.lfc.value() * 1e6, "fs": self.lfs.value() * 1e6, "gain": self.gain.value(),
                                  "auto": self.agc.isChecked(), "dwell": self.dwell.value() / 1000, "truth": self.truth.currentData(), "save": self.savecap.isChecked(),
                                  "pcwifi": self.pcwifi.isChecked(), "pcbt": self.pcbt.isChecked(), "esp32": self.esp.currentData() or ""}}
        fs = self.fs.value() * 1e6
        return {**q, "fs": fs, "fc": self.fc.value() * 1e6, "half": min(self.cur["guess"][2], fs / 2), "start": self.t0.value(), "pace": self.pace.currentData()}

    def start(self):
        self.err.setText("")
        if not self.go.isEnabled():
            return
        if session.EVAL.state == "running":
            self.err.setText("The accuracy test is running. Stop it first.")
            return
        try:
            W.QApplication.setOverrideCursor(Qt.WaitCursor)
            q = self.query()
            session.PLAYER.play(q)
        except Exception as x:
            if not isinstance(x, (live.LiveError, ValueError)):
                traceback.print_exc()
            self.err.setText(str(x))
            return
        finally:
            W.QApplication.restoreOverrideCursor()
        self.seen = 0
        info = {**session.PLAYER.st["info"], "start": q.get("start", 0) or 0}
        self.mon.tl.begin(info)
        self.spec.begin(info)
        self.state = None
        if self.tabs.currentWidget() is self.acc:
            self.tabs.setCurrentWidget(self.mon)

    def stop(self):
        session.PLAYER.gen += 1

    def tick(self):
        s = session.PLAYER.view(self.seen)
        if s["info"]:
            for b in s["blocks"]:
                self.mon.tl.add(b)
                self.spec.add(b)
            self.seen = s["first"] + len(s["blocks"])
            if s["blocks"]:
                self.mon.tl.draw()
                self.spec.draw()
            self.last = s
            if s["blocks"] and time.time() - self.slow > .25 or s["state"] != self.state:
                self.state = s["state"]
                self.refresh()
        if self.tabs.currentWidget() is self.acc and session.EVAL.state == "running" and time.time() - self.slow > .5:
            self.slow = time.time()
            self.acc.poll()
        elif not self.acc.go.isEnabled() and session.EVAL.state != "running":
            self.acc.poll()

    def refresh(self, force=False):
        s = getattr(self, "last", None)
        if not s:
            return
        self.slow = time.time()
        self.banner(s)
        w = self.tabs.currentWidget()
        if w is self.mon:
            self.mon.update_(s)
        elif w is self.ids:
            self.ids.update_(s)
        elif w is self.feat:
            self.feat.update_(s["features"] or [])

    def banner(self, s):
        info, wins = s["info"], s["windows"]
        al = sum(w["alarm"] for w in wins)
        play = s["state"] == "playing"
        now = bool(wins) and (wins[-1]["alarm"] if play else al > 0 and not info.get("live"))
        po = not now and any(c["strong"] and c["verdict"] == "possible" for c in s["candidates"])
        name = next((c["label"] for c in s["candidates"] if c["verdict"] == "DRONE"), "") if now else ""
        t = "Could not play this" if s["state"] == "error" else "DRONE DETECTED" + (f": {name}" if name else "") if now else "Possible drone, not enough evidence for an alarm" if po else ("Listening" if info.get("live") else "Playing") if play else \
            "Stopped" if info.get("live") or s["state"] == "stopped" else "No drone detected"
        if s["state"] == "error":
            d = s.get("error", "")
        elif info.get("live"):
            r = s.get("rx") or {}
            d = "Starting" if not r else "Listening with the computer's own radios only" if info.get("nopluto") else \
                f"{'Simulated Pluto. ' if info.get('sim') else ''}Receiving {r['coverage'] * 100:.0f}% of the time, now on {r['fc'] / 1e6:.1f} MHz." + (f" Gain {r['gain']:.0f} dB." if r.get("gain") is not None else "")
            if r.get("focus"):
                d += " Staying on " + " and ".join(f"{f / 1e6:.1f}" for f in r["focus"]) + " MHz: every second snapshot goes there."
            if r.get("clip", 0) > .001:
                d += " SIGNAL TOO STRONG" + (" even at the lowest gain tried: move the antenna away from the transmitter." if info.get("auto") else ": lower the gain or tick Automatic gain.")
            if s.get("caps"):
                d += f" {s['caps']['n']} snapshots saved in {s['caps']['dir']}."
            self.radio.setText("\n".join(f"{q['name']}: {q['state']}, {q['frames']} frames" for q in r.get("radios", [])))
        else:
            d = f"{s['pos']:.1f} of {info['duration']:.1f} s, {al} of {len(wins)} decisions alarmed, working at {s['speed'] * 100:.0f}% of real time. The file name says: " + (info["drone"] if info.get("truth") == 1 else "no drone" if info.get("truth") == 0 else "nothing")
        self.bt.setText(t)
        self.bs.setText(d)
        k = "al" if now else "po" if po else ""
        if self.ban.property("s") != k:
            self.ban.setProperty("s", k)
            self.ban.style().unpolish(self.ban)
            self.ban.style().polish(self.ban)

    # ---- settings
    BOXES = ("input", "plan", "truth", "pace")
    VALUES = ("lfc", "lfs", "dwell", "gain", "cores")
    TICKS = ("agc", "pcwifi", "pcbt", "savecap")

    def save(self):
        u = {**{k: getattr(self, k).currentIndex() for k in self.BOXES}, **{k: getattr(self, k).value() for k in self.VALUES}, **{k: getattr(self, k).isChecked() for k in self.TICKS}, "uri": self.uri.text(), "live": self.r_live.isChecked()}
        try:
            session.save_settings({"params": self.P, "folder": self.folder.text().strip(), "ui": u})
            self.par.save.setText("Saved")
            QtCore.QTimer.singleShot(1200, lambda: self.par.save.setText("Save"))
        except OSError as x:
            self.err.setText(f"Could not save the settings: {x}")

    def restore(self, folder):
        u = self.cfg.get("ui") or {}
        for k in self.BOXES + self.VALUES + self.TICKS:
            if k in u:
                q = getattr(self, k)
                q.setCurrentIndex(int(u[k])) if k in self.BOXES else q.setChecked(bool(u[k])) if k in self.TICKS else q.setValue(u[k])
        self.uri.setText(u.get("uri") or self.uri.text())
        self.r_live.setChecked(bool(u.get("live")))
        self.folder.setText(folder or self.cfg.get("folder") or session.FOLDER)
        self.mode()
        self.scan()

    def closeEvent(self, e):
        self.timer.stop()
        session.EVAL.halt = True
        session.PLAYER.stop()
        session.PLAYER.drop_pool()
        e.accept()


def main(folder=None):
    app = W.QApplication.instance() or W.QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    pal = app.palette()
    for r, c in ((QtGui.QPalette.Window, BG), (QtGui.QPalette.Base, FIELD), (QtGui.QPalette.Text, INK), (QtGui.QPalette.WindowText, INK), (QtGui.QPalette.Button, FIELD), (QtGui.QPalette.ButtonText, INK),
                 (QtGui.QPalette.Highlight, ACC), (QtGui.QPalette.PlaceholderText, MUT)):
        pal.setColor(r, QtGui.QColor(c))
    app.setPalette(pal)
    app.setStyleSheet(CSS)
    pg.setConfigOptions(antialias=False, imageAxisOrder="col-major")
    w = Main(folder)
    w.resize(1500, 920)
    w.show()
    return app.exec()
