"""Throwaway spike: can Spectra's Python Qt widgets carry the flight-analysis app?

Shows two Spectra canvases in one PySide6 window:
  top    - roll-rate setpoint and measured roll rate
  bottom - roll-rate tracking error
with linked time axes, one shaded "finding" window, and a button that jumps
both plots to it. --bench runs a scripted zoom sweep and reports frame times.

Data: --ulog PATH reads vehicle_rates_setpoint / vehicle_angular_velocity from a
PX4 log; without it, a synthetic 20 min flight at 1 kHz (1.2M points per series).

Spectra is used from a source checkout: set SPECTRA_ROOT (default
../../Spectra) and SPECTRA_EMBED_LIB (default <root>/build-win/spectra_embed.dll).
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SPECTRA_ROOT = Path(os.environ.get("SPECTRA_ROOT", HERE.parent.parent / "Spectra"))
os.environ.setdefault("SPECTRA_EMBED_LIB", str(SPECTRA_ROOT / "build-win" / "spectra_embed.dll"))
os.environ.setdefault("QT_API", "pyside6")
sys.path.insert(0, str(SPECTRA_ROOT / "python"))

from PySide6.QtWidgets import (  # noqa: E402
    QApplication,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from spectra.backends.backend_qtagg import FigureCanvasSpectra  # noqa: E402


# ─── Data ────────────────────────────────────────────────────────────────────

def load_ulog(path: str):
    from pyulog import ULog

    log = ULog(path, ["vehicle_rates_setpoint", "vehicle_angular_velocity"])
    t0 = log.start_timestamp
    sp = log.get_dataset("vehicle_rates_setpoint").data
    av = log.get_dataset("vehicle_angular_velocity").data
    t_sp = (sp["timestamp"] - t0) * 1e-6
    t_av = (av["timestamp"] - t0) * 1e-6
    return t_sp, sp["roll"].astype(np.float64), t_av, av["xyz[0]"].astype(np.float64)


def synthetic(duration_s: float = 1200.0, rate_hz: float = 1000.0, seed: int = 1):
    """Roll-rate steps and sweeps through a 2nd-order loop with delay and noise."""
    rng = np.random.default_rng(seed)
    n = int(duration_s * rate_hz)
    t = np.arange(n) / rate_hz
    dt = 1.0 / rate_hz
    # Setpoint: random steps every 0.5-3 s, plus a chirp section.
    sp = np.zeros(n)
    i = 0
    while i < n:
        hold = int(rng.uniform(0.5, 3.0) * rate_hz)
        sp[i:i + hold] = rng.choice([0.0, rng.uniform(-3.0, 3.0)])
        i += hold
    chirp = (t > 600) & (t < 660)
    tc = t[chirp] - 600
    sp[chirp] = 1.5 * np.sin(2 * np.pi * (0.2 + 0.25 * tc) * tc)
    # Response: wn = 40 rad/s, zeta = 0.45 (some overshoot), 12 ms delay.
    wn, zeta, delay = 40.0, 0.45, int(0.012 * rate_hz)
    spd = np.concatenate([np.zeros(delay), sp[:-delay]])
    y = np.zeros(n)
    x1 = x2 = 0.0
    for k in range(n):
        a = wn * wn * (spd[k] - x1) - 2 * zeta * wn * x2
        x2 += a * dt
        x1 += x2 * dt
        y[k] = x1
    # 14 Hz oscillation between 300 and 310 s: the "finding" to jump to.
    osc = (t > 300) & (t < 310)
    y[osc] += 0.4 * np.sin(2 * np.pi * 14 * t[osc])
    y += rng.normal(0, 0.03, n)
    return t, sp, t, y


# ─── Window ──────────────────────────────────────────────────────────────────

class SpikeWindow(QMainWindow):
    def __init__(self, data, finding):
        super().__init__()
        self.setWindowTitle("spectra-flight spike: roll rate")
        t_sp, sp, t_av, av = data
        self.t_end = float(max(t_sp[-1], t_av[-1]))
        self.finding = finding
        self._syncing = False
        self.last_view = {}

        self.top =FigureCanvasSpectra(1200, 380)
        self.bottom = FigureCanvasSpectra(1200, 300)
        self.canvases = [self.top, self.bottom]

        t_load = time.perf_counter()
        ax = self.top.axes()
        ax.line(t_sp, sp, label="roll rate setpoint")
        ax.line(t_av, av, label="roll rate")
        ax.set_ylabel("rad/s")
        ax.show_legend(True)
        self.ax_top = ax

        err = np.interp(t_av, t_sp, sp) - av
        ax2 = self.bottom.axes()
        ax2.line(t_av, err, label="tracking error")
        ax2.set_xlabel("time since log start (s)")
        ax2.set_ylabel("rad/s")
        self.ax_bottom = ax2

        # Shaded finding window. Spectra has no axvspan, so a translucent bar
        # stands in for it (gap to add to Spectra itself).
        # Size the bar to every series on the axes, and set the y limits
        # explicitly: with the bar present Spectra's y autoscale clipped the
        # response's negative peaks on a real log (Spectra item to look at).
        self.ylims = {}
        for a, ys in ((ax, (sp, av)), (ax2, (err,))):
            lo = min(float(np.min(y)) for y in ys)
            hi = max(float(np.max(y)) for y in ys)
            pad = 0.05 * (hi - lo)
            self.ylims[id(a)] = (lo - pad, hi + pad)
            w0, w1 = finding
            bar = a.bar([(w0 + w1) / 2], [hi - lo], label="finding")
            bar.set_bar_width(w1 - w0)
            bar.set_bar_baseline(lo)
            bar.set_color(1.0, 0.6, 0.1, 0.25)
        self.series_setup_s = time.perf_counter() - t_load

        for c, a in ((self.top, ax), (self.bottom, ax2)):
            a.set_xlim(0.0, self.t_end)
            a.set_ylim(*self.ylims[id(a)])
            c.surface.set_on_view_changed(
                lambda x0, x1, _y0, _y1, src=c: self._on_view(src, x0, x1)
            )

        jump = QPushButton("Jump to finding")
        jump.clicked.connect(self.jump_to_finding)
        full = QPushButton("Whole flight")
        full.clicked.connect(lambda: self.set_xrange(0.0, self.t_end))
        self.status = QLabel("")
        bar_row = QHBoxLayout()
        for w in (jump, full, self.status):
            bar_row.addWidget(w)
        bar_row.addStretch(1)

        root = QWidget()
        lay = QVBoxLayout(root)
        lay.addLayout(bar_row)
        lay.addWidget(self.top, 3)
        lay.addWidget(self.bottom, 2)
        self.setCentralWidget(root)
        self.resize(1280, 820)

    # Linked time axis: whichever canvas the user zoomed drives the others.
    def _on_view(self, src, x0, x1):
        self.last_view[id(src)] = (x0, x1)
        if self._syncing:
            return
        self._syncing = True
        try:
            for c, a in ((self.top, self.ax_top), (self.bottom, self.ax_bottom)):
                if c is not src:
                    a.set_xlim(x0, x1)
                    c.draw_idle()
        finally:
            self._syncing = False
        self.status.setText(f"view {x0:.2f} - {x1:.2f} s")

    def set_xrange(self, x0, x1):
        self._syncing = True
        try:
            for c, a in ((self.top, self.ax_top), (self.bottom, self.ax_bottom)):
                a.set_xlim(x0, x1)
                a.set_ylim(*self.ylims[id(a)])
                c.draw_idle()
        finally:
            self._syncing = False

    def jump_to_finding(self):
        w0, w1 = self.finding
        pad = 0.25 * (w1 - w0)
        self.set_xrange(w0 - pad, w1 + pad)

    # Scripted zoom sweep: full flight down to 1 s and back, rendering both
    # canvases every step. Times the Spectra render + readback per canvas and
    # the Qt paint of the whole window.
    def bench(self, steps: int = 120):
        app = QApplication.instance()
        for _ in range(10):  # warm-up
            app.processEvents()
            time.sleep(0.01)
        render_ms, paint_ms, frame_ms = [], [], []
        spans = np.geomspace(self.t_end, 1.0, steps // 2)
        spans = np.concatenate([spans, spans[::-1]])
        centre = sum(self.finding) / 2
        for span in spans:
            x0 = max(0.0, centre - span / 2)
            t_frame = time.perf_counter()
            self.set_xrange(x0, x0 + span)
            for c in self.canvases:
                t = time.perf_counter()
                c._render_frame()
                render_ms.append((time.perf_counter() - t) * 1e3)
            t = time.perf_counter()
            self.repaint()
            app.processEvents()
            paint_ms.append((time.perf_counter() - t) * 1e3)
            frame_ms.append((time.perf_counter() - t_frame) * 1e3)

        # Link test: wheel-zoom the top canvas as a user would, then check the
        # bottom canvas reports the same time range.
        self.jump_to_finding()
        for c in self.canvases:
            c._render_frame()
        cx, cy = self.top.surface.width / 2, self.top.surface.height / 2
        self.top.surface.mouse_move(cx, cy)
        for _ in range(3):
            self.top.surface.scroll(0.0, 1.0, cx, cy)
        for _ in range(30):  # let zoom easing settle
            self.top.surface.update(1 / 60)
            for c in self.canvases:
                c._render_frame()
        v_top = self.last_view.get(id(self.top))
        v_bot = self.last_view.get(id(self.bottom))
        link = {
            "top_view_s": [round(v, 3) for v in v_top] if v_top else None,
            "bottom_view_s": [round(v, 3) for v in v_bot] if v_bot else None,
            "linked": bool(v_top and v_bot and np.allclose(v_top, v_bot, atol=1e-6)),
        }
        self.jump_to_finding()

        def stats(v):
            v = sorted(v)
            return {
                "median": round(statistics.median(v), 2),
                "p95": round(v[int(0.95 * (len(v) - 1))], 2),
                "max": round(v[-1], 2),
            }

        return {
            "frames": len(frame_ms),
            "render_per_canvas_ms": stats(render_ms),
            "qt_paint_ms": stats(paint_ms),
            "frame_two_canvases_ms": stats(frame_ms),
            "link_test": link,
        }

    def screenshot(self, path: str):
        app = QApplication.instance()
        for c in self.canvases:
            c._render_frame()
        self.repaint()
        app.processEvents()
        self.grab().save(path)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--ulog", help="PX4 .ulg file; synthetic data if omitted")
    p.add_argument("--finding", nargs=2, type=float, metavar=("T0", "T1"),
                   help="time window to shade, seconds (default 300 310)")
    p.add_argument("--bench", action="store_true", help="run zoom sweep, print JSON, exit")
    p.add_argument("--out", help="also write bench JSON here")
    args = p.parse_args()

    t = time.perf_counter()
    data = load_ulog(args.ulog) if args.ulog else synthetic()
    load_s = time.perf_counter() - t
    finding = tuple(args.finding) if args.finding else (300.0, 310.0)

    app = QApplication(sys.argv)
    t = time.perf_counter()
    win = SpikeWindow(data, finding)
    win.show()
    app.processEvents()
    first_show_s = time.perf_counter() - t

    if args.bench:
        res = {
            "source": args.ulog or "synthetic 1200 s at 1 kHz",
            "points_per_series": int(len(data[2])),
            "data_load_s": round(load_s, 3),
            "series_setup_s": round(win.series_setup_s, 3),
            "window_first_show_s": round(first_show_s, 3),
            **win.bench(),
        }
        text = json.dumps(res, indent=2)
        print(text)
        if args.out:
            Path(args.out).write_text(text)
            win.jump_to_finding()
            win.screenshot(str(Path(args.out).with_suffix(".finding.png")))
            win.set_xrange(0.0, win.t_end)
            win.screenshot(str(Path(args.out).with_suffix(".full.png")))
        win.close()
        return 0
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
