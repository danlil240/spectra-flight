"""PlotView: draws a PlotSpec as stacked Spectra canvases with a linked time axis.

Panels over step lag, frequency or airspeed are drawn on the same stack but are not linked to
the time axis: they keep their own x range.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtWidgets import QLabel, QVBoxLayout, QWidget

from spectra_flight.app import theme
from spectra_flight.app.spectra_loader import load_spectra
from spectra_flight.engine.results import PlotPanel, PlotSpec
from spectra_flight.engine.signals import Signal

_Y_PAD = 0.05  # fraction of the data span added above and below
_WINDOW_PAD = 0.25  # fraction of the highlight window added on each side when zooming to it
_HIGHLIGHT_RGBA = (0.39, 0.40, 0.95, 0.22)  # luminous indigo highlight over Spectra night canvas
_X_LABELS = {
    "time": "time since log start (s)",
    "lag": "time after step (s)",
    "frequency": "frequency (Hz)",
    "airspeed": "airspeed (m/s)",
}
_CANVAS_SIZE = (900, 260)
_SAME_RANGE_RTOL = 1e-5  # Spectra holds view limits as float32


@dataclass
class _Panel:
    """One stacked panel: either a Spectra canvas or a one-line notice."""

    widget: QWidget
    axes: object | None = None  # EmbedAxes, None for a notice
    ylim: tuple[float, float] | None = None
    view: tuple[float, float] | None = None  # last x range Spectra reported for this canvas
    spans: list[tuple[float, float]] = field(default_factory=list)  # (t_first, t_last) per series
    x: str = "time"  # "time" panels share the timeline; the others keep their own x range


def _shade(axes, t0: float, t1: float, y_lo: float, y_hi: float) -> None:
    """Shade the time window [t0, t1] over the full height of the axes.

    Spectra has no span primitive (axvspan) yet, so a translucent bar stands in for it.
    When Spectra gains one (Spectra follow-up: shaded span), replace the body of this
    function and nothing else.
    """
    # Spectra draws a bar whose baseline is above zero as nothing (seen with a battery voltage
    # panel, 15-16.5 V), so the baseline never goes above 0; the bar then reaches past the
    # lower limit, which the explicit y limits clip.
    baseline = min(y_lo, 0.0)
    bar = axes.bar([(t0 + t1) / 2], [y_hi - baseline])
    bar.set_bar_width(t1 - t0)
    bar.set_bar_baseline(baseline)
    bar.set_color(*_HIGHLIGHT_RGBA)


def _y_limits(signals: list[Signal]) -> tuple[float, float]:
    """Data limits over all series with 5% padding; a flat or empty panel gets a unit span."""
    lows, highs = [], []
    for sig in signals:
        finite = sig.y[np.isfinite(sig.y)]
        if finite.size:
            lows.append(float(finite.min()))
            highs.append(float(finite.max()))
    if not lows:
        return (-1.0, 1.0)
    lo, hi = min(lows), max(highs)
    if hi <= lo:
        return (lo - 1.0, hi + 1.0)
    pad = _Y_PAD * (hi - lo)
    return (lo - pad, hi + pad)


def _span_of(spans: list[tuple[float, float]]) -> tuple[float, float]:
    if not spans:
        return (0.0, 1.0)
    t0 = min(s[0] for s in spans)
    t1 = max(s[1] for s in spans)
    return (t0, t1) if t1 > t0 else (t0 - 0.5, t0 + 0.5)


class PlotView(QWidget):
    """Stacked Spectra canvases, one per PlotPanel, sharing one time axis.

    `resolve` maps a signal reference to a Signal and raises KeyError when the log does not
    have it.
    """

    time_range_changed = QtSignal(float, float)

    def __init__(self, resolve: Callable[[str], Signal], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._resolve = resolve
        self._backend = load_spectra()
        self._panels: list[_Panel] = []
        self._specs: list[PlotPanel] = []
        self._highlight: tuple[float, float] | None = None
        self._range: tuple[float, float] = (0.0, 1.0)
        self._full: tuple[float, float] = (0.0, 1.0)
        self._syncing = False
        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self._layout.setSpacing(0)

    # ── Public API ───────────────────────────────────────────────────────

    def show_plot(self, spec: PlotSpec, highlight: tuple[float, float] | None = None) -> None:
        """Replace the contents with the panels of `spec`, zoomed to its window.

        A plot with no time panel (only lag or frequency panels) leaves the time range as it
        is and emits nothing: it has no time axis to zoom.
        """
        self._clear_panels()
        self._specs = [
            PlotPanel(p.ylabel, list(p.signals), list(p.labels), p.x) for p in spec.panels
        ]
        self._highlight = highlight
        for i in range(len(self._specs)):
            self._panels.append(self._build_panel(i))
        self._full = self._time_span()
        if not self._has_time_panel():
            self._label_time_axis()
            return
        window = spec.window
        if window is not None and window[1] > window[0]:
            pad = _WINDOW_PAD * (window[1] - window[0])
            self._range = (window[0] - pad, window[1] + pad)
        else:
            self._range = self._full
        self._label_time_axis()
        self._apply_range(None, reset_y=True)
        self.time_range_changed.emit(*self._range)

    def add_signal(self, ref: str) -> None:
        """Append a signal to the last time panel (or start one when there is none)."""
        time_idx = [i for i, s in enumerate(self._specs) if s.x == "time"]
        was_empty = not time_idx
        if time_idx:
            index = time_idx[-1]
            last = self._specs[index]
            last.signals.append(ref)
            if last.labels:
                last.labels.append(ref)
            self._discard(self._panels.pop(index))
        else:
            try:
                unit = self._resolve(ref).unit
            except KeyError:
                unit = ""
            self._specs.append(PlotPanel(unit, [ref], []))
            index = len(self._specs) - 1
        self._panels.insert(index, self._build_panel(index))
        spans = [s for p in self._panels if p.x == "time" for s in p.spans]
        if spans:
            self._full = _span_of(spans)
        self._label_time_axis()
        if was_empty and spans:
            self._range = self._full
            self._apply_range(None, reset_y=True)
            self.time_range_changed.emit(*self._range)
        else:
            self._apply_range(None, reset_y=True)

    def set_time_range(self, t0: float, t1: float) -> None:
        """Show [t0, t1] on every canvas and emit time_range_changed once."""
        if not t1 > t0:
            raise ValueError(f"time range must have t1 > t0, got ({t0}, {t1})")
        self._range = (float(t0), float(t1))
        self._apply_range(None, reset_y=True)
        self.time_range_changed.emit(*self._range)

    def time_range(self) -> tuple[float, float]:
        return self._range

    def fit_all(self) -> None:
        """Zoom the time panels to the whole span of their signals; nothing (and no
        time_range_changed) when there is no time panel."""
        if self._has_time_panel():
            self.set_time_range(*self._full)

    def clear(self) -> None:
        self._clear_panels()
        self._specs = []
        self._highlight = None

    # ── Building ─────────────────────────────────────────────────────────

    def _build_panel(self, index: int) -> _Panel:
        """Create the widget for panel `index` and put it into layout slot `index`."""
        spec = self._specs[index]
        signals: list[Signal] = []
        for ref in spec.signals:
            try:
                signals.append(self._resolve(ref))
            except KeyError:
                return self._insert(index, self._notice(f"signal not in this log: {ref}"))
        labels = spec.labels if len(spec.labels) == len(spec.signals) else spec.signals

        canvas = self._backend.FigureCanvasSpectra(*_CANVAS_SIZE)
        if hasattr(canvas.surface, "set_theme"):
            canvas.surface.set_theme("night")
        axes = canvas.axes()
        for sig, label in zip(signals, labels, strict=True):
            axes.line(sig.t, sig.y, label=label)  # numpy arrays go straight to Spectra
        axes.set_ylabel(spec.ylabel)
        axes.show_legend(len(signals) > 1)
        ylim = _y_limits(signals)
        if (
            spec.x == "time"
            and self._highlight is not None
            and self._highlight[1] > self._highlight[0]
        ):
            _shade(axes, self._highlight[0], self._highlight[1], *ylim)
        # Explicit y limits: with the shading bar on the axes Spectra's autoscale misbehaves.
        axes.set_ylim(*ylim)
        spans = [(float(s.t[0]), float(s.t[-1])) for s in signals if len(s.t)]
        axes.set_xlim(*(self._range if spec.x == "time" else _span_of(spans)))
        panel = _Panel(canvas, axes, ylim, spans=spans, x=spec.x)
        canvas.surface.set_on_view_changed(
            lambda x0, x1, _y0, _y1, p=panel: self._on_view(p, x0, x1)
        )
        return self._insert(index, panel)

    def _insert(self, index: int, panel: _Panel) -> _Panel:
        self._layout.insertWidget(index, panel.widget, 1)
        return panel

    @staticmethod
    def _notice(text: str) -> _Panel:
        label = QLabel(text)
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        label.setStyleSheet(
            f"background-color: {theme.BG_APP}; color: {theme.TEXT_SECONDARY}; "
            "font-size: 13px; padding: 16px;"
        )
        return _Panel(label)

    def _has_time_panel(self) -> bool:
        return any(spec.x == "time" for spec in self._specs)

    def _time_span(self) -> tuple[float, float]:
        return _span_of([s for p in self._panels if p.x == "time" for s in p.spans])

    def _label_time_axis(self) -> None:
        """The time label goes under the last time canvas only; a lag or frequency canvas
        always carries its own label (a notice panel has no axes)."""
        real = [p for p in self._panels if p.axes is not None]
        time_panels = [p for p in real if p.x == "time"]
        for panel in real:
            if panel.x != "time":
                panel.axes.set_xlabel(_X_LABELS[panel.x])
            else:
                panel.axes.set_xlabel(_X_LABELS["time"] if panel is time_panels[-1] else "")

    # ── Linking ──────────────────────────────────────────────────────────

    def _apply_range(self, source: _Panel | None, reset_y: bool) -> None:
        """Push self._range to every canvas except `source`, without echoing it back."""
        self._syncing = True
        try:
            for panel in self._panels:
                if panel.axes is None or panel is source or panel.x != "time":
                    continue
                panel.axes.set_xlim(*self._range)
                if reset_y and panel.ylim is not None:
                    panel.axes.set_ylim(*panel.ylim)
                panel.widget.draw_idle()
        finally:
            self._syncing = False

    def _on_view(self, panel: _Panel, x0: float, x1: float) -> None:
        """Spectra reports a view change on one canvas (user zoom or pan, or our own set)."""
        panel.view = (x0, x1)
        if panel.x != "time" or self._syncing:
            return
        if np.allclose(self._range, (x0, x1), rtol=_SAME_RANGE_RTOL, atol=0.0):
            return  # the echo of a range we already hold
        self._range = (float(x0), float(x1))
        self._apply_range(panel, reset_y=False)
        self.time_range_changed.emit(*self._range)

    # ── Teardown ─────────────────────────────────────────────────────────

    def _discard(self, panel: _Panel) -> None:
        widget = panel.widget
        if panel.axes is not None:
            widget._timer.stop()  # no more renders against a closing surface
            widget.surface.set_on_view_changed(None)
            widget.surface.close()
        self._layout.removeWidget(widget)
        widget.hide()
        widget.setParent(None)
        widget.deleteLater()

    def _clear_panels(self) -> None:
        for panel in self._panels:
            self._discard(panel)
        self._panels = []
