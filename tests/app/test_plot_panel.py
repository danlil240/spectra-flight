from __future__ import annotations

import gc

import numpy as np
import pytest
from PySide6.QtCore import QCoreApplication, QEvent
from PySide6.QtWidgets import QLabel

from spectra_flight.app import plot_panel
from spectra_flight.app.plot_panel import PlotView
from spectra_flight.engine.results import PlotPanel, PlotSpec
from spectra_flight.engine.signals import Signal
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui

SP = "vehicle_rates_setpoint.roll"
MEAS = "vehicle_angular_velocity.xyz[0]"
VOLT = "battery_status.voltage_v"
DURATION = 120.0


@pytest.fixture(scope="module")
def log():
    return quad_hover_log(duration_s=DURATION)


def three_panel_spec(window=(30.0, 40.0)) -> PlotSpec:
    return PlotSpec(
        id="t",
        job="tuning",
        title="Roll rate",
        panels=[
            PlotPanel("rad/s", [SP, MEAS], ["setpoint", "measured"]),
            PlotPanel("rad/s", [MEAS]),
            PlotPanel("V", [VOLT]),
        ],
        window=window,
    )


@pytest.fixture
def view(qtbot, log, spectra_backend):
    v = PlotView(log.signal)
    qtbot.addWidget(v)
    v.resize(900, 700)
    v.show()
    return v


def canvases(view, backend):
    return view.findChildren(backend.FigureCanvasSpectra)


def render(view):
    """Render every canvas once so Spectra reports its view, as the timer would."""
    for panel in view._panels:
        if panel.axes is not None:
            panel.widget._render_frame()
    QCoreApplication.processEvents()


def settle_deletes():
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_three_panel_spec_builds_three_canvases(view, spectra_backend):
    view.show_plot(three_panel_spec())
    assert len(canvases(view, spectra_backend)) == 3


def test_set_time_range_reaches_every_canvas(view):
    view.show_plot(three_panel_spec())
    view.set_time_range(10.0, 20.0)
    render(view)
    assert view.time_range() == (10.0, 20.0)
    for panel in view._panels:
        assert panel.view == pytest.approx((10.0, 20.0), abs=1e-4)


def test_user_zoom_on_one_canvas_moves_the_others(view):
    view.show_plot(three_panel_spec())
    render(view)
    top = view._panels[0].widget
    cx, cy = top.surface.width / 2, top.surface.height / 2
    top.surface.mouse_move(cx, cy)
    for _ in range(3):
        top.surface.scroll(0.0, 1.0, cx, cy)
    for _ in range(30):  # let the zoom easing settle
        top.surface.update(1 / 60)
        render(view)
    start = (27.5, 42.5)
    top_view = view._panels[0].view
    assert top_view != pytest.approx(start)  # the zoom really changed the view
    for panel in view._panels[1:]:
        assert panel.view == pytest.approx(top_view, abs=1e-3)
    assert view.time_range() == pytest.approx(top_view, abs=1e-3)


def test_show_plot_zooms_to_the_window_padded_by_a_quarter(view):
    view.show_plot(three_panel_spec(window=(30.0, 40.0)), highlight=(30.0, 40.0))
    render(view)
    assert view.time_range() == (27.5, 42.5)
    for panel in view._panels:
        assert panel.view == pytest.approx((27.5, 42.5), abs=1e-4)


def test_show_plot_without_window_covers_the_whole_signal_span(view, log):
    view.show_plot(three_panel_spec(window=None))
    t0 = min(log.signal(r).t[0] for r in (SP, MEAS, VOLT))
    t1 = max(log.signal(r).t[-1] for r in (SP, MEAS, VOLT))
    assert view.time_range() == (t0, t1)


def test_fit_all_returns_to_the_whole_log(view):
    view.show_plot(three_panel_spec())
    whole = (view._full[0], view._full[1])
    view.fit_all()
    assert view.time_range() == whole
    assert whole[1] > 100.0


def test_unknown_reference_shows_a_notice_instead_of_raising(view, spectra_backend):
    spec = PlotSpec(
        "t", "tuning", "x", [PlotPanel("rad/s", [SP]), PlotPanel("m", ["nope_topic.field"])]
    )
    view.show_plot(spec)
    assert len(canvases(view, spectra_backend)) == 1
    notices = [lbl.text() for lbl in view.findChildren(QLabel)]
    assert notices == ["signal not in this log: nope_topic.field"]


def test_fifty_show_plots_leave_only_the_current_canvases(view, spectra_backend):
    from spectra._embed import EmbedSurface

    for _ in range(50):
        view.show_plot(three_panel_spec(), highlight=(30.0, 40.0))
    settle_deletes()
    gc.collect()
    assert len(canvases(view, spectra_backend)) == 3
    live = [o for o in gc.get_objects() if isinstance(o, EmbedSurface) and o.is_valid]
    assert len(live) == 3


def test_time_range_changed_is_emitted_once_per_programmatic_change(view, qtbot):
    view.show_plot(three_panel_spec())
    render(view)
    emitted: list[tuple[float, float]] = []
    view.time_range_changed.connect(lambda a, b: emitted.append((a, b)))
    view.set_time_range(10.0, 20.0)
    render(view)  # Spectra echoes the new view back from every canvas: no further emissions
    render(view)
    assert emitted == [(10.0, 20.0)]
    view.show_plot(three_panel_spec())
    render(view)
    assert emitted == [(10.0, 20.0), (27.5, 42.5)]


def test_set_time_range_rejects_an_empty_range(view):
    view.show_plot(three_panel_spec())
    with pytest.raises(ValueError):
        view.set_time_range(5.0, 5.0)


def test_add_signal_appends_to_the_last_panel(view, spectra_backend):
    view.show_plot(three_panel_spec())
    before = view.time_range()
    view.add_signal(SP)
    assert len(canvases(view, spectra_backend)) == 3
    assert view._specs[-1].signals == [VOLT, SP]
    assert view.time_range() == before


def test_add_signal_to_an_empty_view_starts_a_panel(view, spectra_backend):
    view.add_signal(MEAS)
    assert len(canvases(view, spectra_backend)) == 1
    view.add_signal("nope.field")
    texts = [lbl.text() for lbl in view.findChildren(QLabel)]
    assert texts == ["signal not in this log: nope.field"]


def test_clear_removes_every_panel(view, spectra_backend):
    view.show_plot(three_panel_spec())
    view.clear()
    settle_deletes()
    assert canvases(view, spectra_backend) == []


def test_large_signals_are_passed_as_arrays(view):
    n = 500_000
    t = np.linspace(0.0, 1800.0, n)
    big = Signal("big", t, np.sin(t))
    v = PlotView(lambda ref: big)
    view.layout().addWidget(v)  # parented, so the fixture's widget owns it
    v.show_plot(PlotSpec("b", "tuning", "b", [PlotPanel("x", ["big"])]))
    assert v.time_range() == (0.0, 1800.0)


def test_y_limits_pad_five_percent_and_ignore_nan():
    sig = Signal("a", np.arange(4.0), np.array([0.0, np.nan, 10.0, 5.0]))
    assert plot_panel._y_limits([sig]) == (-0.5, 10.5)
    flat = Signal("b", np.arange(3.0), np.full(3, 2.0))
    assert plot_panel._y_limits([flat]) == (1.0, 3.0)


class _FakeBar:
    def __init__(self):
        self.calls = {}

    def __getattr__(self, name):
        return lambda *a: self.calls.__setitem__(name, a)


class _FakeAxes:
    def __init__(self):
        self.bar_args = None
        self.series = _FakeBar()

    def bar(self, positions, heights):
        self.bar_args = (positions, heights)
        return self.series


@pytest.mark.parametrize("lo, hi", [(15.0, 16.5), (-3.0, 4.0), (-17.0, -15.0)])
def test_shade_covers_the_range_and_never_puts_the_baseline_above_zero(lo, hi):
    # Spectra draws nothing for a bar baseline above zero (battery voltage panels).
    axes = _FakeAxes()
    plot_panel._shade(axes, 3.0, 6.0, lo, hi)
    baseline = axes.series.calls["set_bar_baseline"][0]
    height = axes.bar_args[1][0]
    assert baseline <= 0.0
    assert baseline <= lo
    assert baseline + height == pytest.approx(hi)
    assert axes.bar_args[0] == [4.5]
    assert axes.series.calls["set_bar_width"] == (3.0,)


def test_add_signal_to_an_empty_view_fits_the_signal_and_emits_once(view, log):
    emitted: list[tuple[float, float]] = []
    view.time_range_changed.connect(lambda a, b: emitted.append((a, b)))
    view.add_signal(MEAS)
    render(view)
    sig = log.signal(MEAS)
    assert view.time_range() == (sig.t[0], sig.t[-1])
    assert emitted == [(sig.t[0], sig.t[-1])]
    assert view._panels[0].view == pytest.approx((sig.t[0], sig.t[-1]), abs=1e-3)


def test_programmatic_range_does_not_ease_through_intermediate_views(view):
    view.show_plot(three_panel_spec())
    render(view)
    emitted: list[tuple[float, float]] = []
    view.time_range_changed.connect(lambda a, b: emitted.append((a, b)))
    view.set_time_range(60.0, 80.0)
    for _ in range(30):
        for panel in view._panels:
            panel.widget.surface.update(1 / 60)
        render(view)
    assert emitted == [(60.0, 80.0)]
    for panel in view._panels:
        assert panel.view == pytest.approx((60.0, 80.0), abs=1e-3)


def test_backwards_highlight_is_not_shaded(view, monkeypatch):
    calls = []
    monkeypatch.setattr(plot_panel, "_shade", lambda *a: calls.append(a))
    view.show_plot(three_panel_spec(), highlight=(40.0, 30.0))
    assert calls == []


def test_time_label_moves_to_the_last_real_canvas_when_the_last_panel_is_a_notice(view):
    labels = []
    spec = PlotSpec("t", "tuning", "x", [PlotPanel("rad/s", [SP]), PlotPanel("m", ["no.pe"])])
    view.show_plot(spec)
    for panel in view._panels:
        if panel.axes is not None:
            panel.axes = type("A", (), {"set_xlabel": lambda self, t: labels.append(t)})()
    view._label_time_axis()
    assert labels == ["time since log start (s)"]


def _lag_spec(x="lag", window=(30.0, 40.0)) -> PlotSpec:
    return PlotSpec(
        "t", "tuning", "x",
        [PlotPanel("rad/s", [MEAS]), PlotPanel("-", ["derived:step"], x=x)],
        window=window,
    )


@pytest.fixture
def lag_view(qtbot, log, spectra_backend):
    lag = np.linspace(0.0, 0.5, 51)
    step = Signal("derived:step", lag, 1.0 - np.exp(-lag * 20.0))

    def resolve(ref):
        return step if ref == "derived:step" else log.signal(ref)

    v = PlotView(resolve)
    qtbot.addWidget(v)
    v.resize(900, 700)
    v.show()
    return v


def test_lag_panel_is_not_linked_to_the_time_range(lag_view):
    view = lag_view
    view.show_plot(_lag_spec())
    render(view)
    emitted = []
    view.time_range_changed.connect(lambda a, b: emitted.append((a, b)))
    view.set_time_range(10.0, 20.0)
    render(view)
    assert emitted == [(10.0, 20.0)]
    assert view._panels[0].view == pytest.approx((10.0, 20.0), abs=1e-4)
    assert view._panels[1].view == pytest.approx((0.0, 0.5), abs=1e-4)


def test_airspeed_panel_is_not_linked_to_time(lag_view):
    view = lag_view
    view.show_plot(_lag_spec(x="airspeed"))
    render(view)
    emitted = []
    view.time_range_changed.connect(lambda a, b: emitted.append((a, b)))
    view.set_time_range(10.0, 20.0)
    render(view)
    assert emitted == [(10.0, 20.0)]
    assert view._panels[0].view == pytest.approx((10.0, 20.0), abs=1e-4)
    assert view._panels[1].view == pytest.approx((0.0, 0.5), abs=1e-4)
    labels = []
    for panel in view._panels:
        panel.axes = type("A", (), {"set_xlabel": lambda self, t: labels.append(t)})()
    view._label_time_axis()
    assert labels == ["time since log start (s)", "airspeed (m/s)"]


def test_zooming_a_lag_panel_emits_no_time_range(lag_view):
    view = lag_view
    view.show_plot(_lag_spec())
    render(view)
    emitted = []
    view.time_range_changed.connect(lambda a, b: emitted.append((a, b)))
    before = view.time_range()
    view._on_view(view._panels[1], 0.1, 0.3)
    assert emitted == []
    assert view.time_range() == before


def test_each_panel_kind_gets_its_own_x_label(lag_view):
    view = lag_view
    spec = PlotSpec(
        "t", "tuning", "x",
        [
            PlotPanel("rad/s", [MEAS]),
            PlotPanel("rad/s", [MEAS]),
            PlotPanel("-", ["derived:step"], x="lag"),
            PlotPanel("-", ["derived:step"], x="frequency"),
        ],
    )
    view.show_plot(spec)
    labels = []
    for panel in view._panels:
        panel.axes = type("A", (), {"set_xlabel": lambda self, t: labels.append(t)})()
    view._label_time_axis()
    assert labels == ["", "time since log start (s)", "time after step (s)", "frequency (Hz)"]


def test_highlight_shades_time_panels_only(lag_view, monkeypatch):
    calls = []
    monkeypatch.setattr(plot_panel, "_shade", lambda *a: calls.append(a))
    lag_view.show_plot(_lag_spec(), highlight=(30.0, 40.0))
    assert len(calls) == 1


def test_show_plot_keeps_the_panel_x_and_the_window_ignores_lag_panels(lag_view):
    view = lag_view
    view.show_plot(_lag_spec(window=None))
    assert [p.x for p in view._specs] == ["time", "lag"]
    assert view._full[1] > 100.0  # the time span, not 0..0.5


def test_fit_all_leaves_lag_panels_alone(lag_view):
    view = lag_view
    view.show_plot(_lag_spec())
    render(view)
    view.fit_all()
    render(view)
    assert view._panels[1].view == pytest.approx((0.0, 0.5), abs=1e-4)


def test_add_signal_goes_to_a_time_panel(lag_view):
    view = lag_view
    view.show_plot(_lag_spec())
    view.add_signal(SP)
    assert [p.x for p in view._specs] == ["time", "lag"]
    assert view._specs[0].signals == [MEAS, SP]
    assert view._specs[1].signals == ["derived:step"]
    assert len(view._panels) == 2


def test_add_signal_creates_a_time_panel_when_only_lag_panels_exist(lag_view):
    view = lag_view
    view.show_plot(PlotSpec("t", "tuning", "x", [PlotPanel("-", ["derived:step"], x="lag")]))
    view.add_signal(MEAS)
    assert [p.x for p in view._specs] == ["lag", "time"]
    assert view._panels[1].x == "time"
    assert view._full[1] > 100.0


def _frequency_only_spec() -> PlotSpec:
    return PlotSpec(
        "noise", "tuning", "Roll gyro noise",
        [PlotPanel("dB", ["derived:step", "derived:step"], ["raw", "filtered"], x="frequency")],
        window=(30.0, 40.0),
    )


def test_a_frequency_only_plot_leaves_the_timeline_alone(lag_view):
    view = lag_view
    view.show_plot(three_panel_spec())
    view.set_time_range(10.0, 20.0)
    emitted = []
    view.time_range_changed.connect(lambda a, b: emitted.append((a, b)))
    view.show_plot(_frequency_only_spec())
    render(view)
    assert emitted == []
    assert view.time_range() == (10.0, 20.0)
    view.fit_all()
    render(view)
    assert emitted == []
    assert view.time_range() == (10.0, 20.0)
    assert view._panels[0].view == pytest.approx((0.0, 0.5), abs=1e-4)
