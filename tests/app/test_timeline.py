from __future__ import annotations

import time
from dataclasses import replace

import pytest
from PySide6.QtCore import QPoint, Qt
from PySide6.QtWidgets import QWidget

from spectra_flight.app.timeline import TimelineWidget, mode_color
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import Results
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui

_MODE_Y = 12  # inside the mode band of the strip
_SPAN = 1000


@pytest.fixture(scope="module")
def results() -> Results:
    return analyze_log(quad_hover_log(duration_s=120.0))[0]


@pytest.fixture
def timeline(qtbot, results):
    widget = TimelineWidget()
    qtbot.addWidget(widget)
    widget.resize(_SPAN + 16, 400)
    widget.show()
    widget.set_results(results)
    return widget


def test_time_and_x_are_inverse_and_clamped(timeline):
    strip = timeline.strip
    assert strip.time_to_x(0.0) == pytest.approx(8.0)
    assert strip.time_to_x(120.0) == pytest.approx(strip.width() - 8.0)
    for t in (0.0, 5.0, 60.0, 119.5):
        assert strip.x_to_time(strip.time_to_x(t)) == pytest.approx(t)
    assert strip.x_to_time(-50) == 0.0
    assert strip.x_to_time(strip.width() + 50) == 120.0


def test_click_on_a_mode_segment_emits_a_time_inside_it(qtbot, timeline, results):
    seg = next(s for s in results.segments if s.kind == "mode" and s.name == "AUTO_MISSION")
    x = round(timeline.strip.time_to_x((seg.t0 + seg.t1) / 2))
    with qtbot.waitSignal(timeline.time_selected) as blocker:
        qtbot.mouseClick(timeline.strip, Qt.MouseButton.LeftButton, pos=QPoint(x, _MODE_Y))
    t = blocker.args[0]
    assert seg.t0 < t < seg.t1
    assert t == pytest.approx((seg.t0 + seg.t1) / 2, abs=120.0 / _SPAN)


def test_drag_emits_an_ordered_range_in_either_direction(qtbot, timeline):
    strip = timeline.strip
    x_a, x_b = round(strip.time_to_x(80.0)), round(strip.time_to_x(30.0))
    got = []
    timeline.range_selected.connect(lambda a, b: got.append((a, b)))
    clicked = []
    timeline.time_selected.connect(clicked.append)
    qtbot.mousePress(strip, Qt.MouseButton.LeftButton, pos=QPoint(x_a, _MODE_Y))
    qtbot.mouseMove(strip, QPoint((x_a + x_b) // 2, _MODE_Y))
    qtbot.mouseMove(strip, QPoint(x_b, _MODE_Y))
    qtbot.mouseRelease(strip, Qt.MouseButton.LeftButton, pos=QPoint(x_b, _MODE_Y))
    assert len(got) == 1 and clicked == []
    t0, t1 = got[0]
    assert t0 < t1
    assert t0 == pytest.approx(30.0, abs=0.2)
    assert t1 == pytest.approx(80.0, abs=0.2)


def test_a_one_pixel_wobble_is_still_a_click(qtbot, timeline):
    strip = timeline.strip
    ranges = []
    timeline.range_selected.connect(lambda a, b: ranges.append((a, b)))
    with qtbot.waitSignal(timeline.time_selected):
        qtbot.mousePress(strip, Qt.MouseButton.LeftButton, pos=QPoint(300, _MODE_Y))
        qtbot.mouseMove(strip, QPoint(301, _MODE_Y))
        qtbot.mouseRelease(strip, Qt.MouseButton.LeftButton, pos=QPoint(301, _MODE_Y))
    assert ranges == []


def test_bracket_follows_set_view_range_and_is_painted(timeline):
    strip = timeline.strip
    plain = strip.grab().toImage()
    timeline.set_view_range(20.0, 40.0)
    assert strip.view_range() == (20.0, 40.0)
    marked = strip.grab().toImage()
    assert marked != plain
    x0 = round(strip.time_to_x(20.0))
    pixels = [marked.pixelColor(x, 40) for x in (x0 - 1, x0, x0 + 1)]
    assert any(c.blue() > c.red() + 40 for c in pixels)  # the bracket's blue edge
    timeline.set_view_range(50.0, 60.0)
    assert strip.view_range() == (50.0, 60.0)


def test_table_rows_match_the_events(timeline, results):
    model = timeline.model
    assert model.rowCount() == len(results.events) == 6
    for row, event in enumerate(results.events):
        assert model.index(row, 0).data() == f"{event['t']:.1f}"
        assert model.index(row, 1).data() == event["kind"]
        assert model.index(row, 2).data() == event["text"]


def test_clicking_a_row_emits_its_time(qtbot, timeline, results):
    row = next(i for i, e in enumerate(results.events) if e["text"] == "AUTO_MISSION")
    with qtbot.waitSignal(timeline.time_selected) as blocker:
        timeline.table.clicked.emit(timeline.model.index(row, 2))
    assert blocker.args[0] == results.events[row]["t"]


def test_messages_show_their_level_in_the_kind_column(timeline, results):
    events = [
        *results.events,
        {"t": 70.0, "kind": "message", "text": "Low battery", "level": "error"},
    ]
    timeline.set_results(replace(results, events=events))
    assert timeline.model.index(len(events) - 1, 1).data() == "message (error)"


def test_a_collapsed_message_shows_its_count_and_draws_a_span(timeline, results):
    run = {"t": 20.0, "kind": "message", "text": "NTRIP: timeout", "level": "warning",
           "count": 184, "t_last": 80.0}
    plain = {"t": 90.0, "kind": "message", "text": "once", "level": "warning"}
    timeline.set_results(replace(results, events=[run, plain]))
    assert timeline.model.index(0, 1).data() == "message (warning) x184"
    assert timeline.model.index(1, 1).data() == "message (warning)"
    strip = timeline.strip
    image = strip.grab().toImage()
    y = 48 + 18 - 1  # bottom row of the tick band
    middle = image.pixelColor(round(strip.time_to_x(50.0)), y)
    outside = image.pixelColor(round(strip.time_to_x(100.0)), y)
    assert middle.red() > 200 and middle.blue() < 80  # the warning colour along the span
    assert outside == strip.palette().base().color()  # plain background beyond the last occurrence


def test_two_thousand_events_paint_quickly_and_fill_the_table(timeline, results):
    events = [
        {
            "t": i * 0.06,
            "kind": "message",
            "text": f"m{i}",
            "level": "warning" if i % 2 else "error",
        }
        for i in range(2000)
    ]
    timeline.set_results(replace(results, events=events))
    start = time.perf_counter()
    timeline.strip.grab()
    assert time.perf_counter() - start < 1.0
    assert timeline.model.rowCount() == 2000
    assert timeline.strip.findChildren(QWidget) == []  # ticks are painted, not widgets


def test_zero_events_and_an_abnormal_end_paint(timeline, results):
    end = type(results.segments[0])("abnormal_end", "crash", 100.0, 110.0)
    timeline.set_results(replace(results, events=[], segments=[*results.segments, end]))
    image = timeline.strip.grab().toImage()
    shaded = image.pixelColor(round(timeline.strip.time_to_x(105.0)), 3)
    plain = image.pixelColor(round(timeline.strip.time_to_x(90.0)), 3)
    # Red shading shifts the pixel strongly toward red over either dark or light backgrounds.
    assert (shaded.red() - shaded.green()) > (plain.red() - plain.green()) + 30
    assert timeline.model.rowCount() == 0


def test_clear_empties_everything_and_ignores_clicks(qtbot, timeline):
    timeline.clear()
    assert timeline.model.rowCount() == 0
    seen = []
    timeline.time_selected.connect(seen.append)
    qtbot.mouseClick(timeline.strip, Qt.MouseButton.LeftButton, pos=QPoint(200, _MODE_Y))
    assert seen == []


def test_mode_colors_are_stable_per_name():
    assert mode_color("POSCTL") == mode_color("POSCTL")
    assert len({mode_color(n).name() for n in ("POSCTL", "AUTO_MISSION", "ALTCTL", "RTL")}) > 1


def test_the_kind_column_fits_a_level_and_a_count(timeline, results):
    run = {"t": 20.0, "kind": "message", "text": "NTRIP", "level": "warning",
           "count": 1234, "t_last": 80.0}
    timeline.set_results(replace(results, events=[run]))
    needed = timeline.table.fontMetrics().horizontalAdvance("message (warning) x1234")
    assert timeline.table.columnWidth(1) >= needed
