from __future__ import annotations

import pytest
from PySide6.QtCore import Qt

from spectra_flight.app.findings_panel import NOT_APPLICABLE, FindingsPanel
from spectra_flight.engine.results import Finding, Results


def make_results(findings, not_applicable=(), summary=None) -> Results:
    return Results(
        log={"path": "x.ulg", "duration_s": 10.0, "start_time_utc": None},
        vehicle={},
        segments=[],
        findings=list(findings),
        plots=[],
        measures={},
        summary=summary or {},
        not_applicable=list(not_applicable),
    )


def finding(fid, job, level, title=None, **kw) -> Finding:
    return Finding(id=fid, job=job, level=level, title=title or fid, **kw)


@pytest.fixture
def panel(qtbot):
    p = FindingsPanel()
    qtbot.addWidget(p)
    return p


def top_rows(panel):
    model = panel.tree.model()
    return [model.index(r, 0) for r in range(model.rowCount())]


def children(panel, parent):
    model = panel.tree.model()
    return [model.index(r, 0, parent) for r in range(model.rowCount(parent))]


def text(index, column=0):
    return index.siblingAtColumn(column).data()


def test_groups_follow_job_order_and_skip_empty_jobs(panel):
    panel.set_results(
        make_results(
            [
                finding("a", "tuning", "pass"),
                finding("b", "summary", "info"),
                finding("c", "drag", "pass"),
            ]
        )
    )
    assert [text(i) for i in top_rows(panel)] == ["Summary", "Tuning", "Drag"]


def test_model_group_follows_drag(panel):
    panel.set_results(
        make_results([finding("m", "model", "info"), finding("d", "drag", "info"),
                      finding("s", "summary", "info")])
    )
    assert [text(i) for i in top_rows(panel)] == ["Summary", "Drag", "Model"]


def test_group_shows_worst_level_and_children_sort_failures_first(panel):
    panel.set_results(
        make_results(
            [
                finding("p", "tuning", "pass", "p"),
                finding("w", "tuning", "warning", "w"),
                finding("f", "tuning", "fail", "f"),
                finding("i", "tuning", "info", "i"),
            ]
        )
    )
    (group,) = top_rows(panel)
    assert text(group, 1) == "fail"
    assert [text(c) for c in children(panel, group)] == ["f", "w", "i", "p"]
    assert [text(c, 1) for c in children(panel, group)] == ["fail", "warning", "info", "pass"]


def test_level_has_marker_and_word(panel):
    panel.set_results(make_results([finding("f", "tuning", "fail")]))
    (group,) = top_rows(panel)
    (child,) = children(panel, group)
    cell = child.siblingAtColumn(1)
    assert cell.data() == "fail"
    assert not cell.data(Qt.ItemDataRole.DecorationRole).isNull()


def test_value_and_limit_columns(panel):
    panel.set_results(
        make_results(
            [
                finding(
                    "a", "tuning", "warning", value=0.5, unit="rad/s", limit=0.4, limit_kind="max"
                ),
                finding("b", "tuning", "pass", value=12.0, unit="V", limit=10.0, limit_kind="min"),
                finding("c", "tuning", "info"),
            ]
        )
    )
    (group,) = top_rows(panel)
    rows = {text(c): (text(c, 2), text(c, 3)) for c in children(panel, group)}
    assert rows == {
        "a": ("0.5 rad/s", "<= 0.4 rad/s"),
        "b": ("12 V", ">= 10 V"),
        "c": ("", ""),
    }


def test_selection_emits_the_finding(panel, qtbot):
    target = finding("tuning.b", "tuning", "warning", "B")
    panel.set_results(make_results([finding("tuning.a", "tuning", "fail"), target]))
    with qtbot.waitSignal(panel.finding_selected) as blocker:
        assert panel.select_finding("tuning.b")
    assert blocker.args == [target]
    assert not panel.select_finding("nope")


def test_clicking_a_group_or_not_applicable_row_emits_nothing(panel):
    panel.set_results(
        make_results(
            [finding("a", "tuning", "pass")],
            not_applicable=[{"analyzer": "crash", "reason": "no crash topics"}],
        )
    )
    emitted = []
    panel.finding_selected.connect(emitted.append)
    for group in top_rows(panel):
        panel.tree.setCurrentIndex(group)
        if text(group) == NOT_APPLICABLE:
            for child in children(panel, group):
                panel.tree.setCurrentIndex(child)
    assert emitted == []


def test_not_applicable_group_is_last_with_reasons(panel):
    panel.set_results(
        make_results(
            [finding("a", "tuning", "pass"), finding("s", "summary", "pass")],
            not_applicable=[
                {"analyzer": "crash", "reason": "no crash topics"},
                {"analyzer": "drag", "reason": "not a fixed wing"},
            ],
        )
    )
    last = top_rows(panel)[-1]
    assert text(last) == NOT_APPLICABLE
    assert [text(c) for c in children(panel, last)] == [
        "crash: no crash topics",
        "drag: not a fixed wing",
    ]


def test_no_not_applicable_group_without_entries(panel):
    panel.set_results(make_results([finding("a", "tuning", "pass")]))
    assert NOT_APPLICABLE not in [text(i) for i in top_rows(panel)]


def test_summary_block_lists_label_value_unit(panel):
    panel.show()
    panel.set_results(
        make_results(
            [],
            summary={
                "duration": {"label": "Flight time", "value": 61.25, "unit": "s"},
                "fw": {"label": "Firmware", "value": "v1.14.0", "unit": ""},
            },
        )
    )
    form = panel._summary_form
    pairs = [
        (
            form.itemAt(r, form.ItemRole.LabelRole).widget().text(),
            form.itemAt(r, form.ItemRole.FieldRole).widget().text(),
        )
        for r in range(form.rowCount())
    ]
    assert pairs == [("Flight time:", "61.25 s"), ("Firmware:", "v1.14.0")]
    assert panel._summary_box.isVisible()


def test_set_results_replaces_previous_content(panel):
    summary = {"k": {"label": "K", "value": 1, "unit": ""}}
    panel.set_results(make_results([finding("a", "tuning", "fail")], summary=summary))
    panel.set_results(make_results([finding("b", "summary", "pass")]))
    assert [text(i) for i in top_rows(panel)] == ["Summary"]
    assert panel._summary_form.rowCount() == 0
    assert not panel.select_finding("a")


def _crowded_results():
    words = "accelerometer clipping; estimator resets; gps quality; rc link " * 7
    summary = {
        f"k{i}": {"label": f"Row {i}", "value": float(i) + 0.5, "unit": "m"} for i in range(14)
    }
    summary["not_checked"] = {"label": "Not checked (data missing)", "value": words[:400]}
    findings = [finding(f"f{i}", "summary", "info") for i in range(20)]
    return make_results(findings, summary=summary)


def test_a_long_summary_value_does_not_widen_the_panel(qtbot, panel):
    panel.set_results(_crowded_results())
    panel.resize(420, 800)
    panel.show()
    qtbot.waitExposed(panel)
    assert panel.minimumSizeHint().width() < 520
    assert panel.width() == 420  # the layout did not force it wider
    row = panel._summary_form.itemAt(14, panel._summary_form.ItemRole.FieldRole).widget()
    assert row.wordWrap() and len(row.text()) == 400


def test_the_summary_is_capped_and_the_tree_gets_the_larger_share(qtbot, panel):
    panel.set_results(_crowded_results())
    panel.resize(420, 900)
    panel.show()
    qtbot.waitExposed(panel)
    summary_h = panel._summary_scroll.height()
    assert summary_h <= panel.height() // 3 + 2
    assert panel.tree.height() > 1.5 * summary_h
    bar = panel._summary_scroll.verticalScrollBar()
    assert bar.maximum() > 0  # the rest of the summary scrolls


def test_tuning_findings_are_grouped_by_loop(panel):
    panel.set_results(
        make_results(
            [
                finding("tuning.oscillation.roll", "tuning", "pass", "osc"),
                finding("tuning.rate.roll.tracking", "tuning", "pass", "track"),
                finding("tuning.extra.x", "tuning", "pass", "extra"),
            ]
        )
    )
    (tuning,) = top_rows(panel)
    groups = children(panel, tuning)
    assert [text(g) for g in groups] == ["Rate", "Oscillation", "Extra"]
    assert [text(c) for c in children(panel, groups[0])] == ["track"]
    assert [text(c) for c in children(panel, groups[1])] == ["osc"]


def test_axes_keep_their_natural_order_within_a_group(panel):
    # The engine sorts by id (alphabetical: pitch, roll, yaw); the tree reads roll, pitch, yaw
    # and north, east, down, then anything else, failures still first.
    ids = sorted([
        "tuning.rate.yaw.tracking", "tuning.rate.pitch.tracking", "tuning.rate.roll.tracking",
        "tuning.rate.pitch.step", "tuning.velocity.down.tracking", "tuning.velocity.east.tracking",
        "tuning.velocity.north.tracking", "tuning.oscillation.motors", "tuning.oscillation.yaw",
        "tuning.oscillation.roll", "tuning.limits.torque", "tuning.limits.integrator.yaw",
        "tuning.limits.integrator.roll", "tuning.limits.motors",
    ])
    found = [finding(fid, "tuning", "info") for fid in ids]
    found.append(finding("tuning.rate.yaw.step", "tuning", "warning"))
    panel.set_results(make_results(found))
    (tuning,) = top_rows(panel)
    groups = {text(g): [text(c) for c in children(panel, g)] for g in children(panel, tuning)}
    assert groups["Rate"] == [
        "tuning.rate.yaw.step", "tuning.rate.roll.tracking", "tuning.rate.pitch.step",
        "tuning.rate.pitch.tracking", "tuning.rate.yaw.tracking",
    ]
    assert groups["Velocity"] == [
        "tuning.velocity.north.tracking", "tuning.velocity.east.tracking",
        "tuning.velocity.down.tracking",
    ]
    assert groups["Oscillation"] == [
        "tuning.oscillation.roll", "tuning.oscillation.yaw", "tuning.oscillation.motors",
    ]
    assert groups["Limits"] == [
        "tuning.limits.integrator.roll", "tuning.limits.integrator.yaw", "tuning.limits.motors",
        "tuning.limits.torque",
    ]


def test_group_rows_show_the_worst_level(panel):
    panel.set_results(
        make_results(
            [
                finding("tuning.rate.roll.tracking", "tuning", "pass"),
                finding("tuning.rate.roll.step", "tuning", "warning"),
                finding("tuning.noise.yaw", "tuning", "pass"),
            ]
        )
    )
    (tuning,) = top_rows(panel)
    rate, noise = children(panel, tuning)
    assert text(rate, 1) == "warning"
    assert text(noise, 1) == "pass"
    assert text(tuning, 1) == "warning"
    assert [text(c, 1) for c in children(panel, rate)] == ["warning", "pass"]


def test_first_needing_attention_finds_a_nested_failure(panel, qtbot):
    panel.set_results(
        make_results(
            [
                finding("tuning.rate.roll.step", "tuning", "warning"),
                finding("tuning.limits.motors", "tuning", "fail"),
            ]
        )
    )
    assert panel.first_needing_attention().id == "tuning.limits.motors"
    with qtbot.waitSignal(panel.finding_selected):
        assert panel.select_finding("tuning.limits.motors")


def test_summary_findings_stay_one_level_deep(panel):
    panel.set_results(make_results([finding("summary.flight.time", "summary", "info")]))
    (summary,) = top_rows(panel)
    (child,) = children(panel, summary)
    assert panel.tree.model().rowCount(child) == 0


def test_crash_findings_preserve_ranked_investigation_order(panel):
    """Review Focus 5: FindingsPanel displays crash findings in investigation order
    (onset -> ranked suspects -> timeline -> ruled_out), not alphabetically by finding id."""
    res = make_results([
        finding("crash.ruled_out", "crash", "info", "Ruled out"),
        finding("crash.timeline", "crash", "info", "Timeline"),
        finding("crash.suspect.battery_sag", "crash", "fail", "Battery sag (strong)"),
        finding("crash.suspect.vibration_imu", "crash", "fail", "Vibration (strong)"),
        finding("crash.onset", "crash", "fail", "Crash onset"),
    ])
    res.crash = {
        "detected": True,
        "suspects": [
            {"key": "vibration_imu", "rank": 1, "status": "strong"},
            {"key": "battery_sag", "rank": 2, "status": "strong"},
        ],
    }
    panel.set_results(res)
    (crash_group,) = top_rows(panel)
    assert text(crash_group) == "Crash"
    assert text(crash_group, 1) == "fail"
    assert [text(c) for c in children(panel, crash_group)] == [
        "Crash onset",
        "Vibration (strong)",
        "Battery sag (strong)",
        "Timeline",
        "Ruled out",
    ]
