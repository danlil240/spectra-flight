"""Tests for obsidian dark theme, icons, welcome screen, KPI header, finding banner, and filters."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt, qInstallMessageHandler

from spectra_flight.app import icons, theme
from spectra_flight.app import window_help as help_module
from spectra_flight.app.findings_panel import FindingsPanel
from spectra_flight.app.header_bar import FindingBanner, FlightHeaderBar
from spectra_flight.app.timeline import TimelineWidget
from spectra_flight.app.welcome_view import (
    WelcomeView,
    clear_recent_logs,
    load_recent_logs,
    record_recent_log,
)
from spectra_flight.app.window_help import DOCS_BASE_URL, HELP_SECTIONS, AboutDialog, docs_url
from spectra_flight.engine.results import Finding, Results, Segment


def _sample_results(findings: list[Finding] | None = None) -> Results:
    return Results(
        log={"path": "flight_042.ulg", "duration_s": 185.0, "start_time_utc": None},
        vehicle={"class": "multicopter", "firmware": "v1.15.4", "hardware": "PX4_FMU_V6X"},
        segments=[
            Segment("armed", "armed", 10.0, 175.0),
            Segment("in_air", "in_air", 15.0, 170.0),
            Segment("mode", "POSCTL", 15.0, 90.0),
            Segment("mode", "AUTO_MISSION", 90.0, 170.0),
        ],
        findings=findings
        if findings is not None
        else [
            Finding(
                id="summary.vib",
                job="summary",
                level="fail",
                title="Vibration level",
                value=45.2,
                unit="m/s^2",
                limit=30.0,
                limit_kind="max",
                window=(50.0, 62.0),
                detail="Peak vibration exceeded 30 m/s^2 at 55.1 s.",
            ),
            Finding(
                id="tuning.rate.roll.tracking",
                job="tuning",
                level="warning",
                title="Roll rate tracking",
                value=0.18,
                unit="rad/s",
                limit=0.15,
                limit_kind="max",
                detail="Roll rate RMS error is slightly elevated.",
            ),
            Finding(
                id="tuning.rate.pitch.tracking",
                job="tuning",
                level="pass",
                title="Pitch rate tracking",
                value=0.05,
                unit="rad/s",
                limit=0.15,
                limit_kind="max",
            ),
        ],
        plots=[],
        measures={},
        not_applicable=[],
        summary={
            "flight_time_s": {"label": "Flight time (in air)", "value": 155.0, "unit": "s"},
            "distance_m": {"label": "Distance flown", "value": 1420.0, "unit": "m"},
            "max_horizontal_speed_m_s": {
                "label": "Max horizontal speed",
                "value": 9.4,
                "unit": "m/s",
            },
            "max_altitude_m": {"label": "Max altitude", "value": 42.5, "unit": "m"},
        },
        events=[
            {"t": 10.0, "kind": "event", "text": "Armed"},
            {"t": 15.0, "kind": "mode", "text": "POSCTL"},
            {"t": 55.0, "kind": "message", "text": "High vibration", "level": "warning"},
            {"t": 90.0, "kind": "message", "text": "Sensor fail", "level": "error"},
        ],
    )


def test_obsidian_palette_and_icons(qtbot):
    pal = theme.build_palette()
    assert pal.window().color().lightness() < 30
    assert pal.base().color().lightness() < 40
    assert not icons.brand_pixmap(40).isNull()
    for name in (
        "open", "report", "diff", "model", "export",
        "fit", "external", "timeline", "signals", "help",
    ):
        assert not icons.icon(name).isNull()
    for level in ("fail", "warning", "info", "pass"):
        assert not icons.level_dot_icon(level).isNull()


def test_welcome_view_recent_logs_round_trip(qtbot, tmp_path):
    a = tmp_path / "flight_a.ulg"
    b = tmp_path / "flight_b.ulg"
    a.write_bytes(b"a")
    b.write_bytes(b"b")
    clear_recent_logs()
    assert load_recent_logs() == []

    record_recent_log(a)
    record_recent_log(b)
    assert load_recent_logs() == [b, a]

    welcome = WelcomeView()
    qtbot.addWidget(welcome)
    welcome.show()
    assert welcome._recent_card.isVisible()

    chosen: list[str] = []
    welcome.log_selected.connect(chosen.append)
    first_btn = welcome._recent_rows.itemAt(0).widget()
    first_btn.click()
    assert chosen == [str(b)]

    welcome.set_drag_active(True)
    assert welcome._drag_active is True
    welcome.set_drag_active(False)
    assert welcome._drag_active is False


def test_flight_header_bar_populates_verdict_and_kpis(qtbot):
    header = FlightHeaderBar()
    qtbot.addWidget(header)
    assert not header.isVisible()

    header.set_results(_sample_results())
    assert header.isVisible()
    assert header.title_label.text() == "flight_042.ulg"
    assert "1 Failure" in header.verdict_pill.text()
    assert header.kpi_time.value_label.text() == "2m 35s"
    assert header.kpi_distance.value_label.text() == "1.42 km"
    assert "9.4" in header.kpi_speed.value_label.text()
    assert "42.5" in header.kpi_fourth.value_label.text()

    clicked: list[str] = []
    header.checks_clicked.connect(lambda: clicked.append("checks"))
    header.vehicle_clicked.connect(lambda: clicked.append("vehicle"))
    header.model_clicked.connect(lambda: clicked.append("model"))
    header._checks_chip.click()
    header._vehicle_chip.click()
    header._model_chip.click()
    assert clicked == ["checks", "vehicle", "model"]

    header.clear()
    assert not header.isVisible()


def test_finding_banner_displays_metrics_and_detail(qtbot):
    banner = FindingBanner()
    qtbot.addWidget(banner)
    res = _sample_results()
    banner.set_finding(res.findings[0])
    assert banner.isVisible()
    assert banner.level_pill.text() == "FAIL"
    assert banner.title_label.text() == "Vibration level"
    assert "45.2 m/s^2" in banner.metrics_label.text()
    assert "Peak vibration" in banner.detail_label.text()
    assert banner.zoom_window_btn.isVisible()

    banner.set_finding(res.findings[1])  # no window
    assert not banner.zoom_window_btn.isVisible()

    banner.clear()
    assert not banner.isVisible()


def test_findings_panel_search_and_severity_chips_hide_rows_cleanly(qtbot):
    panel = FindingsPanel()
    qtbot.addWidget(panel)
    panel.set_results(_sample_results())

    model = panel.tree.model()
    assert model.rowCount() == 2  # Summary, Tuning

    # Filter to only failures: Summary stays visible, Tuning is hidden
    panel._level_buttons["fail"].click()
    assert not panel.tree.isRowHidden(0, model.index(-1, -1))
    assert panel.tree.isRowHidden(1, model.index(-1, -1))

    # Reset to All, search by text "pitch": Summary hidden, Tuning visible
    panel._level_buttons[None].click()
    panel.filter_edit.setText("pitch")
    assert panel.tree.isRowHidden(0, model.index(-1, -1))
    assert not panel.tree.isRowHidden(1, model.index(-1, -1))

    # Clear search: both groups visible again
    panel.filter_edit.setText("")
    assert not panel.tree.isRowHidden(0, model.index(-1, -1))
    assert not panel.tree.isRowHidden(1, model.index(-1, -1))


def test_timeline_event_filter_and_dark_strip_paint(qtbot):
    widget = TimelineWidget()
    qtbot.addWidget(widget)
    widget.setPalette(theme.build_palette())
    widget.resize(800, 320)
    widget.show()
    widget.set_results(_sample_results())
    widget.set_view_range(20.0, 80.0)

    # Painting in dark palette succeeds cleanly
    img = widget.strip.grab().toImage()
    assert img.width() == widget.strip.width()

    # Event filter hides rows without changing model rowCount
    assert widget.model.rowCount() == 4
    widget._set_event_filter("messages")
    assert widget.table.isRowHidden(0)
    assert widget.table.isRowHidden(1)
    assert not widget.table.isRowHidden(2)
    assert not widget.table.isRowHidden(3)
    widget._set_event_filter("flight")
    assert not widget.table.isRowHidden(0)
    assert not widget.table.isRowHidden(1)
    assert widget.table.isRowHidden(2)
    assert widget.table.isRowHidden(3)
    widget._set_event_filter("all")
    assert all(not widget.table.isRowHidden(r) for r in range(4))
    assert widget.model.index(0, 0).data(Qt.ItemDataRole.DisplayRole) == "10.0"


def test_modern_widgets_emit_no_stylesheet_parse_warnings(qtbot):
    warnings: list[str] = []

    def handler(_mode, _ctx, message: str) -> None:
        if "Could not parse stylesheet" in message:
            warnings.append(message)

    prev = qInstallMessageHandler(handler)
    try:
        theme.apply_theme(force=True)
        for widget in (
            WelcomeView(),
            FlightHeaderBar(),
            FindingBanner(),
            FindingsPanel(),
            AboutDialog(),
        ):
            qtbot.addWidget(widget)
            widget.show()
            widget.grab()
    finally:
        qInstallMessageHandler(prev)
    assert warnings == []


def test_help_docs_urls_about_dialog_and_gh_pages_anchors(qtbot, monkeypatch):
    assert docs_url() == DOCS_BASE_URL
    assert docs_url("crash") == f"{DOCS_BASE_URL}#crash"
    assert docs_url("#tuning") == f"{DOCS_BASE_URL}#tuning"

    opened: list[str] = []
    monkeypatch.setattr(
        help_module.QDesktopServices,
        "openUrl",
        staticmethod(lambda url: opened.append(url.toString()) or True),
    )
    assert help_module.open_docs()
    assert help_module.open_docs("model")
    assert opened == [DOCS_BASE_URL, f"{DOCS_BASE_URL}#model"]

    dlg = AboutDialog()
    qtbot.addWidget(dlg)
    dlg.docs_button.click()
    dlg.repo_button.click()
    assert opened[-2:] == [DOCS_BASE_URL, help_module.REPO_URL]

    # Every Help menu section anchor exists in docs/site/index.html
    site_html = (Path(__file__).resolve().parents[2] / "docs" / "site" / "index.html").read_text(
        encoding="utf-8"
    )
    for _label, anchor in HELP_SECTIONS:
        assert f'id="{anchor}"' in site_html, f"missing anchor #{anchor} in docs/site/index.html"
