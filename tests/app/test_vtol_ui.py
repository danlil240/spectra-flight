"""GUI tests for VTOL phase visualization in TimelineWidget and grouping in FindingsPanel."""

from __future__ import annotations

import pytest
from PySide6.QtCore import Qt

from spectra_flight.app.findings_panel import FindingsPanel
from spectra_flight.app.timeline import TimelineWidget
from spectra_flight.engine.pipeline import analyze_log
from tests.synth_vtol import vtol_flight_log

pytestmark = pytest.mark.gui


@pytest.fixture(scope="module")
def vtol_results():
    return analyze_log(vtol_flight_log(vtol_type="standard"))[0]


def test_timeline_paints_vtol_phase_colors(qtbot, vtol_results):
    widget = TimelineWidget()
    qtbot.addWidget(widget)
    widget.resize(1016, 400)
    widget.show()
    widget.set_results(vtol_results)

    img = widget.strip.grab().toImage()
    # Sample inside the lower half of _AIR_BAND (y = 32..44 -> y = 40)
    x_hover = round(widget.strip.time_to_x(25.0))
    x_trans = round(widget.strip.time_to_x(49.0))
    x_cruise = round(widget.strip.time_to_x(80.0))
    c_hover = img.pixelColor(x_hover, 40)
    c_trans = img.pixelColor(x_trans, 40)
    c_cruise = img.pixelColor(x_cruise, 40)

    # Hover = blue, transition = amber/orange, cruise = green
    assert c_hover.blue() > c_hover.green()
    assert c_trans.red() > c_trans.blue()
    assert c_cruise.green() > c_cruise.blue()


def test_findings_panel_groups_vtol_tuning_by_phase(qtbot, vtol_results):
    panel = FindingsPanel()
    qtbot.addWidget(panel)
    panel.set_results(vtol_results)

    model = panel.tree.model()
    tuning_item = None
    for row in range(model.rowCount()):
        item = model.item(row, 0)
        if item.text() == "Tuning":
            tuning_item = item
            break
    assert tuning_item is not None
    subgroups = [tuning_item.child(r, 0).text() for r in range(tuning_item.rowCount())]
    assert "Hover" in subgroups
    assert "Cruise" in subgroups
    assert "Transition" in subgroups
    # Every VTOL finding is selectable by id
    assert panel.select_finding("tuning.transition.front") is True
    assert panel.select_finding("tuning.hover.rate.roll.tracking") is True
    assert panel.select_finding("tuning.cruise.rate.roll.tracking") is True
    assert panel.tree.currentIndex().data(Qt.ItemDataRole.DisplayRole) is not None
