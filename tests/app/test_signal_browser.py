from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest
from PySide6.QtCore import QModelIndex, Qt

from spectra_flight.app.signal_browser import LOADING, SignalBrowser, plottable_fields, signal_ref
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui


@pytest.fixture(scope="module")
def log():
    base = quad_hover_log(duration_s=120.0)
    topics = dict(base.topics)
    topics[("battery_status", 1)] = dict(topics[("battery_status", 0)])  # a second instance
    odd = dict(topics[("vehicle_status", 0)])
    odd["_padding0"] = np.zeros(len(odd["timestamp"]), dtype=np.uint8)
    odd["label"] = np.array(["x"] * len(odd["timestamp"]))
    topics[("vehicle_status", 0)] = odd
    return replace(base, topics=topics, logged_topics=sorted(topics))


def immediate(refs, callback):
    callback()


@pytest.fixture
def browser(qtbot, log):
    widget = SignalBrowser(immediate)
    qtbot.addWidget(widget)
    widget.resize(300, 500)
    widget.show()
    widget.set_log(log)
    return widget


def top_index(browser: SignalBrowser, label: str) -> QModelIndex:
    model = browser.tree.model()
    for row in range(model.rowCount()):
        if model.index(row, 0).data() == label:
            return model.index(row, 0)
    raise AssertionError(f"{label} not listed")


def child_index(browser: SignalBrowser, parent: QModelIndex, label: str) -> QModelIndex:
    model = browser.tree.model()
    for row in range(model.rowCount(parent)):
        if model.index(row, 0, parent).data() == label:
            return model.index(row, 0, parent)
    raise AssertionError(f"{label} not listed")


def test_lists_every_logged_topic_with_instances(browser, log):
    labels = browser.visible_topics()
    assert "vehicle_angular_velocity" in labels
    assert "battery_status" in labels and "battery_status#1" in labels
    assert len(labels) == len(log.logged_topics)


def test_filter_narrows_topics_by_topic_or_field_substring(browser):
    browser.filter_edit.setText("BATTERY")  # case does not matter
    assert browser.visible_topics() == ["battery_status", "battery_status#1"]
    browser.filter_edit.setText("")
    assert len(browser.visible_topics()) > 5
    # a field name: topics whose fields are loaded and match stay (here after expanding)
    browser.tree.expand(top_index(browser, "battery_status"))
    browser.filter_edit.setText("voltage_v")
    assert "battery_status" in browser.visible_topics()
    assert "vehicle_angular_velocity" not in browser.visible_topics()


def test_expanding_loads_the_topic_through_the_loader_and_shows_loading_first(qtbot, log):
    pending = []
    widget = SignalBrowser(lambda refs, cb: pending.append((refs, cb)))
    qtbot.addWidget(widget)
    widget.set_log(log)
    index = top_index(widget, "vehicle_angular_velocity")
    model = widget.tree.model()
    assert model.index(0, 0, index).data() == LOADING  # the expand arrow's placeholder
    assert pending == []  # nothing loads until a topic is opened
    widget.tree.expand(index)
    assert len(pending) == 1
    refs, callback = pending[0]
    assert refs == ["vehicle_angular_velocity.timestamp"]
    assert model.index(0, 0, index).data() == LOADING  # still waiting
    callback()
    names = [model.index(r, 0, index).data() for r in range(model.rowCount(index))]
    assert "xyz[0]" in names and "xyz[2]" in names
    assert LOADING not in names
    widget.tree.collapse(index)
    widget.tree.expand(index)
    assert len(pending) == 1  # loaded once


def test_padding_text_and_time_base_fields_are_hidden(browser, log):
    fields = plottable_fields(log, "vehicle_status", 0)
    assert "_padding0" not in fields and "label" not in fields and "timestamp" not in fields
    assert "nav_state" in fields
    browser.tree.expand(top_index(browser, "vehicle_status"))
    assert browser.fields_of("vehicle_status") == fields


def test_activating_a_field_emits_its_reference(qtbot, browser):
    index = top_index(browser, "vehicle_angular_velocity")
    browser.tree.expand(index)
    child = child_index(browser, index, "xyz[1]")
    with qtbot.waitSignal(browser.signal_activated) as blocker:
        browser.tree.activated.emit(child)
    assert blocker.args == ["vehicle_angular_velocity.xyz[1]"]


def test_enter_on_a_field_of_a_second_instance_emits_the_hash_reference(qtbot, browser):
    index = top_index(browser, "battery_status#1")
    browser.tree.expand(index)
    browser.tree.setFocus()
    browser.tree.setCurrentIndex(child_index(browser, index, "voltage_v"))
    with qtbot.waitSignal(browser.signal_activated) as blocker:
        qtbot.keyClick(browser.tree, Qt.Key.Key_Return)
    assert blocker.args == ["battery_status#1.voltage_v"]


def test_activating_a_topic_row_emits_nothing(browser):
    seen = []
    browser.signal_activated.connect(seen.append)
    browser.tree.activated.emit(top_index(browser, "battery_status"))
    assert seen == []


def test_a_load_that_arrives_after_a_new_log_is_ignored(qtbot, log):
    pending = []
    widget = SignalBrowser(lambda refs, cb: pending.append(cb))
    qtbot.addWidget(widget)
    widget.set_log(log)
    widget.tree.expand(top_index(widget, "battery_status"))
    widget.set_log(None)
    pending[0]()  # late answer for the old log: no crash, nothing listed
    assert widget.visible_topics() == []


def test_signal_ref_format():
    assert signal_ref("battery_status", 0, "voltage_v") == "battery_status.voltage_v"
    assert signal_ref("battery_status", 2, "voltage_v") == "battery_status#2.voltage_v"
