# Engineer-First UI/UX Guidance & Propulsion Catalog Picker Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Upgrade `spectra-flight`'s desktop UX with engineer-grade guidance (welcome workflow cues, empty-state pane hints, header-chip action menus, Vehicle form guidance, offline Quick Guide) and a fast, spec-driven propulsion hardware picker (bench-combo quick-pick, spec-rich dropdowns, searchable/sortable `CatalogBrowserDialog`, and KPI physics preview).

**Architecture:** Five cohesive UI tasks built directly on the existing PySide6 obsidian theme (`theme.py`), `MainWindow` mixins, `VehicleFileForm`, `PropulsionBuilderWidget`, and offline `Catalog` / `solve_propulsion` APIs. Pure catalog formatting, combo power-pack resolution, and solver-backed compatibility helpers live alongside the new `CatalogBrowserDialog` in `src/spectra_flight/app/catalog_browser.py` so they are unit-tested independently before wiring into `PropulsionBuilderWidget`.

**Tech Stack:** Python 3.12, PySide6 (Qt 6.6+), PyYAML, pytest + pytest-qt (`qtbot`), ruff.

**Spec:** `docs/superpowers/specs/2026-12-04-ux-guidance-and-catalog-picker-design.md`

## Global Constraints

- **Offline-first:** Zero external network calls or forced browser launches; `F1` and toolbar `Help` open the offline `QuickGuideDialog`.
- **Zero Qt stylesheet parse warnings:** Every widget must pass `test_modern_widgets_emit_no_stylesheet_parse_warnings` (valid Qt 6 QSS properties only; no CSS `gap`, `box-shadow`, etc.).
- **Backward-compatible contracts:**
  - Preserve `MainWindow._message.text() == "Select a finding to see its plots."` when a log loads with no attention-needing findings.
  - Preserve `FlightHeaderBar` signals (`checks_clicked`, `vehicle_clicked`, `model_clicked`) and chip attributes (`_checks_chip`, `_vehicle_chip`, `_model_chip`).
  - Preserve `VehicleFileForm` field unit labels (`"Take-off mass [kg]"`, `"Front area [m²]"`, `"Propeller diameter [m]"`, `"Wing span [m]"`), `edits`, `type_combo`, `curve`, `positions`, `problems()`, `document()`, and `freeze_derived_values()`.
  - Preserve `PropulsionBuilderWidget` attributes (`motor_combo`, `esc_combo`, `prop_combo`, `batt_combo`, `cells_edit`, `voltage_edit`, `pusher_box`, `pusher_motor`, `pusher_esc`, `pusher_prop`, `pusher_count`, `preview_label`, `warning_label`, `freeze_btn`) and `preview_label.text()` strings (`"N"`, `"Pusher"`, `"No catalog components selected."`).
  - Preserve `window_help` exports (`DOCS_BASE_URL`, `REPO_URL`, `HELP_SECTIONS`, `docs_url`, `open_docs`, `AboutDialog`, `help_docs_action`).
- **Remote verification host (`AGENTS.md`):** Run lightweight `ruff` locally; sync modified files and run `pytest` on `user@192.168.0.74` (`C:\Users\user\projects\spectra-flight\.venv\Scripts\pytest.exe`).

## Review Focus

1. **Non-nominal bench test voltage (47.0 V 12S combo):** `combo_tmotor_u8_ii_kv100_g28x9.2_12s` has `voltage_v=47.0` (`47.0 / 3.7 = 12.7 → 13S`, exceeding 12S ratings); applying it must set `voltage_v=47.0` directly rather than `13S` so Tier 1 matches with zero out-of-range cell warnings. *(Pinned in Task 4 & Task 5)*
2. **Existing incompatible battery on bench-combo selection:** Picking a 6S/12S bench combo when a 4S battery is selected must clear the mismatched battery (while keeping a battery whose nominal voltage is within ±15% of `combo.voltage_v`), and preserve an existing ESC when `combo.esc_id is None`. *(Pinned in Task 4 & Task 5)*
3. **Bench-less motors under "Compatible with current selection" on Propellers tab:** 10 of 26 bundled motors have zero `bench_combo` entries; toggling compatibility must run `solve_propulsion` per propeller to filter only current/tip-Mach overloads and pin `★ Bench` matches first, never leaving an empty table for bench-less motors. *(Pinned in Task 4)*
4. **Pusher browse isolation on VTOL airframes:** Opening `CatalogBrowserDialog` with `target="pusher"` must hide the `Batteries` tab, evaluate compatibility against pusher motor/prop + shared pack, and apply part/combo picks exclusively to `pusher_*` fields without modifying main lift rotors. *(Pinned in Task 4 & Task 5)*
5. **Empty-state transitions & QSS cleanliness:** Loading a log and calling `clear()` / `_reset_views()` must cleanly toggle empty-state hints in `FindingsPanel`, `TimelineWidget`, and `SignalBrowser` without breaking row/topic queries or emitting Qt QSS parse warnings on any new dialog/widget. *(Pinned in Task 1, Task 2 & Task 4)*

---

## File Map

- Modify: `src/spectra_flight/app/icons.py` — add `"vehicle"` and `"catalog"` vector icons.
- Modify: `src/spectra_flight/app/window_help.py` — add `QuickGuideDialog`, `quick_guide_action` (`F1`), `open_quick_guide_dialog()`.
- Modify: `src/spectra_flight/app/window_docks.py` — bind toolbar right-side `Help` button to `quick_guide_action` and add toolbar tooltips.
- Modify: `src/spectra_flight/app/welcome_view.py` — add 3-step workflow strip, `vehicle_button` (`vehicle_requested`), `guide_button` (`guide_requested`).
- Modify: `src/spectra_flight/app/findings_panel.py` — add empty-state hint label toggled on `set_results()` / `clear()`.
- Modify: `src/spectra_flight/app/timeline.py` — add empty-state hint label toggled on `set_results()` / `clear()`.
- Modify: `src/spectra_flight/app/signal_browser.py` — add empty-state hint label toggled on `set_log()` / `clear()`.
- Modify: `src/spectra_flight/app/header_bar.py` — add descriptive hover tooltips to config chips.
- Modify: `src/spectra_flight/app/window_vehicle.py` — add icon/tooltip to `edit_vehicle_action` for toolbar use.
- Modify: `src/spectra_flight/app/window_tools.py` — add `edit_vehicle_action` to main toolbar with concise tooltips on toolbar actions.
- Modify: `src/spectra_flight/app/main_window.py` — wire `welcome_view.vehicle_requested` & `guide_requested`, add header-chip popup menus (`_build_checks_chip_menu`, `_build_vehicle_chip_menu`, `_build_model_chip_menu`).
- Modify: `src/spectra_flight/app/vehicle_form.py` — add top banner, per-group unlock hints, reorder Propulsion below Vehicle, realistic placeholders, FRD rotor hint, smart `wing_box` visibility.
- Create: `src/spectra_flight/app/catalog_browser.py` — spec formatting helpers, bench-combo power resolver, compatibility evaluator, and tabbed `CatalogBrowserDialog`.
- Modify: `src/spectra_flight/app/propulsion_builder.py` — bench-combo quick picker (`combo_picker`), spec-rich dropdowns, per-row `…` & `Browse Catalog…` buttons, scannable KPI preview card + `tier_badge`.
- Create: `tests/app/test_ux_guidance.py` — GUI tests for icons, `QuickGuideDialog`, welcome cues, empty-state hints, header-chip menus, and Vehicle form guidance.
- Create: `tests/app/test_catalog_browser.py` — unit + GUI tests for catalog helpers, compatibility checks, sorting/filtering, pusher target, and `CatalogBrowserDialog`.
- Modify: `tests/app/test_propulsion_builder.py` — extend GUI tests for bench-combo quick-pick, power semantics, pusher browse, and KPI preview.

---

### Task 1: Vector Icons & Offline Quick Guide Dialog

**Files:**
- Modify: `src/spectra_flight/app/icons.py:170-205`
- Modify: `src/spectra_flight/app/window_help.py:118-164`
- Modify: `src/spectra_flight/app/window_docks.py:81-99`
- Create: `tests/app/test_ux_guidance.py`

**Interfaces:**
- Consumes: `spectra_flight.app.theme`, `spectra_flight.app.icons`, `window_help.open_docs`.
- Produces:
  - `icons.icon("vehicle", ...)` and `icons.icon("catalog", ...)`
  - `QuickGuideDialog(parent: QWidget | None = None)` with `.tabs: QTabWidget` (3 tabs: `"Workflow"`, `"Shortcuts & Controls"`, `"Vehicle & Propulsion"`) and `.docs_button: QPushButton`
  - `HelpMixin.quick_guide_action: QAction` (shortcut `QKeySequence.StandardKey.HelpContents` / `F1`, icon text `"Help"`)
  - `HelpMixin.open_quick_guide_dialog() -> QuickGuideDialog`

- [ ] **Step 1: Write failing tests in `tests/app/test_ux_guidance.py`**

```python
from __future__ import annotations

from PySide6.QtCore import qInstallMessageHandler
from PySide6.QtGui import QKeySequence

from spectra_flight.app import icons, theme
from spectra_flight.app import window_help as help_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.app.window_help import DOCS_BASE_URL, QuickGuideDialog


def test_new_vector_icons_render(qtbot):
    for name in ("vehicle", "catalog"):
        assert not icons.icon(name).isNull()


def test_quick_guide_dialog_tabs_docs_button_and_zero_qss_warnings(qtbot, monkeypatch):
    warnings: list[str] = []

    def handler(_mode, _ctx, message: str) -> None:
        if "Could not parse stylesheet" in message:
            warnings.append(message)

    opened: list[str] = []
    monkeypatch.setattr(
        help_module.QDesktopServices,
        "openUrl",
        staticmethod(lambda url: opened.append(url.toString()) or True),
    )

    prev = qInstallMessageHandler(handler)
    try:
        theme.apply_theme(force=True)
        dlg = QuickGuideDialog()
        qtbot.addWidget(dlg)
        dlg.show()
        dlg.grab()
        tab_titles = [dlg.tabs.tabText(i) for i in range(dlg.tabs.count())]
        assert tab_titles == ["Workflow", "Shortcuts & Controls", "Vehicle & Propulsion"]
        dlg.docs_button.click()
        assert opened == [DOCS_BASE_URL]
    finally:
        qInstallMessageHandler(prev)
    assert warnings == []


def test_help_f1_and_toolbar_open_offline_quick_guide(qtbot, tmp_path):
    win = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(win)
    assert win.quick_guide_action.shortcut() == QKeySequence(QKeySequence.StandardKey.HelpContents)
    assert win.help_docs_action.shortcut().isEmpty()
    assert win.quick_guide_action in win.tools_toolbar.actions()
    dlg = win.open_quick_guide_dialog()
    assert isinstance(dlg, QuickGuideDialog)
    assert dlg.isVisible()
    dlg.close()
```

- [ ] **Step 2: Run test on remote host to verify failure**

Sync `tests/app/test_ux_guidance.py` to `192.168.0.74` and run:
`pytest tests/app/test_ux_guidance.py -v`
Expected: FAIL (`ImportError: cannot import name 'QuickGuideDialog'`).

- [ ] **Step 3: Add `"vehicle"` and `"catalog"` icon drawers in `src/spectra_flight/app/icons.py`**

Implement `_draw_vehicle(p: QPainter, s: float) -> None` (clean 4-rotor quadcopter X-frame silhouette matching the 1.7 px stroke style) and `_draw_catalog(p: QPainter, s: float) -> None` (2×2 rounded card grid) and register `"vehicle"` and `"catalog"` in `_DRAWERS`.

- [ ] **Step 4: Implement `QuickGuideDialog` and wire `quick_guide_action` in `src/spectra_flight/app/window_help.py` and `window_docks.py`**

In `window_help.py`:
- Create `QuickGuideDialog(QDialog)` (minimum size `700x500`, obsidian surface cards):
  - `self.tabs = QTabWidget()` with three scrollable/structured tabs:
    1. `"Workflow"` — 4 concise engineer steps (Open `.ulg` & caching → Findings severity filter & plot banners → Timeline click/drag & lazy Signal Browser overlays → Vehicle/Propulsion YAML, Two-Log Diff, Model ID & Simulator Export).
    2. `"Shortcuts & Controls"` — read-only 2-column `QTableWidget` listing keyboard shortcuts (`Ctrl+O`, `F5`, `Ctrl+E`, `Ctrl+D`, `Ctrl+Home`, `F1`, `Ctrl+Q`) and mouse actions (`.ulg` drag-and-drop, timeline click-to-center / drag-to-zoom, Spectra pan/zoom, Signal Browser double-click/Enter).
    3. `"Vehicle & Propulsion"` — read-only table mapping Vehicle YAML sections (`mass_kg`, `reference_area_m2`, `propulsion.components` / catalog, `inertia_kg_m2` + `rotor_positions_m`, `wing`) to unlocked analyses + brief note on *Freeze derived values* vs dynamic catalog references.
  - Footer row with `self.docs_button = QPushButton("Open Full Online Docs (GitHub Pages)")` wired to `lambda: open_docs()`, plus `QDialogButtonBox.StandardButton.Close`.
- In `HelpMixin._build_help_menu`:
  - Add `self.quick_guide_action` (`"&Quick Guide & Shortcuts"`, icon `"help"`, iconText `"Help"`, shortcut `HelpContents` / `F1`, tooltip `"Open offline PX4 workflow & shortcuts guide (F1)"`, triggered → `self.open_quick_guide_dialog`) as the first action in `self.help_menu`, followed by a separator.
  - Remove `HelpContents` shortcut from `self.help_docs_action` (keep `help_docs_action`, `Feature Guides` submenu, `github_repo_action`, `about_action`, and `AboutDialog` intact).
  - Add `open_quick_guide_dialog(self) -> QuickGuideDialog` (reusing an existing open dialog if already visible, or creating and showing a fresh one).
- In `window_docks.py:_style_toolbar`: replace `self.tools_toolbar.addAction(self.help_docs_action)` with `self.tools_toolbar.addAction(self.quick_guide_action)`.

- [ ] **Step 5: Run tests & lint to verify pass**

Run local `ruff check src/spectra_flight/app/icons.py src/spectra_flight/app/window_help.py src/spectra_flight/app/window_docks.py tests/app/test_ux_guidance.py`.
Sync modified files to `192.168.0.74` and run:
`pytest tests/app/test_ux_guidance.py tests/app/test_modern_ui.py -v`
Expected: PASS.

- [ ] **Step 6: Commit**

```bash
git add src/spectra_flight/app/icons.py src/spectra_flight/app/window_help.py src/spectra_flight/app/window_docks.py tests/app/test_ux_guidance.py
git commit -m "feat(ui): add offline Quick Guide dialog and vehicle/catalog icons"
```

---

### Task 2: Welcome Workflow Strip, Empty-State Pane Hints, Toolbar Vehicle Action & Header-Chip Menus

**Files:**
- Modify: `src/spectra_flight/app/welcome_view.py:61-245`
- Modify: `src/spectra_flight/app/findings_panel.py:160-345`
- Modify: `src/spectra_flight/app/timeline.py:441-520`
- Modify: `src/spectra_flight/app/signal_browser.py:76-150`
- Modify: `src/spectra_flight/app/header_bar.py:130-177`
- Modify: `src/spectra_flight/app/window_vehicle.py:48-64`
- Modify: `src/spectra_flight/app/window_tools.py:38-90`
- Modify: `src/spectra_flight/app/main_window.py:140-206`
- Modify: `tests/app/test_ux_guidance.py`

**Interfaces:**
- Consumes: Task 1's `icons.icon("vehicle")`, `MainWindow.open_quick_guide_dialog()`.
- Produces:
  - `WelcomeView.vehicle_requested = QtSignal()`, `WelcomeView.guide_requested = QtSignal()`, `WelcomeView.vehicle_button: QPushButton`, `WelcomeView.guide_button: QPushButton`
  - Empty-state labels: `FindingsPanel._empty_hint: QLabel`, `TimelineWidget._empty_hint: QLabel`, `SignalBrowser._empty_hint: QLabel`
  - `MainWindow._build_checks_chip_menu() -> QMenu`, `MainWindow._build_vehicle_chip_menu() -> QMenu`, `MainWindow._build_model_chip_menu() -> QMenu`

- [ ] **Step 1: Append failing tests to `tests/app/test_ux_guidance.py`**

```python
from spectra_flight.app.findings_panel import FindingsPanel
from spectra_flight.app.signal_browser import SignalBrowser
from spectra_flight.app.timeline import TimelineWidget
from spectra_flight.app.welcome_view import WelcomeView
from tests.app.test_modern_ui import _sample_results
from tests.synth import quad_hover_log


def test_welcome_view_workflow_strip_and_vehicle_guide_signals(qtbot):
    welcome = WelcomeView()
    qtbot.addWidget(welcome)
    welcome.show()
    seen: list[str] = []
    welcome.vehicle_requested.connect(lambda: seen.append("vehicle"))
    welcome.guide_requested.connect(lambda: seen.append("guide"))
    welcome.vehicle_button.click()
    welcome.guide_button.click()
    assert seen == ["vehicle", "guide"]
    all_text = " ".join(lbl.text() for lbl in welcome.findChildren(QLabel))
    assert "Open Log" in all_text and "Inspect" in all_text and "Vehicle" in all_text


def test_empty_state_hints_toggle_cleanly_on_load_and_clear(qtbot):
    res = _sample_results()
    log = quad_hover_log(duration_s=30.0)

    panel = FindingsPanel()
    qtbot.addWidget(panel)
    panel.show()
    assert panel._empty_hint.isVisible()
    panel.set_results(res)
    assert not panel._empty_hint.isVisible()
    panel.clear()
    assert panel._empty_hint.isVisible()

    tl = TimelineWidget()
    qtbot.addWidget(tl)
    tl.show()
    assert tl._empty_hint.isVisible()
    tl.set_results(res)
    assert not tl._empty_hint.isVisible()
    tl.clear()
    assert tl._empty_hint.isVisible()

    browser = SignalBrowser(lambda refs, cb: cb())
    qtbot.addWidget(browser)
    browser.show()
    assert browser._empty_hint.isVisible()
    browser.set_log(log)
    assert not browser._empty_hint.isVisible()
    browser.set_log(None)
    assert browser._empty_hint.isVisible()


def test_toolbar_has_vehicle_action_and_header_chips_have_menus_and_tooltips(qtbot, tmp_path):
    win = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(win)
    assert win.edit_vehicle_action in win.tools_toolbar.actions()
    assert win.flight_header._vehicle_chip.toolTip()
    assert win.flight_header._checks_chip.toolTip()
    assert win.flight_header._model_chip.toolTip()

    veh_menu = win._build_vehicle_chip_menu()
    veh_labels = [a.text() for a in veh_menu.actions() if not a.isSeparator()]
    assert any("Edit" in t for t in veh_labels)
    assert any("Choose" in t for t in veh_labels)
    assert any("Clear" in t for t in veh_labels)

    chk_menu = win._build_checks_chip_menu()
    assert len([a for a in chk_menu.actions() if not a.isSeparator()]) == 2

    mdl_menu = win._build_model_chip_menu()
    assert len([a for a in mdl_menu.actions() if not a.isSeparator()]) == 3
```

- [ ] **Step 2: Run test on remote host to verify failure**

Sync `tests/app/test_ux_guidance.py` to `192.168.0.74` and run:
`pytest tests/app/test_ux_guidance.py -v`
Expected: FAIL (`AttributeError: 'WelcomeView' object has no attribute 'vehicle_requested'`).

- [ ] **Step 3: Upgrade `WelcomeView` (`src/spectra_flight/app/welcome_view.py`)**

- Add `vehicle_requested = QtSignal()` and `guide_requested = QtSignal()`.
- Add `self.vehicle_button = QPushButton("  Vehicle & Propulsion")` with `icons.icon("vehicle", theme.TEXT_SECONDARY, 16)` in `btn_row` (widen `container.setMaximumWidth(740)` so all 4 buttons fit cleanly without cramping).
- Add a 3-column workflow card strip right below `_drop_card`:
  1. `1. Open Log` — `Drop a PX4 .ulg or press Ctrl+O for instant health, tuning & crash checks.`
  2. `2. Inspect & Zoom` — `Click findings to jump to windows; drag the timeline or double-click signals to overlay.`
  3. `3. Add Vehicle Data` — `Configure mass & COTS propulsion once to unlock drag, hover TWR, yaw κ & model export.`
- Add `self.guide_button = QPushButton("Quick Guide & Shortcuts")` styled as a subtle pill button in the footer row, emitting `self.guide_requested`.

- [ ] **Step 4: Add empty-state hints to `FindingsPanel`, `TimelineWidget`, and `SignalBrowser`**

In each widget, add a muted, word-wrapped `self._empty_hint = QLabel(...)` with centered alignment and subtle obsidian card styling:
- `FindingsPanel`: show `_empty_hint` initially and in `clear()`; hide it in `set_results(results)` (keep `self.tree` always present so `panel.tree.model()` never changes; simply show/hide `_empty_hint` above or toggle visibility cleanly: hide `self.tree` while empty and show `self.tree` in `set_results()` — wait: verify `test_findings_panel.py` doesn't require `tree.isVisible()` before `set_results()`, or safer: show `_empty_hint` right above `self.tree` and keep `self.tree` untouched! Showing `_empty_hint` as a compact muted banner/card inside the panel layout while empty and calling `self._empty_hint.setVisible(False)` on `set_results()` guarantees zero regressions on any test touching `panel.tree`, `timeline.strip`, `timeline.table`, or `signal_browser.tree`).
- Apply the exact same non-destructive pattern in `TimelineWidget` (`set_results(None)` / `clear()` → `_empty_hint.show()`; non-None results → `_empty_hint.hide()`) and `SignalBrowser` (`set_log(None)` / `clear()` → `_empty_hint.show()`; non-None log → `_empty_hint.hide()`).

- [ ] **Step 5: Add tooltips, toolbar Vehicle button, and header-chip popup menus (`header_bar.py`, `window_vehicle.py`, `window_tools.py`, `main_window.py`)**

- `header_bar.py`: set descriptive hover tooltips on `_checks_chip`, `_vehicle_chip`, and `_model_chip`.
- `window_vehicle.py`: give `self.edit_vehicle_action` the `"vehicle"` icon, `setIconText("Vehicle")`, and tooltip `"Create or edit vehicle parameters & COTS propulsion hardware"`.
- `window_tools.py`: insert `self.edit_vehicle_action` into `toolbar` right before `self.identify_model_action`; add concise tooltips with shortcuts on `open_action`, `export_html_action`, `diff_action`, `identify_model_action`, `export_model_action`.
- `main_window.py`:
  - Connect `self.welcome_view.vehicle_requested.connect(self.edit_vehicle_file)` and `self.welcome_view.guide_requested.connect(self.open_quick_guide_dialog)`.
  - Connect `flight_header.checks_clicked` → `self._show_checks_menu`, `vehicle_clicked` → `self._show_vehicle_menu`, `model_clicked` → `self._show_model_menu`.
  - Implement `_build_checks_chip_menu() -> QMenu`, `_build_vehicle_chip_menu() -> QMenu`, `_build_model_chip_menu() -> QMenu`, and `_show_*_menu()` helpers that `popup()` the menu below the clicked chip (`chip.mapToGlobal(chip.rect().bottomLeft())`).

- [ ] **Step 6: Run tests & lint to verify pass**

Run local `ruff check` on all edited files. Sync to `192.168.0.74` and run:
`pytest tests/app/test_ux_guidance.py tests/app/test_modern_ui.py tests/app/test_main_window.py tests/app/test_main_window_docks.py tests/app/test_main_window_vehicle.py tests/app/test_findings_panel.py tests/app/test_timeline.py tests/app/test_signal_browser.py -v`
Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add src/spectra_flight/app/welcome_view.py src/spectra_flight/app/findings_panel.py src/spectra_flight/app/timeline.py src/spectra_flight/app/signal_browser.py src/spectra_flight/app/header_bar.py src/spectra_flight/app/window_vehicle.py src/spectra_flight/app/window_tools.py src/spectra_flight/app/main_window.py tests/app/test_ux_guidance.py
git commit -m "feat(ui): add welcome workflow cues, empty states, toolbar vehicle action, and header menus"
```

---

### Task 3: Vehicle File Form Guidance, Section Ordering & Smart Wing Visibility

**Files:**
- Modify: `src/spectra_flight/app/vehicle_form.py:53-335, 480-520`
- Modify: `tests/app/test_ux_guidance.py`

**Interfaces:**
- Consumes: `theme`, `PropulsionBuilderWidget`.
- Produces:
  - `VehicleFileForm.wing_box: QGroupBox` (hidden only when `type_combo.currentData() == "multicopter"` and both `wing.area_m2` and `wing.span_m` are empty).
  - Section guidance hints in `Vehicle`, `Propulsion`, `Reference areas`, `Inertia`, and `Wing` groups, plus FRD `CA_ROTORn` reminder above `self.positions`.

- [ ] **Step 1: Append failing tests to `tests/app/test_ux_guidance.py`**

```python
from spectra_flight.app.vehicle_form import VehicleFileForm


def test_vehicle_form_smart_wing_visibility_and_guidance_labels(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.show()

    # Untyped form keeps Wing visible
    assert form.wing_box.isVisibleTo(form)

    # Selecting multicopter with empty wing fields hides Wing
    form.type_combo.setCurrentIndex(form.type_combo.findData("multicopter"))
    assert not form.wing_box.isVisibleTo(form)

    # Selecting fixed_wing or vtol shows Wing
    form.type_combo.setCurrentIndex(form.type_combo.findData("fixed_wing"))
    assert form.wing_box.isVisibleTo(form)
    form.type_combo.setCurrentIndex(form.type_combo.findData("vtol"))
    assert form.wing_box.isVisibleTo(form)

    # Multicopter with non-empty wing value keeps Wing visible so user can see/clear it
    form.edits["wing.span_m"].setText("1.8")
    form.type_combo.setCurrentIndex(form.type_combo.findData("multicopter"))
    assert form.wing_box.isVisibleTo(form)

    # Guidance text and FRD rotor hint are present
    all_text = " ".join(lbl.text() for lbl in form.findChildren(QLabel))
    assert "CA_ROTOR" in all_text
    assert "drag" in all_text.lower()
```

- [ ] **Step 2: Run test on remote host to verify failure**

Sync `tests/app/test_ux_guidance.py` to `192.168.0.74` and run:
`pytest tests/app/test_ux_guidance.py::test_vehicle_form_smart_wing_visibility_and_guidance_labels -v`
Expected: FAIL (`AttributeError: 'VehicleFileForm' object has no attribute 'wing_box'`).

- [ ] **Step 3: Enhance `VehicleFileForm` in `src/spectra_flight/app/vehicle_form.py`**

- Add an optional `placeholder: str = "not given"` field to `_Field`:
  - Give concrete example placeholders to non-catalog fields (`"e.g. quad_x500"`, `"e.g. 2.1"`, `"e.g. 0.045"`, `"e.g. 0.05"`, `"e.g. 0.11"`, `"e.g. 4"`, `"e.g. 0.42"`, `"e.g. 1.8"`, `"e.g. 0.021"`, `"e.g. 0.022"`, `"e.g. 0.040"`).
  - Keep `"not given"` for `propulsion.prop_diameter_m` and `propulsion.torque_to_thrust_m` (preserving `"not given"` / `"catalog: ..."` transitions tested in `test_propulsion_builder.py`).
- Replace the plain `intro` label with a subtle styled info frame (`BG_SURFACE_ALT`, `BORDER_SUBTLE`) explaining optional fields.
- Reorder sections in `body`: `Vehicle` → `Propulsion` → `Reference areas` → `Inertia` → `Wing`.
- Add a concise 1-line muted guidance label (`TEXT_SECONDARY`, 11 px) inside each group box explaining what analyses it unlocks, plus a 1-line FRD reminder (`"PX4 FRD body frame from CoM (CA_ROTORn order): +x forward, +y right."`) above `self.positions`.
- Store `self.wing_box = wing` and update its visibility in `_changed()`:
  `has_wing_val = bool(self.edits["wing.area_m2"].text().strip() or self.edits["wing.span_m"].text().strip())`
  `self.wing_box.setVisible(self.type_combo.currentData() != "multicopter" or has_wing_val)`

- [ ] **Step 4: Run tests & lint to verify pass**

Run local `ruff check src/spectra_flight/app/vehicle_form.py tests/app/test_ux_guidance.py`.
Sync to `192.168.0.74` and run:
`pytest tests/app/test_vehicle_form.py tests/app/test_ux_guidance.py tests/app/test_propulsion_builder.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/app/vehicle_form.py tests/app/test_ux_guidance.py
git commit -m "feat(ui): add VehicleFileForm section guidance, ordering, and smart wing visibility"
```

---

### Task 4: Propulsion Catalog Helpers & Searchable/Sortable `CatalogBrowserDialog`

**Files:**
- Create: `src/spectra_flight/app/catalog_browser.py`
- Create: `tests/app/test_catalog_browser.py`

**Interfaces:**
- Consumes: `spectra_flight.engine.catalog` (`Catalog`, `CatalogEntry`, `MotorSpec`, `EscSpec`, `PropellerSpec`, `BatterySpec`, `BenchComboSpec`, `PropulsionSpec`, `solve_propulsion`, `LIPO_NOMINAL_CELL_V`), `theme`, `icons`.
- Produces:
  - `format_entry_choice(entry: CatalogEntry) -> str` (spec-rich label ending in `  [{entry.id}]`)
  - `format_combo_choice(catalog: Catalog, combo: BenchComboSpec) -> str` (human-readable bench combo text with voltage, inferred cells when nominal, max thrust N, ending in `  [{combo.id}]`)
  - `resolve_combo_power(catalog: Catalog, combo: BenchComboSpec, current_battery_id: str | None) -> dict[str, Any]` returning keys `keep_battery: bool`, `battery_cells: int | None`, `voltage_v: float | None`
  - `evaluate_compatibility(catalog: Catalog, entry: CatalogEntry, *, cells: int | None, voltage_v: float | None, motor_id: str | None, esc_id: str | None, prop_id: str | None, solver_cache: dict) -> tuple[bool, str]` returning `(is_compatible, badge_text)` where `badge_text` is e.g. `"★ Bench"`, `"✓ OK"`, `"✓ Fits 6S"`, `"⚠ Limit"`, `"⚠ Range"`, or `""`.
  - `CatalogBrowserDialog(catalog: Catalog, *, initial_category: str = "bench_combo", target: str = "main", vehicle_type: str | None = None, current_motor: str | None = None, current_esc: str | None = None, current_prop: str | None = None, current_battery: str | None = None, current_cells: int | None = None, current_voltage_v: float | None = None, on_import: Callable[[], Catalog] | None = None, parent: QWidget | None = None)`
    - Attributes: `.tabs: QTabWidget`, `.search_edit: QLineEdit`, `.compatible_check: QCheckBox`, `.details_label: QLabel`, `.selected_category: str | None`, `.selected_entry: CatalogEntry | None`, `.tables: dict[str, QTableWidget]`

- [ ] **Step 1: Write failing tests in `tests/app/test_catalog_browser.py`**

```python
from __future__ import annotations

from PySide6.QtCore import Qt, qInstallMessageHandler

from spectra_flight.app import theme
from spectra_flight.app.catalog_browser import (
    CatalogBrowserDialog,
    evaluate_compatibility,
    format_combo_choice,
    format_entry_choice,
    resolve_combo_power,
)
from spectra_flight.engine.catalog import load_catalog


def test_format_entry_choice_includes_specs_and_id():
    cat = load_catalog()
    m_txt = format_entry_choice(cat.require("tmotor_mn3508_kv580"))
    assert "580 KV" in m_txt and "82g" in m_txt and m_txt.endswith("[tmotor_mn3508_kv580]")

    p_txt = format_entry_choice(cat.require("apc_15x5.5_mr"))
    assert "15" in p_txt and "5.5" in p_txt and p_txt.endswith("[apc_15x5.5_mr]")

    c_txt = format_combo_choice(cat, cat.require("combo_holybro_2216_kv920_1045_4s"))
    assert "14.8V" in c_txt and "12.3 N" in c_txt and c_txt.endswith("[combo_holybro_2216_kv920_1045_4s]")


def test_resolve_combo_power_handles_nominal_non_nominal_and_battery_mismatch():
    cat = load_catalog()
    combo_4s = cat.require("combo_holybro_2216_kv920_1045_4s")  # 14.8V
    combo_12s_47v = cat.require("combo_tmotor_u8_ii_kv100_g28x9.2_12s")  # 47.0V (non-nominal)

    # Nominal 14.8V with no battery -> 4S cells
    r1 = resolve_combo_power(cat, combo_4s, None)
    assert r1 == {"keep_battery": False, "battery_cells": 4, "voltage_v": None}

    # Non-nominal 47.0V must NOT become 13S; sets exact voltage_v=47.0
    r2 = resolve_combo_power(cat, combo_12s_47v, None)
    assert r2 == {"keep_battery": False, "battery_cells": None, "voltage_v": 47.0}

    # Existing compatible 4S battery is kept
    batt_4s = next(b for b in cat.list(category="battery") if b.cells_s == 4)
    r3 = resolve_combo_power(cat, combo_4s, batt_4s.id)
    assert r3["keep_battery"] is True

    # Existing incompatible 4S battery is cleared when picking 12S combo
    r4 = resolve_combo_power(cat, combo_12s_47v, batt_4s.id)
    assert r4["keep_battery"] is False and r4["voltage_v"] == 47.0


def test_propeller_compatibility_works_for_benchless_motors_and_pins_bench():
    cat = load_catalog()
    # Find a motor with zero bench combos
    bench_motors = {c.motor_id for c in cat.list(category="bench_combo")}
    benchless = next(m for m in cat.list(category="motor") if m.id not in bench_motors)
    cache: dict = {}
    ok_props = [
        p for p in cat.list(category="propeller")
        if evaluate_compatibility(
            cat, p, cells=benchless.cells_min or 4, voltage_v=None,
            motor_id=benchless.id, esc_id=None, prop_id=None, solver_cache=cache,
        )[0]
    ]
    assert len(ok_props) > 0  # never empty for bench-less motors

    # Motor with bench combo gets ★ Bench badge on its matched prop
    ok, badge = evaluate_compatibility(
        cat,
        cat.require("holybro_1045"),
        cells=4,
        voltage_v=14.8,
        motor_id="holybro_2216_kv920",
        esc_id=None,
        prop_id=None,
        solver_cache={},
    )
    assert ok is True and "Bench" in badge


def test_catalog_browser_search_filter_sort_pusher_and_zero_qss_warnings(qtbot):
    warnings: list[str] = []

    def handler(_mode, _ctx, message: str) -> None:
        if "Could not parse stylesheet" in message:
            warnings.append(message)

    cat = load_catalog()
    prev = qInstallMessageHandler(handler)
    try:
        theme.apply_theme(force=True)
        dlg = CatalogBrowserDialog(
            cat,
            initial_category="motor",
            current_cells=6,
        )
        qtbot.addWidget(dlg)
        dlg.show()
        dlg.grab()

        assert list(dlg.tables.keys()) == ["bench_combo", "motor", "esc", "propeller", "battery"]
        motor_table = dlg.tables["motor"]
        total_motors = motor_table.rowCount()
        assert total_motors == len(cat.list(category="motor"))

        # Multi-token search narrows rows
        dlg.search_edit.setText("tmotor 580")
        assert motor_table.rowCount() == 1
        dlg.search_edit.setText("")

        # Numeric sort by KV ascending puts lowest KV first (not lexicographic "100" > "1050")
        motor_table.sortItems(1, Qt.SortOrder.AscendingOrder)
        first_kv = float(motor_table.item(0, 1).data(Qt.ItemDataRole.UserRole))
        last_kv = float(motor_table.item(motor_table.rowCount() - 1, 1).data(Qt.ItemDataRole.UserRole))
        assert first_kv <= last_kv

        # Selecting row + clicking Select populates selected_category & selected_entry
        motor_table.selectRow(0)
        dlg._accept_current()
        assert dlg.selected_category == "motor" and dlg.selected_entry is not None

        # Pusher target hides Batteries tab and updates title
        pusher_dlg = CatalogBrowserDialog(cat, initial_category="propeller", target="pusher")
        qtbot.addWidget(pusher_dlg)
        assert "Pusher" in pusher_dlg.windowTitle()
        assert "battery" not in pusher_dlg.tables
    finally:
        qInstallMessageHandler(prev)
    assert warnings == []
```

- [ ] **Step 2: Run test on remote host to verify failure**

Sync `tests/app/test_catalog_browser.py` to `192.168.0.74` and run:
`pytest tests/app/test_catalog_browser.py -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'spectra_flight.app.catalog_browser'`).

- [ ] **Step 3: Implement `src/spectra_flight/app/catalog_browser.py`**

Implement:
- `format_entry_choice(entry: CatalogEntry) -> str` and `format_combo_choice(catalog: Catalog, combo: BenchComboSpec) -> str` with concise specs + trailing `  [{entry.id}]`.
- `resolve_combo_power(catalog: Catalog, combo: BenchComboSpec, current_battery_id: str | None) -> dict[str, Any]`:
  - If `current_battery_id` resolves to a `BatterySpec` whose `nominal_voltage_v` is within ±15% of `combo.voltage_v`, return `{"keep_battery": True, "battery_cells": None, "voltage_v": None}`.
  - Otherwise, compute `n = round(combo.voltage_v / 3.70)`; check `abs(combo.voltage_v - n * 3.70) / (n * 3.70) <= 0.02` AND (if combo motor defines `cells_min`/`cells_max`, `cells_min <= n <= cells_max`). If both hold, return `{"keep_battery": False, "battery_cells": n, "voltage_v": None}`; else return `{"keep_battery": False, "battery_cells": None, "voltage_v": combo.voltage_v}`.
- `evaluate_compatibility(...) -> tuple[bool, str]`:
  - `MotorSpec` / `EscSpec`: check `[cells_min, cells_max]` against `cells` (if known); return `(True, f"✓ Fits {cells}S")` or `(False, "⚠ Range")`, or `(True, "")` if no cells context/unpublished range. For motors, if `prop_id` is selected and `catalog.find_combos(entry.id, prop_id)` is non-empty, return `(True, "★ Bench")`.
  - `BatterySpec`: check `entry.cells_s` against selected motor/ESC `[cells_min, cells_max]` (if known).
  - `PropellerSpec`: if `motor_id` is None, return `(True, "")`. If `catalog.find_combos(motor_id, entry.id)` is non-empty, return `(True, "★ Bench")`. Otherwise run cached `solve_propulsion(catalog, PropulsionSpec(motor_id=motor_id, esc_id=esc_id, propeller_id=entry.id, battery_cells=cells, voltage_v=voltage_v))` and inspect `sol.warnings` for overload keywords (`"exceeds"`, `"current"`, `"tip"`, `"mach"`, `"rpm"`) → `(False, "⚠ Limit")` if overloaded, else `(True, "✓ OK")`.
  - `BenchComboSpec`: if `cells` is set, check `combo.voltage_v` within ±15% of `cells * 3.70` → `(True, f"✓ {cells}S")` vs `(False, "⚠ Voltage")`.
- `_SortItem(QTableWidgetItem)`: stores numeric/string sort key in `Qt.ItemDataRole.UserRole` and overrides `__lt__` so numeric columns sort numerically while missing values sort last.
- `CatalogBrowserDialog(QDialog)`:
  - Top bar: search `QLineEdit` (instant multi-token filter across id/brand/model/aliases/tags/specs), role tag filter chips (`All`, `Multicopter`, `Fixed-Wing`, `VTOL`, `FPV`, `Heavy Lift`), and `self.compatible_check = QCheckBox("Compatible with current selection")`.
  - `self.tabs = QTabWidget()` with sortable `QTableWidget` per category (`bench_combo`, `motor`, `esc`, `propeller`, `battery`; omit `battery` when `target == "pusher"`). Pin `★ Bench` rows above non-bench rows on initial population of the `propeller` tab when a motor is selected.
  - Bottom `self.details_label` (2-line spec inspector showing extra datasheet fields like `R_m`, `I_0`, `C_T0`/`C_Q0`, `source_note`, `id`, aliases), plus `Import Custom Part…` button (calling `on_import()` if provided and reloading tables), `Select` primary button, and `Cancel`.
  - Double-clicking a table row or clicking `Select` sets `self.selected_category` and `self.selected_entry` and calls `self.accept()`.

- [ ] **Step 4: Run tests & lint to verify pass**

Run local `ruff check src/spectra_flight/app/catalog_browser.py tests/app/test_catalog_browser.py`.
Sync to `192.168.0.74` and run:
`pytest tests/app/test_catalog_browser.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/app/catalog_browser.py tests/app/test_catalog_browser.py
git commit -m "feat(catalog): add spec formatting, compatibility helpers, and CatalogBrowserDialog"
```

---

### Task 5: Upgrade `PropulsionBuilderWidget` with Bench-Combo Quick Pick, Browse Buttons & KPI Preview

**Files:**
- Modify: `src/spectra_flight/app/propulsion_builder.py:48-608`
- Modify: `tests/app/test_propulsion_builder.py`

**Interfaces:**
- Consumes: Task 4's `CatalogBrowserDialog`, `format_entry_choice`, `format_combo_choice`, `resolve_combo_power`.
- Produces:
  - `PropulsionBuilderWidget.combo_picker: QComboBox`
  - `PropulsionBuilderWidget.browse_btn: QPushButton`
  - `PropulsionBuilderWidget.apply_bench_combo(combo_id: str, *, target: str = "main") -> bool`
  - `PropulsionBuilderWidget.open_catalog_browser(category: str = "bench_combo", *, target: str = "main") -> None`
  - `PropulsionBuilderWidget.tier_badge: QLabel`, `kpi_thrust: QLabel`, `kpi_twr: QLabel`, `kpi_current: QLabel`, `kpi_mass: QLabel` (in addition to existing `preview_label` & `warning_label`).

- [ ] **Step 1: Append failing tests to `tests/app/test_propulsion_builder.py`**

```python
def test_bench_combo_quick_pick_populates_fields_and_hits_tier1(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.edits["mass_kg"].setText("1.6")
    form.edits["propulsion.rotor_count"].setText("4")

    assert form.builder.apply_bench_combo("combo_holybro_2216_kv920_1045_4s")
    comp = form.builder.components_dict()
    assert comp["motor"] == "holybro_2216_kv920"
    assert comp["propeller"] == "holybro_1045"
    assert comp["esc"] == "holybro_blheli_s_20a"
    assert comp["battery_cells"] == 4
    sol = form.builder.solution()
    assert sol is not None and sol.tier == "catalog_bench"
    assert "Bench" in form.builder.tier_badge.text()
    assert "N" in form.builder.kpi_thrust.text()


def test_bench_combo_47v_12s_sets_exact_voltage_and_clears_mismatched_battery(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    batt_4s = next(b for b in form.builder._catalog.list(category="battery") if b.cells_s == 4)
    form.builder.set_components({"battery": batt_4s.id}, None)

    assert form.builder.apply_bench_combo("combo_tmotor_u8_ii_kv100_g28x9.2_12s")
    comp = form.builder.components_dict()
    assert "battery" not in comp
    assert "battery_cells" not in comp
    assert comp["voltage_v"] == 47.0
    sol = form.builder.solution()
    assert sol is not None and sol.tier == "catalog_bench"
    assert not any("13S" in w for w in sol.warnings)


def test_pusher_combo_apply_does_not_overwrite_main_lift_rotors(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.type_combo.setCurrentIndex(form.type_combo.findData("vtol"))
    form.builder.set_components(
        {"motor": "tmotor_mn3508_kv580", "propeller": "tmotor_p15x5_cf", "battery_cells": 6},
        None,
    )

    assert form.builder.apply_bench_combo("combo_tmotor_at2820_1050_apc_11x7_4s", target="pusher")
    assert form.builder.components_dict()["motor"] == "tmotor_mn3508_kv580"
    assert form.builder.components_dict()["battery_cells"] == 6
    assert form.builder.pusher_dict()["motor"] == "tmotor_at2820_kv1050"
    assert form.builder.pusher_dict()["propeller"] == "apc_11x7_e"
```

- [ ] **Step 2: Run test on remote host to verify failure**

Sync `tests/app/test_propulsion_builder.py` to `192.168.0.74` and run:
`pytest tests/app/test_propulsion_builder.py -v`
Expected: FAIL (`AttributeError: 'PropulsionBuilderWidget' object has no attribute 'apply_bench_combo'`).

- [ ] **Step 3: Upgrade `PropulsionBuilderWidget` in `src/spectra_flight/app/propulsion_builder.py`**

- Update `_populate_combo` to format items via `format_entry_choice(entry)` (keeping `[entry.id]` suffix so `_combo_id()` works unchanged and `QCompleter` searches specs too).
- Add top quick-pick bar:
  - `self.combo_picker`: searchable `QComboBox` populated with `format_combo_choice(self._catalog, c)` for all `bench_combo` entries (with placeholder `"(pick a bench-tested combo or browse...)"`). Selecting one invokes `self.apply_bench_combo(combo_id, target="main")`.
  - `self.browse_btn = QPushButton("Browse Catalog...")` (with `icons.icon("catalog", ...)`), wired to `lambda: self.open_catalog_browser("bench_combo", target="main")`.
- Wrap each component combo (`motor_combo`, `esc_combo`, `prop_combo`, `batt_combo` and `pusher_motor`, `pusher_esc`, `pusher_prop`) in an `QHBoxLayout` with a compact `…` browse button (`tooltip="Browse catalog..."`, width ~30 px) opening `self.open_catalog_browser(category, target=...)`.
- Implement `apply_bench_combo(self, combo_id: str, *, target: str = "main") -> bool`:
  - Look up `BenchComboSpec` in `self._catalog`; return `False` if missing.
  - Under `self._suppress = True`:
    - If `target == "main"`: set `motor_combo`, `prop_combo`, set `esc_combo` only when `combo.esc_id` is not None, and apply `resolve_combo_power(self._catalog, combo, _combo_id(self.batt_combo))` (clearing `batt_combo` when `not keep_battery`, setting `cells_edit` or `voltage_edit` cleanly).
    - If `target == "pusher"`: set `pusher_motor`, `pusher_prop`, set `pusher_esc` when `combo.esc_id` is not None, leave `motor_combo`/`prop_combo`/`esc_combo` untouched, and apply power only when main `batt_combo`, `cells_edit`, and `voltage_edit` are all empty.
  - Recompute & emit `changed`.
- Implement `open_catalog_browser(self, category: str = "bench_combo", *, target: str = "main") -> None` instantiating `CatalogBrowserDialog` with current main/pusher context and `on_import` callback; on `Accepted`, apply `dlg.selected_entry` (calling `apply_bench_combo` for `bench_combo` or setting the matching combo for individual parts).
- Keep `combo_picker` synced in `_recompute()` when `self._solution` has `combo_id` (without triggering recursion), and repopulate `combo_picker` in `reload_catalog()`.
- Upgrade `preview_card` layout:
  - Top row: `self.tier_badge` pill (`Bench Table` / `Physics Solver` / `Partial Specs` / `No Hardware`) + voltage source label.
  - Middle row: 4 compact metric tiles (`self.kpi_thrust`, `self.kpi_twr`, `self.kpi_current`, `self.kpi_mass`), hidden when no main solution is active.
  - Keep `self.preview_label` and `self.warning_label` updated exactly as before so all detail numbers (`κ`, diameter, pusher summary, `"No catalog components selected."`) remain visible and tested.

- [ ] **Step 4: Run full verification suite on remote host (`192.168.0.74`)**

Run local `ruff check src/spectra_flight/app/ tests/app/`.
Sync all modified/created files to `192.168.0.74` and run:
- `pytest tests/app/ -v`
- `pytest tests/engine/test_catalog*.py tests/engine/test_vehicle_file.py -v`
Expected: ALL PASS with zero warnings/regressions.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/app/propulsion_builder.py tests/app/test_propulsion_builder.py
git commit -m "feat(propulsion): add bench-combo quick pick, catalog browser wiring, and KPI preview"
```
