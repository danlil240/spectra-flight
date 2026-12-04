"""The docks of the main window: timeline, signal browser, and the spectra-px4 hand-off."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QSize, Qt
from PySide6.QtGui import QAction
from PySide6.QtWidgets import QDockWidget, QHBoxLayout, QLabel, QSizePolicy, QToolBar, QWidget

from spectra_flight.app import icons, px4_handoff, theme
from spectra_flight.app.signal_browser import SignalBrowser
from spectra_flight.app.timeline import TimelineWidget
from spectra_flight.engine.results import Results


class DocksMixin:
    """Dock building and wiring for MainWindow; relies on the attributes its __init__ sets."""

    def _build_docks(self) -> None:
        """Timeline (bottom), signal browser (right), the spectra-px4 action, View toggles."""
        self.timeline = TimelineWidget()
        self.timeline_dock = QDockWidget("Timeline", self)
        self.timeline_dock.setObjectName("timeline_dock")
        self.timeline_dock.setWidget(self.timeline)
        self.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, self.timeline_dock)
        self.signal_browser = SignalBrowser(self.run_with_topics)
        self.signal_browser_dock = QDockWidget("Signals", self)
        self.signal_browser_dock.setObjectName("signal_browser_dock")
        self.signal_browser_dock.setWidget(self.signal_browser)
        self.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, self.signal_browser_dock)
        self.resizeDocks([self.timeline_dock], [220], Qt.Orientation.Vertical)
        self.resizeDocks([self.signal_browser_dock], [290], Qt.Orientation.Horizontal)

        self.px4_action = QAction(
            icons.icon("external", theme.TEXT_SECONDARY, 16), "Open in spectra-&px4", self
        )
        self.px4_action.setIconText("spectra-px4")
        self.px4_action.triggered.connect(self._open_in_px4)
        self.tools_menu = self.menuBar().addMenu("&Tools")
        self.tools_menu.addAction(self.px4_action)

        self.tools_toolbar = QToolBar("Tools", self)
        self.tools_toolbar.setObjectName("tools_toolbar")
        self.tools_toolbar.setMovable(False)
        self.tools_toolbar.setFloatable(False)
        self.tools_toolbar.setIconSize(QSize(16, 16))
        self.tools_toolbar.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)

        # Compact brand mark at the left of the toolbar
        brand = QWidget()
        brand_row = QHBoxLayout(brand)
        brand_row.setContentsMargins(2, 0, 10, 0)
        brand_row.setSpacing(7)
        logo = QLabel()
        logo.setPixmap(icons.brand_pixmap(24))
        logo.setFixedSize(24, 24)
        wordmark = QLabel("spectra-flight")
        wordmark.setStyleSheet(
            f"font-size: 13px; font-weight: 700; color: {theme.TEXT_PRIMARY}; "
            "letter-spacing: -0.2px;"
        )
        brand_row.addWidget(logo)
        brand_row.addWidget(wordmark)
        self.tools_toolbar.addWidget(brand)
        self.tools_toolbar.addSeparator()

        self.tools_toolbar.addAction(self.px4_action)
        self.addToolBar(self.tools_toolbar)

        view_menu = next(a.menu() for a in self.menuBar().actions() if a.text() == "&View")
        view_menu.addSeparator()
        timeline_toggle = self.timeline_dock.toggleViewAction()
        timeline_toggle.setIcon(icons.icon("timeline", theme.TEXT_SECONDARY, 16))
        signals_toggle = self.signal_browser_dock.toggleViewAction()
        signals_toggle.setIcon(icons.icon("signals", theme.TEXT_SECONDARY, 16))
        view_menu.addAction(timeline_toggle)
        view_menu.addAction(signals_toggle)
        self._update_px4_action()

    def _style_toolbar(self) -> None:
        """Apply primary CTA styling to Open Log and right-align dock toggle pills."""
        open_btn = self.tools_toolbar.widgetForAction(self.open_action)
        if open_btn is not None:
            open_btn.setProperty("primary", True)
            open_btn.style().unpolish(open_btn)
            open_btn.style().polish(open_btn)

        spacer = QWidget()
        spacer.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        self.tools_toolbar.addWidget(spacer)
        self.tools_toolbar.addAction(self.whole_flight_action)
        self.tools_toolbar.addSeparator()
        self.tools_toolbar.addAction(self.timeline_dock.toggleViewAction())
        self.tools_toolbar.addAction(self.signal_browser_dock.toggleViewAction())
        self.tools_toolbar.addSeparator()
        self.tools_toolbar.addAction(self.quick_guide_action)

    def _wire_docks(self) -> None:
        self.timeline.time_selected.connect(self._centre_on)
        self.timeline.range_selected.connect(self.plot_view.set_time_range)
        self.plot_view.time_range_changed.connect(self.timeline.set_view_range)
        self.signal_browser.signal_activated.connect(self.add_signal)
        self.results_loaded.connect(self._show_in_docks)

    def _show_in_docks(self, results: Results) -> None:
        self.timeline.set_results(results)
        self.signal_browser.set_log(self.log)
        self._update_px4_action()

    def _centre_on(self, t: float) -> None:
        """Centre the plots on `t`, keeping the span they show now."""
        t0, t1 = self.plot_view.time_range()
        half = (t1 - t0) / 2
        self.plot_view.set_time_range(t - half, t + half)

    def add_signal(self, ref: str) -> None:
        """Add a signal to the plot once its topic is in memory (never loads on the GUI thread)."""

        def add() -> None:
            self._center.setCurrentWidget(self.plot_view)
            self.plot_view.add_signal(ref)

        self.run_with_topics([ref], add)

    def _update_px4_action(self) -> None:
        path = self.log.path if self.log is not None else None
        _exe, enabled, tip = px4_handoff.action_state(path)
        self.px4_action.setEnabled(enabled)
        self.px4_action.setToolTip(tip)

    def _open_in_px4(self) -> None:
        path = self.log.path if self.log is not None else None
        exe, enabled, _tip = px4_handoff.action_state(path)
        if enabled and not px4_handoff.open_in_spectra_px4(exe, Path(path)):
            self.statusBar().showMessage(f"Could not start {exe}")
