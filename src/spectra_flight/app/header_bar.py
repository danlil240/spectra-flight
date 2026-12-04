"""Flight header KPI strip and active finding context banner."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QSize, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import icons, theme
from spectra_flight.engine.formatting import entry_text, limit_text, value_text
from spectra_flight.engine.results import Finding, Results


def _format_duration(seconds: float) -> str:
    if seconds >= 3600:
        h = int(seconds // 3600)
        m = int((seconds % 3600) // 60)
        return f"{h}h {m:02d}m"
    if seconds >= 60:
        m = int(seconds // 60)
        s = int(round(seconds % 60))
        return f"{m}m {s:02d}s"
    return f"{seconds:.1f} s"


def _format_distance(meters: float) -> str:
    if meters >= 1000.0:
        return f"{meters / 1000.0:.2f} km"
    return f"{meters:.0f} m"


class _KpiCard(QFrame):
    """Compact elevated telemetry metric card with a thin colored accent bar."""

    def __init__(self, title: str, accent: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setProperty("kpiCard", True)
        self.setMinimumWidth(112)
        self.setMaximumHeight(56)
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)

        row = QHBoxLayout(self)
        row.setContentsMargins(0, 6, 12, 6)
        row.setSpacing(10)

        bar = QFrame()
        bar.setFixedWidth(3)
        bar.setStyleSheet(f"background-color: {accent}; border-radius: 1px; border: none;")
        row.addWidget(bar)

        col = QVBoxLayout()
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(1)
        self.title_label = QLabel(title.upper())
        self.title_label.setStyleSheet(
            f"color: {theme.TEXT_MUTED}; font-size: 10px; font-weight: 600; letter-spacing: 0.6px;"
        )
        self.value_label = QLabel("—")
        self.value_label.setFont(theme.mono_font(11, weight=theme.QFont.Weight.DemiBold))
        self.value_label.setStyleSheet(
            f"color: {theme.TEXT_PRIMARY}; font-size: 14px; font-weight: 700;"
        )
        col.addWidget(self.title_label)
        col.addWidget(self.value_label)
        row.addLayout(col, 1)

    def set_metric(self, title: str, value: str) -> None:
        self.title_label.setText(title.upper())
        self.value_label.setText(value)


def _pill_style(level: str) -> str:
    _dot, fg, bg, border = theme.LEVEL_STYLES.get(
        level, (theme.TEXT_MUTED, theme.TEXT_SECONDARY, theme.BG_ELEVATED, theme.BORDER_DEFAULT)
    )
    return (
        f"background-color: {bg}; color: {fg}; border: 1px solid {border}; "
        "border-radius: 10px; padding: 2px 10px; font-size: 11px; font-weight: 700;"
    )


class FlightHeaderBar(QFrame):
    """Top flight overview strip: filename, verdict pill, config chips, and 4 KPI cards."""

    checks_clicked = QtSignal()
    vehicle_clicked = QtSignal()
    model_clicked = QtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("flight_header_bar")
        self.setStyleSheet(
            f"QFrame#flight_header_bar {{"
            f"  background-color: {theme.BG_APP};"
            f"  border-bottom: 1px solid {theme.BORDER_SUBTLE};"
            f"}}"
        )

        root = QHBoxLayout(self)
        root.setContentsMargins(14, 10, 14, 10)
        root.setSpacing(14)

        # ── Left: flight title, verdict pill, metadata & active config chips ──
        left = QVBoxLayout()
        left.setSpacing(5)

        top_row = QHBoxLayout()
        top_row.setSpacing(10)
        self.title_label = QLabel("")
        self.title_label.setStyleSheet(
            f"font-size: 16px; font-weight: 700; color: {theme.TEXT_PRIMARY};"
        )
        top_row.addWidget(self.title_label)

        self.verdict_pill = QLabel("")
        top_row.addWidget(self.verdict_pill)
        top_row.addStretch(1)
        left.addLayout(top_row)

        meta_row = QHBoxLayout()
        meta_row.setSpacing(8)
        self.meta_label = QLabel("")
        self.meta_label.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px;")
        meta_row.addWidget(self.meta_label)

        self._checks_chip = self._config_chip("Checks: default")
        self._checks_chip.setToolTip(
            "Active regression check thresholds (default built-in or custom YAML). "
            "Click for options."
        )
        self._checks_chip.clicked.connect(self.checks_clicked)
        meta_row.addWidget(self._checks_chip)

        self._vehicle_chip = self._config_chip("Vehicle: none")
        self._vehicle_chip.setToolTip(
            "Vehicle physical parameters & COTS propulsion (unlocks drag, hover TWR, yaw κ, "
            "and model ID). Click to edit, choose, or clear."
        )
        self._vehicle_chip.clicked.connect(self.vehicle_clicked)
        meta_row.addWidget(self._vehicle_chip)

        self._model_chip = self._config_chip("Model: none")
        self._model_chip.setToolTip(
            "Identified physical vehicle model used for validation & simulator export. "
            "Click for options."
        )
        self._model_chip.clicked.connect(self.model_clicked)
        meta_row.addWidget(self._model_chip)

        meta_row.addStretch(1)
        left.addLayout(meta_row)
        root.addLayout(left, 1)

        # ── Right: 4 KPI cards ───────────────────────────────────────────
        cards_row = QHBoxLayout()
        cards_row.setSpacing(8)
        self.kpi_time = _KpiCard("Flight Time", theme.ACCENT)
        self.kpi_distance = _KpiCard("Distance", theme.CYAN)
        self.kpi_speed = _KpiCard("Max Speed", "#a78bfa")
        self.kpi_fourth = _KpiCard("Max Altitude", theme.STATUS_PASS)
        for card in (self.kpi_time, self.kpi_distance, self.kpi_speed, self.kpi_fourth):
            cards_row.addWidget(card)
        root.addLayout(cards_row)

        self.hide()

    @staticmethod
    def _config_chip(text: str) -> QPushButton:
        btn = QPushButton(text)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.setStyleSheet(
            f"QPushButton {{ background-color: {theme.BG_ELEVATED}; color: {theme.TEXT_SECONDARY}; "
            f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 9px; "
            "padding: 2px 9px; font-size: 11px; font-weight: 500; }"
            f"QPushButton:hover {{ background-color: {theme.BG_HOVER}; "
            f"border-color: {theme.BORDER_DEFAULT}; color: {theme.TEXT_PRIMARY}; }}"
        )
        return btn

    def set_results(self, results: Results, log_path: Path | None = None) -> None:
        name = (log_path.name if log_path is not None else "") or Path(
            results.log.get("path") or "Flight"
        ).name
        self.title_label.setText(name or "Flight")

        n_fail = sum(1 for f in results.findings if f.level == "fail")
        n_warn = sum(1 for f in results.findings if f.level == "warning")
        n_pass = sum(1 for f in results.findings if f.level == "pass")
        if n_fail:
            verdict_level = "fail"
            verdict_text = f"●  {n_fail} Failure{'s' if n_fail != 1 else ''}"
            if n_warn:
                verdict_text += f" · {n_warn} Warn"
        elif n_warn:
            verdict_level = "warning"
            verdict_text = f"●  {n_warn} Warning{'s' if n_warn != 1 else ''}"
        elif n_pass:
            verdict_level = "pass"
            verdict_text = f"●  {n_pass} Checks Passed"
        else:
            verdict_level = "info"
            verdict_text = f"●  {len(results.findings)} Findings"
        self.verdict_pill.setText(verdict_text)
        self.verdict_pill.setStyleSheet(_pill_style(verdict_level))

        summary = results.summary or {}
        vehicle_parts = []
        vclass = results.vehicle.get("class") or (summary.get("vehicle_class") or {}).get("value")
        if vclass:
            vehicle_parts.append(str(vclass).replace("_", " ").title())
        fw = results.vehicle.get("firmware") or (summary.get("firmware") or {}).get("value")
        if fw:
            vehicle_parts.append(f"PX4 {fw}" if not str(fw).lower().startswith("px4") else str(fw))
        hw = results.vehicle.get("hardware") or (summary.get("hardware") or {}).get("value")
        if hw:
            vehicle_parts.append(str(hw))
        self.meta_label.setText("  ·  ".join(vehicle_parts) if vehicle_parts else "PX4 ULog")

        checks_file = (results.checks or {}).get("file", "")
        checks_name = "default" if checks_file in ("", "default") else Path(checks_file).name
        self._checks_chip.setText(f"Checks: {checks_name}")

        veh_block = results.vehicle_file or {}
        veh_name = Path(veh_block["file"]).name if veh_block.get("file") else "none"
        if veh_block.get("mass_source") == "override" and veh_block.get("mass_kg") is not None:
            veh_name = f"{veh_name} ({veh_block['mass_kg']:g} kg)"
        self._vehicle_chip.setText(f"Vehicle: {veh_name}")

        model_block = getattr(results, "validation", None) or {}
        model_file = model_block.get("model_file") if isinstance(model_block, dict) else None
        self._model_chip.setText(f"Model: {Path(model_file).name}" if model_file else "Model: none")

        # KPI 1: Flight Time
        air_entry = (
            summary.get("flight_time")
            or summary.get("flight_time_s")
            or summary.get("in_air_s")
        )
        dur_s = results.log.get("duration_s")
        if air_entry and isinstance(air_entry.get("value"), (int, float)):
            self.kpi_time.set_metric("Flight Time", _format_duration(float(air_entry["value"])))
        elif isinstance(dur_s, (int, float)) and dur_s > 0:
            self.kpi_time.set_metric("Duration", _format_duration(float(dur_s)))
        else:
            self.kpi_time.set_metric("Flight Time", "—")

        # KPI 2: Distance
        dist_entry = summary.get("distance") or summary.get("distance_m")
        if dist_entry and isinstance(dist_entry.get("value"), (int, float)):
            self.kpi_distance.set_metric("Distance", _format_distance(float(dist_entry["value"])))
        else:
            self.kpi_distance.set_metric("Distance", "—")

        # KPI 3: Max Speed
        spd_entry = (
            summary.get("max_airspeed")
            or summary.get("max_airspeed_m_s")
            or summary.get("max_speed")
            or summary.get("max_horizontal_speed_m_s")
            or summary.get("max_speed_m_s")
        )
        if spd_entry and spd_entry.get("value") is not None:
            self.kpi_speed.set_metric("Max Speed", entry_text(spd_entry))
        else:
            self.kpi_speed.set_metric("Max Speed", "—")

        # KPI 4: Max Altitude (fallback: Min Battery)
        alt_entry = (
            summary.get("max_altitude")
            or summary.get("max_altitude_m")
            or summary.get("max_alt_m")
        )
        bat_entry = summary.get("battery_min_voltage") or summary.get("battery_min_voltage_v")
        if alt_entry and alt_entry.get("value") is not None:
            self.kpi_fourth.set_metric("Max Altitude", entry_text(alt_entry))
        elif bat_entry and bat_entry.get("value") is not None:
            self.kpi_fourth.set_metric("Min Battery", entry_text(bat_entry))
        else:
            self.kpi_fourth.set_metric("Max Altitude", "—")

        self.show()

    def clear(self) -> None:
        self.hide()


class FindingBanner(QFrame):
    """Sleek context bar sitting right above the Spectra plot for the selected finding."""

    fit_whole_flight = QtSignal()
    zoom_to_finding = QtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("finding_banner")
        self.setStyleSheet(
            f"QFrame#finding_banner {{"
            f"  background-color: {theme.BG_SURFACE};"
            f"  border-bottom: 1px solid {theme.BORDER_SUBTLE};"
            f"}}"
        )
        self._has_window = False

        root = QHBoxLayout(self)
        root.setContentsMargins(14, 8, 12, 8)
        root.setSpacing(12)

        left = QVBoxLayout()
        left.setSpacing(3)

        top = QHBoxLayout()
        top.setSpacing(8)
        self.level_pill = QLabel("")
        top.addWidget(self.level_pill)

        self.title_label = QLabel("")
        self.title_label.setStyleSheet(
            f"font-size: 13px; font-weight: 700; color: {theme.TEXT_PRIMARY};"
        )
        top.addWidget(self.title_label)

        self.metrics_label = QLabel("")
        self.metrics_label.setFont(theme.mono_font(9, weight=theme.QFont.Weight.Medium))
        self.metrics_label.setStyleSheet(
            f"background-color: {theme.BG_ELEVATED}; color: {theme.CYAN}; "
            f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 6px; padding: 1px 8px;"
        )
        top.addWidget(self.metrics_label)
        top.addStretch(1)
        left.addLayout(top)

        self.detail_label = QLabel("")
        self.detail_label.setWordWrap(True)
        self.detail_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.detail_label.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px;")
        left.addWidget(self.detail_label)

        root.addLayout(left, 1)

        # Quick plot zoom controls
        actions = QHBoxLayout()
        actions.setSpacing(6)
        self.zoom_window_btn = QPushButton("Finding Window")
        self.zoom_window_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.zoom_window_btn.setStyleSheet(
            "QPushButton { padding: 4px 10px; font-size: 11px; border-radius: 7px; }"
        )
        self.zoom_window_btn.clicked.connect(self.zoom_to_finding)
        actions.addWidget(self.zoom_window_btn)

        self.fit_all_btn = QPushButton(" Whole Flight")
        self.fit_all_btn.setIcon(icons.icon("fit", theme.TEXT_SECONDARY, 14))
        self.fit_all_btn.setIconSize(QSize(14, 14))
        self.fit_all_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.fit_all_btn.setStyleSheet(
            "QPushButton { padding: 4px 10px; font-size: 11px; border-radius: 7px; }"
        )
        self.fit_all_btn.clicked.connect(self.fit_whole_flight)
        actions.addWidget(self.fit_all_btn)
        root.addLayout(actions)

        self.hide()

    def set_finding(self, finding: Finding | None) -> None:
        if finding is None:
            self.hide()
            return
        self.level_pill.setText(finding.level.upper())
        self.level_pill.setStyleSheet(_pill_style(finding.level))
        self.title_label.setText(finding.title)

        val = value_text(finding)
        lim = limit_text(finding)
        if val and lim:
            self.metrics_label.setText(f"{val}   (limit {lim})")
            self.metrics_label.show()
        elif val:
            self.metrics_label.setText(val)
            self.metrics_label.show()
        else:
            self.metrics_label.hide()

        detail = (finding.detail or "").strip()
        self.detail_label.setText(detail)
        self.detail_label.setVisible(bool(detail))

        has_win = bool(finding.window and finding.window[1] > finding.window[0])
        self._has_window = has_win
        self.zoom_window_btn.setVisible(has_win)
        self.show()

    def clear(self) -> None:
        self.set_finding(None)
