"""Self-contained, offline HTML flight report built from the `.results.json` contract.

Reads any `schema_version == 1` results file (plus its sibling `.derived.npz`, and optionally
raw ULog topics when a `.ulg` file is available) and writes a single standalone HTML5 document
with zero external dependencies: header verdict, summary cards, SVG flight timeline, findings
grouped by job with client-side level filters, checks table, copyable `param set` proposals,
crash investigation panel, vehicle model & validation tables, and crisp vector SVG plots using
peak-preserving min/max decimation.
"""

from __future__ import annotations

import html
import math
from collections.abc import Mapping
from pathlib import Path

import numpy as np

from .formatting import entry_text, format_number, limit_text, value_text
from .model_file import write_text_atomic
from .reader import load_ulog
from .results import (
    JOBS,
    LEVELS,
    Finding,
    PlotPanel,
    PlotSpec,
    Results,
    Segment,
    read_derived,
    read_results,
    referenced_topics,
)
from .signals import FlightLog, Signal

MAX_PLOT_POINTS = 600  # peak-preserving min/max decimation cap per series
SVG_WIDTH = 860
PANEL_HEIGHT = 175
MARGIN_LEFT = 68
MARGIN_RIGHT = 20
MARGIN_TOP = 26
MARGIN_BOTTOM = 32

_SERIES_COLORS = (
    "#1f5fa6",  # Spectra cobalt
    "#d95f02",  # engineering orange
    "#2a8f5b",  # emerald
    "#8c3f99",  # plum
    "#c0392b",  # crimson
    "#4e6c7c",  # slate
)

_X_LABELS = {
    "time": "time (s)",
    "lag": "lag (s)",
    "frequency": "frequency (Hz)",
    "airspeed": "airspeed (m/s)",
}

_JOB_TITLES = {
    "summary": "Flight summary",
    "tuning": "PID tuning",
    "crash": "Crash investigation",
    "commands": "Command checks",
    "drag": "Drag & aerodynamics",
    "model": "Vehicle model",
    "validation": "Model validation",
}

_PHASE_COLORS = {
    "hover": "#2b6cb0",
    "transition_to_fw": "#d97706",
    "cruise": "#2f855a",
    "transition_to_mc": "#c05621",
}

_MODE_PALETTE = (
    "#3b82f6", "#10b981", "#6366f1", "#f59e0b", "#14b8a6", "#8b5cf6", "#ec4899", "#64748b",
)


class ReportError(ValueError):
    """The HTML report could not be built (missing or unreadable results/log file)."""


# --- path helpers ----------------------------------------------------------------------------


def default_report_path(results_path: str | Path) -> Path:
    """Default `.html` path beside a `.results.json` file."""
    p = Path(results_path)
    name = p.name
    if name.endswith(".results.json"):
        return p.with_name(name[: -len(".results.json")] + ".html")
    return p.with_suffix(".html")


# --- signal resolution & peak-preserving decimation ------------------------------------------


def _resolve_signal(
    ref: str, derived: Mapping[str, Signal], log: FlightLog | None
) -> Signal | None:
    if ref.startswith("derived:"):
        sig = derived.get(ref)
        if sig is not None:
            return sig
        return derived.get(ref[len("derived:") :])
    if log is None:
        return None
    try:
        return log.signal(ref)
    except (KeyError, ValueError):
        return None


def _decimate(
    x: np.ndarray, y: np.ndarray, max_points: int = MAX_PLOT_POINTS
) -> tuple[np.ndarray, np.ndarray]:
    """Peak-preserving min/max bucket decimation on finite `(x, y)` pairs."""
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    n = len(x)
    if n <= max_points or max_points < 4:
        return x, y
    n_buckets = max(1, max_points // 2)
    edges = np.linspace(0, n, n_buckets + 1, dtype=np.int64)
    out_x: list[float] = []
    out_y: list[float] = []
    for k in range(n_buckets):
        a, b = int(edges[k]), int(edges[k + 1])
        if b <= a:
            continue
        ys = y[a:b]
        i_min = a + int(np.argmin(ys))
        i_max = a + int(np.argmax(ys))
        if i_min == i_max:
            out_x.append(float(x[i_min]))
            out_y.append(float(y[i_min]))
        elif i_min < i_max:
            out_x.extend((float(x[i_min]), float(x[i_max])))
            out_y.extend((float(y[i_min]), float(y[i_max])))
        else:
            out_x.extend((float(x[i_max]), float(x[i_min])))
            out_y.extend((float(y[i_max]), float(y[i_min])))
    return np.asarray(out_x, dtype=np.float64), np.asarray(out_y, dtype=np.float64)


# --- SVG rendering ---------------------------------------------------------------------------


def _esc(text: object) -> str:
    return html.escape("" if text is None else str(text), quote=True)


def _ticks(lo: float, hi: float, count: int = 5) -> list[float]:
    if not (math.isfinite(lo) and math.isfinite(hi)) or hi <= lo:
        return [lo] if math.isfinite(lo) else [0.0]
    span = hi - lo
    raw_step = span / max(count - 1, 1)
    mag = 10.0 ** math.floor(math.log10(raw_step))
    norm = raw_step / mag
    step = (1.0 if norm < 1.5 else 2.0 if norm < 3.5 else 5.0 if norm < 7.5 else 10.0) * mag
    first = math.ceil((lo - 1e-12 * step) / step) * step
    out: list[float] = []
    val = first
    while val <= hi + 1e-9 * step and len(out) < 12:
        out.append(0.0 if abs(val) < 1e-12 * step else val)
        val += step
    return out or [lo, hi]


def _tick_label(v: float) -> str:
    if abs(v) < 1e-12:
        return "0"
    if abs(v) >= 1000.0 or (0.0 < abs(v) < 0.01):
        return f"{v:.2g}"
    return f"{v:.4g}"


def _render_panel_svg(
    panel: PlotPanel,
    window: tuple[float, float] | None,
    derived: Mapping[str, Signal],
    log: FlightLog | None,
    y_offset: int,
) -> tuple[str, list[str]]:
    """Render one stacked SVG plot panel inside a `<g>` group; return (svg_markup, missing_refs)."""
    pw = SVG_WIDTH - MARGIN_LEFT - MARGIN_RIGHT
    ph = PANEL_HEIGHT - MARGIN_TOP - MARGIN_BOTTOM

    series: list[tuple[str, str, np.ndarray, np.ndarray]] = []
    missing: list[str] = []
    for idx, ref in enumerate(panel.signals):
        label = panel.labels[idx] if idx < len(panel.labels) and panel.labels[idx] else ref
        color = _SERIES_COLORS[idx % len(_SERIES_COLORS)]
        sig = _resolve_signal(ref, derived, log)
        if sig is None or len(sig.t) == 0:
            missing.append(ref)
            continue
        x, y = _decimate(sig.t, sig.y)
        if len(x) == 0:
            missing.append(ref)
            continue
        series.append((label, color, x, y))

    parts = [f'<g transform="translate(0,{y_offset})">']
    parts.append(
        f'<rect x="{MARGIN_LEFT}" y="{MARGIN_TOP}" width="{pw}" height="{ph}" '
        'fill="#ffffff" stroke="#d0d7de" stroke-width="1"/>'
    )

    if not series:
        msg = "Signal data not available in this report"
        parts.append(
            f'<text x="{MARGIN_LEFT + pw / 2:.1f}" y="{MARGIN_TOP + ph / 2:.1f}" '
            'text-anchor="middle" font-size="12" fill="#6b7280">'
            f"{_esc(msg)}</text>"
        )
        parts.append(
            f'<text x="{MARGIN_LEFT}" y="{MARGIN_TOP - 8}" font-size="11.5" '
            f'font-weight="600" fill="#1f2937">{_esc(panel.ylabel)}</text>'
        )
        parts.append("</g>")
        return "\n".join(parts), missing

    x_lo = min(float(np.min(x)) for _, _, x, _ in series)
    x_hi = max(float(np.max(x)) for _, _, x, _ in series)
    y_lo = min(float(np.min(y)) for _, _, _, y in series)
    y_hi = max(float(np.max(y)) for _, _, _, y in series)

    # Pad flat ranges cleanly
    if x_hi <= x_lo:
        x_lo, x_hi = x_lo - 1.0, x_hi + 1.0
    if y_hi <= y_lo:
        pad = max(abs(y_lo) * 0.1, 1.0)
        y_lo, y_hi = y_lo - pad, y_hi + pad
    else:
        pad = 0.06 * (y_hi - y_lo)
        y_lo, y_hi = y_lo - pad, y_hi + pad

    def sx(v: float) -> float:
        return MARGIN_LEFT + (v - x_lo) / (x_hi - x_lo) * pw

    def sy(v: float) -> float:
        return MARGIN_TOP + (1.0 - (v - y_lo) / (y_hi - y_lo)) * ph

    # Shaded finding window on time panels (only when strict sub-range)
    if panel.x == "time" and window is not None:
        w0, w1 = max(window[0], x_lo), min(window[1], x_hi)
        if w1 > w0 and (w1 - w0) < 0.98 * (x_hi - x_lo):
            rx = sx(w0)
            rw = max(sx(w1) - rx, 2.0)
            parts.append(
                f'<rect x="{rx:.1f}" y="{MARGIN_TOP}" width="{rw:.1f}" height="{ph}" '
                'fill="#fde68a" fill-opacity="0.35"/>'
            )

    # Gridlines & ticks
    for tv in _ticks(y_lo, y_hi, 4):
        yy = sy(tv)
        parts.append(
            f'<line x1="{MARGIN_LEFT}" y1="{yy:.1f}" x2="{MARGIN_LEFT + pw}" y2="{yy:.1f}" '
            'stroke="#eef2f6" stroke-width="1"/>'
        )
        parts.append(
            f'<text x="{MARGIN_LEFT - 6}" y="{yy + 3.5:.1f}" text-anchor="end" '
            f'font-size="10" fill="#4b5563">{_esc(_tick_label(tv))}</text>'
        )
    for tx in _ticks(x_lo, x_hi, 6):
        xx = sx(tx)
        parts.append(
            f'<line x1="{xx:.1f}" y1="{MARGIN_TOP}" x2="{xx:.1f}" y2="{MARGIN_TOP + ph}" '
            'stroke="#eef2f6" stroke-width="1"/>'
        )
        parts.append(
            f'<text x="{xx:.1f}" y="{MARGIN_TOP + ph + 14}" text-anchor="middle" '
            f'font-size="10" fill="#4b5563">{_esc(_tick_label(tx))}</text>'
        )

    # Data polylines (or dots if single-point)
    for _, color, x, y in series:
        if len(x) == 1:
            parts.append(
                f'<circle cx="{sx(float(x[0])):.1f}" cy="{sy(float(y[0])):.1f}" '
                f'r="3" fill="{color}"/>'
            )
        else:
            pts = " ".join(
                f"{sx(float(xi)):.1f},{sy(float(yi)):.1f}"
                for xi, yi in zip(x, y, strict=True)
            )
            parts.append(
                f'<polyline fill="none" stroke="{color}" stroke-width="1.5" '
                f'stroke-linejoin="round" points="{pts}"/>'
            )

    # Panel title (y-label) + inline legend
    parts.append(
        f'<text x="{MARGIN_LEFT}" y="{MARGIN_TOP - 8}" font-size="11.5" '
        f'font-weight="600" fill="#1f2937">{_esc(panel.ylabel)}</text>'
    )
    leg_x = MARGIN_LEFT + pw
    for label, color, _, _ in reversed(series):
        w_est = max(44, len(label) * 6.2 + 18)
        leg_x -= w_est
        if leg_x < MARGIN_LEFT + 140:
            break
        parts.append(
            f'<line x1="{leg_x:.1f}" y1="{MARGIN_TOP - 11}" x2="{leg_x + 12:.1f}" '
            f'y2="{MARGIN_TOP - 11}" stroke="{color}" stroke-width="2.5"/>'
        )
        parts.append(
            f'<text x="{leg_x + 16:.1f}" y="{MARGIN_TOP - 7.5}" font-size="10.5" '
            f'fill="#374151">{_esc(label)}</text>'
        )

    # X-axis caption
    x_caption = _X_LABELS.get(panel.x, panel.x)
    parts.append(
        f'<text x="{MARGIN_LEFT + pw / 2:.1f}" y="{MARGIN_TOP + ph + 27}" text-anchor="middle" '
        f'font-size="10" fill="#6b7280">{_esc(x_caption)}</text>'
    )
    parts.append("</g>")
    return "\n".join(parts), missing


def _render_plot_card(
    spec: PlotSpec, derived: Mapping[str, Signal], log: FlightLog | None
) -> str:
    total_h = max(1, len(spec.panels)) * PANEL_HEIGHT + 6
    panel_svgs: list[str] = []
    missing_all: list[str] = []
    for i, panel in enumerate(spec.panels):
        svg_part, missing = _render_panel_svg(
            panel, spec.window, derived, log, y_offset=i * PANEL_HEIGHT + 4
        )
        panel_svgs.append(svg_part)
        missing_all.extend(missing)

    svg = (
        f'<svg viewBox="0 0 {SVG_WIDTH} {total_h}" class="plot-svg" '
        'role="img" aria-label="' + _esc(spec.title) + '">\n'
        + "\n".join(panel_svgs)
        + "\n</svg>"
    )
    win_html = (
        f'<span class="muted">Window: {spec.window[0]:.1f}–{spec.window[1]:.1f} s</span>'
        if spec.window is not None
        else ""
    )
    note_html = ""
    if missing_all:
        uniq = list(dict.fromkeys(missing_all))
        raw_only = [r for r in uniq if not r.startswith("derived:")]
        hint = " (re-run with --log FILE.ulg to include raw topic curves)" if raw_only else ""
        note_html = (
            '<div class="plot-note">Signals unavailable: '
            + _esc(", ".join(uniq[:6]) + ("…" if len(uniq) > 6 else ""))
            + _esc(hint)
            + "</div>"
        )
    anchor = _plot_anchor(spec.id)
    return (
        f'<div class="plot-card" id="{anchor}">\n'
        f'  <div class="plot-head"><h4>{_esc(spec.title)}</h4>'
        f'<div><span class="tag">{_esc(_JOB_TITLES.get(spec.job, spec.job))}</span> '
        f"{win_html}</div></div>\n"
        f"  {svg}\n"
        f"  {note_html}\n"
        "</div>"
    )


def _plot_anchor(plot_id: str) -> str:
    safe = "".join(c if c.isalnum() or c in "-_" else "-" for c in plot_id)
    return f"plot-{safe}"


def _render_timeline_svg(segments: list[Segment], duration_s: float) -> str:
    if duration_s <= 0.0 or not segments:
        return ""
    modes = [s for s in segments if s.kind == "mode"]
    phases = [s for s in segments if s.kind == "phase"]
    in_air = [s for s in segments if s.kind == "in_air"]
    abnormal = [s for s in segments if s.kind == "abnormal_end"]

    rows: list[tuple[str, list[Segment]]] = []
    if in_air:
        rows.append(("In air", in_air))
    if phases:
        rows.append(("VTOL phase", phases))
    if modes:
        rows.append(("Mode", modes))
    if not rows:
        return ""

    row_h = 26
    pad_l = 84
    pad_r = 16
    w = SVG_WIDTH - pad_l - pad_r
    h = len(rows) * row_h + 26
    mode_colors: dict[str, str] = {}

    def sx(t: float) -> float:
        return pad_l + min(max(t / duration_s, 0.0), 1.0) * w

    parts = [f'<svg viewBox="0 0 {SVG_WIDTH} {h}" class="timeline-svg">']
    for r_idx, (label, segs) in enumerate(rows):
        y = r_idx * row_h + 4
        parts.append(
            f'<text x="{pad_l - 8}" y="{y + 15}" text-anchor="end" '
            f'font-size="11" fill="#374151">{_esc(label)}</text>'
        )
        parts.append(
            f'<rect x="{pad_l}" y="{y}" width="{w}" height="20" rx="3" fill="#f3f4f6"/>'
        )
        for seg in segs:
            x0, x1 = sx(seg.t0), sx(seg.t1)
            sw = max(x1 - x0, 1.5)
            if seg.kind == "in_air":
                fill = "#0ea5e9"
            elif seg.kind == "phase":
                fill = _PHASE_COLORS.get(seg.name, "#64748b")
            else:
                if seg.name not in mode_colors:
                    mode_colors[seg.name] = _MODE_PALETTE[len(mode_colors) % len(_MODE_PALETTE)]
                fill = mode_colors[seg.name]
            tip = f"{_esc(seg.name)} ({seg.t0:.1f}–{seg.t1:.1f} s)"
            parts.append(
                f'<rect x="{x0:.1f}" y="{y}" width="{sw:.1f}" height="20" rx="2" '
                f'fill="{fill}"><title>{tip}</title></rect>'
            )
            if sw >= 42:
                parts.append(
                    f'<text x="{x0 + sw / 2:.1f}" y="{y + 13.5}" text-anchor="middle" '
                    f'font-size="10" fill="#ffffff" font-weight="600">{_esc(seg.name)}</text>'
                )

    for seg in abnormal:
        ax = sx(seg.t0)
        parts.append(
            f'<line x1="{ax:.1f}" y1="2" x2="{ax:.1f}" y2="{len(rows) * row_h + 2}" '
            'stroke="#dc2626" stroke-width="2" stroke-dasharray="4,2"/>'
        )

    axis_y = len(rows) * row_h + 18
    for tv in _ticks(0.0, duration_s, 7):
        xx = sx(tv)
        parts.append(
            f'<text x="{xx:.1f}" y="{axis_y}" text-anchor="middle" '
            f'font-size="10" fill="#6b7280">{_esc(_tick_label(tv))} s</text>'
        )
    parts.append("</svg>")
    return "\n".join(parts)


# --- HTML sections ---------------------------------------------------------------------------


def _finding_row(f: Finding) -> str:
    val = value_text(f) or "—"
    lim = limit_text(f)
    win = f"{f.window[0]:.1f}–{f.window[1]:.1f} s" if f.window is not None else ""
    plot_link = (
        f'<a class="plot-link" href="#{_plot_anchor(f.plot)}">View plot</a>'
        if f.plot
        else ""
    )
    meta_bits = [b for b in (lim, win, f.check or "") if b]
    meta_html = (
        '<div class="finding-meta">' + " · ".join(_esc(b) for b in meta_bits) + "</div>"
        if meta_bits
        else ""
    )
    return (
        f'<div class="finding" data-level="{_esc(f.level)}" data-job="{_esc(f.job)}">\n'
        f'  <div class="finding-head">\n'
        f'    <span class="badge badge-{_esc(f.level)}">{_esc(f.level.upper())}</span>\n'
        f'    <span class="finding-title">{_esc(f.title)}</span>\n'
        f'    <span class="finding-val">{_esc(val)}</span>\n'
        f"    {plot_link}\n"
        "  </div>\n"
        f"  {meta_html}\n"
        f'  <p class="finding-detail">{_esc(f.detail)}</p>\n'
        "</div>"
    )


def _render_findings(findings: list[Finding]) -> str:
    if not findings:
        return '<p class="muted">No findings produced.</p>'
    counts = {lvl: sum(1 for f in findings if f.level == lvl) for lvl in LEVELS}
    buttons = [
        f'<button class="filter-btn active" data-filter="all">All ({len(findings)})</button>'
    ]
    for lvl in LEVELS:
        if counts[lvl]:
            buttons.append(
                f'<button class="filter-btn" data-filter="{lvl}">'
                f"{lvl.capitalize()} ({counts[lvl]})</button>"
            )

    order = {lvl: i for i, lvl in enumerate(LEVELS)}
    sections: list[str] = []
    for job in JOBS:
        group = [f for f in findings if f.job == job]
        if not group:
            continue
        group.sort(key=lambda f: order.get(f.level, 99))
        rows = "\n".join(_finding_row(f) for f in group)
        sections.append(
            f'<div class="job-group" data-job="{_esc(job)}">\n'
            f'  <h3>{_esc(_JOB_TITLES.get(job, job))}</h3>\n'
            f"  {rows}\n"
            "</div>"
        )
    return '<div class="filter-bar">' + "".join(buttons) + "</div>\n" + "\n".join(sections)


def _render_summary(summary: dict[str, dict]) -> str:
    if not summary:
        return ""
    cards = []
    for entry in summary.values():
        label = entry.get("label", "")
        text = entry_text(entry) if entry.get("value") is not None else "—"
        cards.append(
            '<div class="stat-card">'
            f'<div class="stat-label">{_esc(label)}</div>'
            f'<div class="stat-value">{_esc(text)}</div>'
            "</div>"
        )
    return (
        '<section><h2>Flight summary</h2><div class="stat-grid">'
        + "".join(cards)
        + "</div></section>"
    )


def _render_proposals(proposals: dict[str, float] | None, notes: list[str] | None) -> str:
    if not proposals:
        return ""
    lines = [f"# {n}" for n in (notes or [])]
    lines += [f"param set {name} {format_number(val)}" for name, val in proposals.items()]
    return (
        "<section><h2>Proposed PX4 parameters</h2>"
        '<pre class="code-block">' + _esc("\n".join(lines)) + "</pre></section>"
    )


def _render_checks(checks: dict | None) -> str:
    if not checks or not checks.get("results"):
        return ""
    rows = []
    for r in checks["results"]:
        outcome = str(r.get("outcome", "info"))
        val = r.get("value")
        val_str = "—" if val is None else format_number(float(val))
        rows.append(
            "<tr>"
            f"<td>{_esc(r.get('name', ''))}</td>"
            f"<td><code>{_esc(r.get('measure', ''))}</code></td>"
            f"<td>{_esc(val_str)}</td>"
            f'<td><span class="badge badge-{_esc(outcome)}">{_esc(outcome.upper())}</span></td>'
            "</tr>"
        )
    src = checks.get("file") or "built-in defaults"
    return (
        "<section><h2>Checks</h2>"
        f'<p class="muted">Source: {_esc(src)}</p>'
        "<table><thead><tr><th>Check</th><th>Measure</th><th>Value</th><th>Outcome</th></tr></thead>"
        "<tbody>" + "".join(rows) + "</tbody></table></section>"
    )


def _render_crash(crash: dict | None) -> str:
    if not crash or not crash.get("detected"):
        return ""
    t_on = crash.get("t_onset")
    t_ev = crash.get("t_event")
    sev = crash.get("severity", "incident")
    meta = f"Severity: <strong>{_esc(sev)}</strong>"
    if t_on is not None:
        meta += f" · Onset: <strong>{float(t_on):.2f} s</strong>"
    if t_ev is not None:
        meta += f" · Event: <strong>{float(t_ev):.2f} s</strong>"
    suspects = crash.get("suspects") or []
    rows = []
    for s in suspects:
        score = s.get("score")
        score_txt = f"{float(score):.0%}" if isinstance(score, int | float) else "—"
        rows.append(
            "<tr>"
            f"<td>{_esc(s.get('title') or s.get('id', ''))}</td>"
            f"<td>{_esc(s.get('status', ''))}</td>"
            f"<td>{_esc(score_txt)}</td>"
            f"<td>{_esc(s.get('summary') or s.get('detail', ''))}</td>"
            "</tr>"
        )
    table = (
        "<table><thead><tr><th>Suspect</th><th>Status</th><th>Score</th>"
        "<th>Evidence</th></tr></thead><tbody>" + "".join(rows) + "</tbody></table>"
        if rows
        else ""
    )
    return f"<section><h2>Crash investigation</h2><p>{meta}</p>{table}</section>"


def _render_model(model: dict[str, dict] | None) -> str:
    if not model:
        return ""
    rows = []
    for name, entry in model.items():
        val = entry.get("value")
        unit = entry.get("unit", "")
        val_txt = (
            f"{format_number(float(val))} {unit}".strip()
            if isinstance(val, int | float) and not isinstance(val, bool)
            else "—"
        )
        iv = entry.get("interval")
        iv_txt = (
            f"{format_number(float(iv[0]))} to {format_number(float(iv[1]))}"
            if isinstance(iv, list | tuple) and len(iv) == 2
            else "—"
        )
        rows.append(
            "<tr>"
            f"<td><code>{_esc(name)}</code></td>"
            f"<td>{_esc(val_txt)}</td>"
            f"<td>{_esc(iv_txt)}</td>"
            f"<td>{_esc(entry.get('grade') or '—')}</td>"
            f"<td>{_esc(entry.get('source') or '—')}</td>"
            f"<td>{_esc(entry.get('note') or '')}</td>"
            "</tr>"
        )
    return (
        "<section><h2>Identified vehicle model</h2>"
        "<table><thead><tr><th>Coefficient</th><th>Value</th><th>Interval</th>"
        "<th>Grade</th><th>Source</th><th>Note</th></tr></thead>"
        "<tbody>" + "".join(rows) + "</tbody></table></section>"
    )


def _render_validation(validation: dict | None) -> str:
    if not validation:
        return ""
    axes = validation.get("axes") or {}
    rows = []
    for axis, score in axes.items():
        err = score.get("error")
        bias = score.get("bias_pct")
        rows.append(
            "<tr>"
            f"<td><code>{_esc(axis)}</code></td>"
            f"<td>{_esc(score.get('grade', '—'))}</td>"
            f"<td>{'—' if err is None else _esc(format_number(float(err)))}</td>"
            f"<td>{'—' if bias is None else _esc(f'{float(bias):+.1f} %')}</td>"
            f"<td>{_esc(score.get('windows', 0))}</td>"
            f"<td>{_esc(score.get('note') or '')}</td>"
            "</tr>"
        )
    scope = validation.get("scope", "")
    note = validation.get("scope_note", "")
    return (
        "<section><h2>Hold-out validation</h2>"
        f'<p class="muted">Scope: {_esc(scope)}' + (f" — {_esc(note)}" if note else "") + "</p>"
        "<table><thead><tr><th>Axis</th><th>Grade</th><th>Error</th><th>Bias</th>"
        "<th>Windows</th><th>Note</th></tr></thead>"
        "<tbody>" + "".join(rows) + "</tbody></table></section>"
    )


def _render_events(events: list[dict]) -> str:
    if not events:
        return ""
    rows = []
    for ev in events:
        t = ev.get("t", 0.0)
        kind = ev.get("kind", "")
        text = ev.get("text", "")
        if ev.get("count"):
            text = f"{text} (×{ev['count']} until {float(ev.get('t_last', t)):.1f} s)"
        rows.append(
            f"<tr><td>{float(t):.2f} s</td><td>{_esc(kind)}</td><td>{_esc(text)}</td></tr>"
        )
    return (
        "<section><details><summary><strong>Timeline & logged messages "
        f"({len(events)})</strong></summary>"
        "<table><thead><tr><th>Time</th><th>Kind</th><th>Message</th></tr></thead>"
        "<tbody>" + "".join(rows) + "</tbody></table></details></section>"
    )


def _render_not_applicable(items: list[dict]) -> str:
    if not items:
        return ""
    rows = "".join(
        f"<tr><td><code>{_esc(it.get('analyzer', ''))}</code></td>"
        f"<td>{_esc(it.get('reason', ''))}</td></tr>"
        for it in items
    )
    return (
        "<section><details><summary><strong>Not-applicable analyzers "
        f"({len(items)})</strong></summary>"
        "<table><thead><tr><th>Analyzer</th><th>Reason</th></tr></thead>"
        f"<tbody>{rows}</tbody></table></details></section>"
    )


# --- public API ------------------------------------------------------------------------------


_CSS = """
:root {
  --bg: #f6f8fa; --card: #ffffff; --border: #d0d7de; --text: #1f2328; --muted: #59636e;
  --fail: #cf222e; --fail-bg: #ffebe9;
  --warn: #9a6700; --warn-bg: #fff8c5;
  --pass: #1a7f37; --pass-bg: #dafbe1;
  --info: #0969da; --info-bg: #ddf4ff;
}
* { box-sizing: border-box; }
body {
  margin: 0; padding: 24px; background: var(--bg); color: var(--text);
  font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
  line-height: 1.5; font-size: 14px;
}
.wrap { max-width: 1020px; margin: 0 auto; }
header {
  background: var(--card); border: 1px solid var(--border); border-radius: 8px;
  padding: 20px 24px; margin-bottom: 18px; display: flex; justify-content: space-between;
  align-items: flex-start; gap: 16px; flex-wrap: wrap;
}
header h1 { margin: 0 0 6px 0; font-size: 20px; }
.meta-line { color: var(--muted); font-size: 13px; }
section {
  background: var(--card); border: 1px solid var(--border); border-radius: 8px;
  padding: 18px 22px; margin-bottom: 18px;
}
h2 { margin: 0 0 12px 0; font-size: 16px; border-bottom: 1px solid #eef2f6; padding-bottom: 6px; }
h3 { margin: 14px 0 8px 0; font-size: 14px; color: #374151; }
h4 { margin: 0; font-size: 13.5px; }
.muted { color: var(--muted); font-size: 12.5px; }
.badge {
  display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11px;
  font-weight: 700; letter-spacing: 0.03em;
}
.badge-fail { background: var(--fail-bg); color: var(--fail); }
.badge-warning { background: var(--warn-bg); color: var(--warn); }
.badge-pass { background: var(--pass-bg); color: var(--pass); }
.badge-info, .badge-not_measured { background: var(--info-bg); color: var(--info); }
.verdict-lg { font-size: 13px; padding: 5px 12px; }
.stat-grid {
  display: grid; grid-template-columns: repeat(auto-fill, minmax(175px, 1fr)); gap: 10px;
}
.stat-card {
  background: #f9fafb; border: 1px solid #e5e7eb; border-radius: 6px; padding: 10px 12px;
}
.stat-label { font-size: 11.5px; color: var(--muted); }
.stat-value { font-size: 15px; font-weight: 600; margin-top: 2px; }
.filter-bar { display: flex; gap: 6px; flex-wrap: wrap; margin-bottom: 10px; }
.filter-btn {
  border: 1px solid var(--border); background: #fff; color: var(--text); border-radius: 6px;
  padding: 4px 10px; font-size: 12px; cursor: pointer;
}
.filter-btn.active { background: #1f2328; color: #fff; border-color: #1f2328; }
.finding { border-top: 1px solid #eef2f6; padding: 10px 0; }
.finding.hidden { display: none; }
.finding-head { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
.finding-title { font-weight: 600; }
.finding-val { font-family: ui-monospace, SFMono-Regular, Consolas, monospace; font-size: 13px; }
.finding-meta { color: var(--muted); font-size: 12px; margin-top: 2px; }
.finding-detail { margin: 4px 0 0 0; color: #374151; }
.plot-link { margin-left: auto; font-size: 12px; color: var(--info); text-decoration: none; }
.plot-link:hover { text-decoration: underline; }
.plot-card {
  border: 1px solid #e5e7eb; border-radius: 6px; padding: 12px; margin-bottom: 14px;
  background: #fcfcfd; break-inside: avoid;
}
.plot-head {
  display: flex; justify-content: space-between; align-items: center; margin-bottom: 6px;
}
.tag {
  background: #eef2f6; color: #374151; padding: 2px 7px; border-radius: 4px; font-size: 11px;
}
.plot-svg, .timeline-svg { width: 100%; height: auto; display: block; }
.plot-note { font-size: 11.5px; color: var(--muted); margin-top: 4px; }
.code-block {
  background: #0f172a; color: #e2e8f0; padding: 12px 14px; border-radius: 6px;
  overflow-x: auto; font-size: 12.5px;
}
table { width: 100%; border-collapse: collapse; font-size: 13px; margin-top: 6px; }
th, td { text-align: left; padding: 6px 8px; border-bottom: 1px solid #eef2f6; }
th { color: var(--muted); font-weight: 600; font-size: 12px; }
code { font-family: ui-monospace, SFMono-Regular, Consolas, monospace; font-size: 12px; }
footer { text-align: center; color: var(--muted); font-size: 12px; margin-top: 12px; }
@media print {
  body { background: #fff; padding: 0; }
  .filter-bar, .plot-link { display: none; }
  section, header { border: 1px solid #cbd5e1; break-inside: avoid; }
}
"""

_JS = """
(function() {
  var buttons = document.querySelectorAll('.filter-btn');
  var rows = document.querySelectorAll('.finding');
  var groups = document.querySelectorAll('.job-group');
  buttons.forEach(function(btn) {
    btn.addEventListener('click', function() {
      buttons.forEach(function(b) { b.classList.remove('active'); });
      btn.classList.add('active');
      var f = btn.getAttribute('data-filter');
      rows.forEach(function(r) {
        var show = (f === 'all') || (r.getAttribute('data-level') === f);
        r.classList.toggle('hidden', !show);
      });
      groups.forEach(function(g) {
        var any = g.querySelector('.finding:not(.hidden)') !== null;
        g.style.display = any ? '' : 'none';
      });
    });
  });
})();
"""


def _render_vehicle_hardware(vehicle_file: dict | None) -> str:
    if not vehicle_file:
        return ""
    components = vehicle_file.get("components")
    pusher = vehicle_file.get("pusher_components")
    warnings = vehicle_file.get("propulsion_warnings") or []
    sources = vehicle_file.get("field_sources") or {}
    if not components and not pusher and not warnings:
        return ""

    parts: list[str] = ["<section><h2>Propulsion hardware</h2>"]
    rows: list[str] = []
    if isinstance(components, dict):
        for role in ("motor", "esc", "propeller", "battery", "battery_cells", "voltage_v"):
            if role in components:
                rows.append(
                    f"<tr><td>{_esc(role)}</td><td><code>{_esc(str(components[role]))}</code></td></tr>"
                )
    if isinstance(pusher, dict):
        for role in ("motor", "esc", "propeller", "count", "battery", "battery_cells", "voltage_v"):
            if role in pusher:
                rows.append(
                    f"<tr><td>pusher.{_esc(role)}</td>"
                    f"<td><code>{_esc(str(pusher[role]))}</code></td></tr>"
                )
    if rows:
        parts.append(
            "<table><thead><tr><th>Component</th><th>ID / Value</th></tr></thead>"
            f"<tbody>{''.join(rows)}</tbody></table>"
        )
    if sources:
        src_text = ", ".join(f"{k}: {v}" for k, v in sorted(sources.items()))
        parts.append(f'<p class="muted">Field provenance: {_esc(src_text)}</p>')
    if warnings:
        items = "".join(f"<li>{_esc(str(w))}</li>" for w in warnings)
        parts.append(f'<h3>Propulsion warnings</h3><ul class="muted">{items}</ul>')
    parts.append("</section>")
    return "\n".join(parts)


def render_html(
    results: Results,
    derived: Mapping[str, Signal] | None = None,
    log: FlightLog | None = None,
    *,
    include_plots: bool = True,
) -> str:
    """Render a standalone, fully offline HTML5 report from a `Results` object."""
    derived_map: Mapping[str, Signal] = derived or {}
    log_path_str = str(results.log.get("path") or "flight.ulg")
    title_name = Path(log_path_str).name or log_path_str
    duration_s = float(results.log.get("duration_s") or 0.0)
    veh = results.vehicle or {}
    v_class = str(veh.get("vehicle_class") or "unknown")
    v_sub = veh.get("vtol_type")
    v_label = f"{v_class} ({v_sub})" if v_sub else v_class
    fw = veh.get("firmware") or veh.get("ver_sw") or ""
    worst = results.worst_level()

    meta_parts = [f"Vehicle: {v_label}", f"Duration: {duration_s:.1f} s"]
    if fw:
        meta_parts.append(f"Firmware: {fw}")
    if results.log.get("start_time_utc"):
        meta_parts.append(f"UTC: {results.log['start_time_utc']}")

    timeline_svg = _render_timeline_svg(results.segments, duration_s)
    timeline_section = (
        f"<section><h2>Flight timeline</h2>{timeline_svg}</section>" if timeline_svg else ""
    )

    plots_section = ""
    if include_plots and results.plots:
        cards = "\n".join(_render_plot_card(spec, derived_map, log) for spec in results.plots)
        plots_section = f"<section><h2>Evidence plots</h2>\n{cards}\n</section>"

    body_parts = [
        f"""<header>
  <div>
    <h1>{_esc(title_name)}</h1>
    <div class="meta-line">{_esc(" · ".join(meta_parts))}</div>
  </div>
  <span class="badge badge-{_esc(worst)} verdict-lg">{_esc(worst.upper())}</span>
</header>""",
        _render_summary(results.summary),
        _render_vehicle_hardware(results.vehicle_file),
        timeline_section,
        f"<section><h2>Findings</h2>\n{_render_findings(results.findings)}\n</section>",
        _render_crash(results.crash),
        _render_proposals(results.proposals, results.proposal_notes),
        _render_checks(results.checks),
        _render_model(results.model),
        _render_validation(results.validation),
        plots_section,
        _render_events(results.events),
        _render_not_applicable(results.not_applicable),
        f"<footer>Generated offline by spectra-flight {_esc(results.engine_version)} "
        f"(results schema v{results.schema_version}).</footer>",
    ]
    body = "\n".join(p for p in body_parts if p)

    return (
        "<!DOCTYPE html>\n"
        '<html lang="en">\n'
        "<head>\n"
        '  <meta charset="utf-8">\n'
        '  <meta name="viewport" content="width=device-width, initial-scale=1">\n'
        f"  <title>{_esc(title_name)} — spectra-flight report</title>\n"
        f"  <style>{_CSS}</style>\n"
        "</head>\n"
        "<body>\n"
        '<div class="wrap">\n'
        f"{body}\n"
        "</div>\n"
        f"<script>{_JS}</script>\n"
        "</body>\n"
        "</html>\n"
    )


def write_html_report(
    results_path: str | Path,
    out_path: str | Path | None = None,
    *,
    log_path: str | Path | None = None,
    include_plots: bool = True,
) -> Path:
    """Read `results_path` (+ sibling derived signals, and optional ULog) and write HTML."""
    rpath = Path(results_path)
    if not rpath.exists():
        raise ReportError(f"results file not found: {rpath}")
    try:
        results = read_results(rpath)
    except (OSError, ValueError) as exc:
        raise ReportError(f"cannot read results file {rpath}: {exc}") from exc

    derived = read_derived(rpath) if include_plots else {}
    log: FlightLog | None = None
    if include_plots:
        needed = referenced_topics(results)
        if needed:
            candidate: Path | None = None
            if log_path is not None:
                candidate = Path(log_path)
                if not candidate.exists():
                    raise ReportError(f"log file not found: {candidate}")
            else:
                recorded = results.log.get("path")
                if recorded:
                    p = Path(str(recorded))
                    if p.exists() and p.is_file():
                        candidate = p
            if candidate is not None:
                try:
                    log = load_ulog(candidate, topics=needed)
                except Exception as exc:
                    if log_path is not None:
                        raise ReportError(f"cannot read log {candidate}: {exc}") from exc
                    log = None

    target = default_report_path(rpath) if out_path is None else Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)
    html_text = render_html(results, derived, log, include_plots=include_plots)
    write_text_atomic(target, html_text)
    return target
