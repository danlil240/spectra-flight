"""General two-log comparison (`spectra-flight diff`): compare any two flights (`.ulg` or
`.results.json`) across PX4 parameters, check outcomes, finding levels, and every catalogue
measure, with terminal, versioned JSON, and standalone offline HTML outputs."""

from __future__ import annotations

import datetime as _dt
import html
import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

from spectra_flight import __version__

from . import pipeline as pipeline_module
from . import segments as segments_module
from . import vehicle as vehicle_module
from .analyzers import ALL, catalogue, required_topics
from .analyzers.base import Analyzer
from .checks import CheckSet, apply_checks
from .formatting import format_number
from .model_file import write_text_atomic
from .results import JOBS, Finding, Results, read_results
from .vehicle_file import VehicleData

DIFF_FORMAT = "spectra-flight-diff"
DIFF_VERSION = 1

_SEVERITY = {"pass": 0, "info": 1, "warning": 2, "fail": 3}
_ALWAYS_TOPICS = vehicle_module.REQUIRED_TOPICS | segments_module.REQUIRED_TOPICS


class DiffError(ValueError):
    """Two flights could not be compared (missing/malformed file or incompatible options)."""


@dataclass(frozen=True)
class ParamDiff:
    name: str
    baseline: float | None
    candidate: float | None
    delta: float | None


@dataclass(frozen=True)
class CheckDiff:
    name: str
    measure: str
    baseline_outcome: str | None
    candidate_outcome: str | None
    baseline_value: float | None
    candidate_value: float | None
    delta: float | None
    status: str  # "regressed" | "improved" | "unchanged" | "changed"


@dataclass(frozen=True)
class MeasureDiff:
    name: str
    job: str
    unit: str
    baseline: float | None
    candidate: float | None
    delta: float | None
    pct_change: float | None


@dataclass(frozen=True)
class FindingDiff:
    id: str
    job: str
    title: str
    baseline_level: str | None
    candidate_level: str | None
    baseline_value: float | None
    candidate_value: float | None
    unit: str
    status: str  # "regressed" | "improved" | "unchanged" | "changed"


@dataclass(frozen=True)
class FlightDiff:
    baseline: dict
    candidate: dict
    params: list[ParamDiff]
    checks: list[CheckDiff]
    measures: list[MeasureDiff]
    findings: list[FindingDiff]
    regressed_count: int
    improved_count: int
    verdict: str  # "regressed" | "improved" | "unchanged"


# --- comparison logic ------------------------------------------------------------------------


def _finite_float(value: object) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    if isinstance(value, int | float) and math.isfinite(float(value)):
        return float(value)
    return None


def _classify_outcome(base: str | None, cand: str | None) -> str:
    if base == cand:
        return "unchanged"
    b_sev = _SEVERITY.get(base or "")
    c_sev = _SEVERITY.get(cand or "")
    if b_sev is not None and c_sev is not None:
        if c_sev > b_sev:
            return "regressed"
        if c_sev < b_sev:
            return "improved"
        return "unchanged"
    if cand == "fail":
        return "regressed"
    if base == "fail":
        return "improved"
    return "changed"


def diff_params(
    baseline: Mapping[str, float] | None, candidate: Mapping[str, float] | None
) -> list[ParamDiff]:
    """PX4 parameters that changed, were added, or were removed between two flights."""
    if baseline is None or candidate is None:
        return []
    out: list[ParamDiff] = []
    for name in sorted(set(baseline) | set(candidate)):
        b = _finite_float(baseline.get(name))
        c = _finite_float(candidate.get(name))
        if b is not None and c is not None:
            if math.isclose(b, c, rel_tol=1e-6, abs_tol=1e-6):
                continue
            out.append(ParamDiff(name, b, c, c - b))
        elif b is not None or c is not None:
            out.append(ParamDiff(name, b, c, None))
    return out


def _flight_meta(r: Results) -> dict:
    veh = r.vehicle or {}
    return {
        "path": str(r.log.get("path") or ""),
        "vehicle_class": str(veh.get("vehicle_class") or "unknown"),
        "vtol_type": veh.get("vtol_type"),
        "duration_s": _finite_float(r.log.get("duration_s")),
        "worst_level": r.worst_level(),
    }


def _diff_checks(baseline: Results, candidate: Results) -> list[CheckDiff]:
    b_rows = {r["name"]: r for r in (baseline.checks or {}).get("results", [])}
    c_rows = {r["name"]: r for r in (candidate.checks or {}).get("results", [])}
    names = list(dict.fromkeys([*b_rows, *c_rows]))
    out: list[CheckDiff] = []
    for name in names:
        br = b_rows.get(name)
        cr = c_rows.get(name)
        measure = str((cr or br or {}).get("measure", ""))
        bo = None if br is None else str(br.get("outcome", ""))
        co = None if cr is None else str(cr.get("outcome", ""))
        bv = None if br is None else _finite_float(br.get("value"))
        cv = None if cr is None else _finite_float(cr.get("value"))
        delta = (cv - bv) if (bv is not None and cv is not None) else None
        out.append(CheckDiff(name, measure, bo, co, bv, cv, delta, _classify_outcome(bo, co)))
    order = {"regressed": 0, "improved": 1, "changed": 2, "unchanged": 3}
    out.sort(key=lambda d: (order.get(d.status, 9), d.name))
    return out


def _diff_measures(baseline: Results, candidate: Results) -> list[MeasureDiff]:
    known = catalogue()
    names = sorted(set(baseline.measures) | set(candidate.measures))
    out: list[MeasureDiff] = []
    for name in names:
        bv = _finite_float(baseline.measures.get(name))
        cv = _finite_float(candidate.measures.get(name))
        delta = (cv - bv) if (bv is not None and cv is not None) else None
        pct = (
            100.0 * delta / abs(bv)
            if (delta is not None and bv is not None and abs(bv) > 1e-12)
            else None
        )
        if name in known:
            info, job = known[name]
            unit = info.unit
        else:
            job, unit = name.split(".", 1)[0] if "." in name else "other", ""
        out.append(MeasureDiff(name, job, unit, bv, cv, delta, pct))
    job_order = {j: i for i, j in enumerate(JOBS)}
    out.sort(key=lambda m: (job_order.get(m.job, 99), m.name))
    return out


def _diff_findings(baseline: Results, candidate: Results) -> list[FindingDiff]:
    b_map: dict[str, Finding] = {f.id: f for f in baseline.findings}
    c_map: dict[str, Finding] = {f.id: f for f in candidate.findings}
    out: list[FindingDiff] = []
    for fid in list(dict.fromkeys([*b_map, *c_map])):
        bf = b_map.get(fid)
        cf = c_map.get(fid)
        ref = cf or bf
        assert ref is not None
        bl = None if bf is None else bf.level
        cl = None if cf is None else cf.level
        bv = None if bf is None else _finite_float(bf.value)
        cv = None if cf is None else _finite_float(cf.value)
        out.append(
            FindingDiff(fid, ref.job, ref.title, bl, cl, bv, cv, ref.unit,
                        _classify_outcome(bl, cl))
        )
    order = {"regressed": 0, "improved": 1, "changed": 2, "unchanged": 3}
    out.sort(key=lambda f: (order.get(f.status, 9), f.job, f.id))
    return out


def diff_results(
    baseline: Results,
    candidate: Results,
    *,
    baseline_params: Mapping[str, float] | None = None,
    candidate_params: Mapping[str, float] | None = None,
) -> FlightDiff:
    """Compare two analyzed `Results` objects (and optional PX4 parameter dicts)."""
    checks = _diff_checks(baseline, candidate)
    measures = _diff_measures(baseline, candidate)
    findings = _diff_findings(baseline, candidate)
    params = diff_params(baseline_params, candidate_params)
    regressed = sum(1 for c in checks if c.status == "regressed")
    improved = sum(1 for c in checks if c.status == "improved")
    verdict = "regressed" if regressed else ("improved" if improved else "unchanged")
    return FlightDiff(
        baseline=_flight_meta(baseline),
        candidate=_flight_meta(candidate),
        params=params,
        checks=checks,
        measures=measures,
        findings=findings,
        regressed_count=regressed,
        improved_count=improved,
        verdict=verdict,
    )


def _load_one(
    path: Path,
    *,
    checks: CheckSet | None,
    vehicle_data: VehicleData | None,
    analyzers: Sequence[Analyzer],
) -> tuple[Results, Mapping[str, float] | None]:
    if not path.exists():
        raise DiffError(f"file not found: {path}")
    if path.suffix.lower() == ".json":
        try:
            res = read_results(path)
        except (OSError, ValueError) as exc:
            raise DiffError(f"cannot read results file {path}: {exc}") from exc
        if checks is not None:
            if any(c.when for c in checks.checks):
                raise DiffError(
                    f"{path}: --checks with `when` clauses requires .ulg logs, not .results.json"
                )
            res.checks = apply_checks(checks, res.findings, res.measures)
        return res, None

    topics = required_topics(analyzers) | _ALWAYS_TOPICS
    try:
        log = pipeline_module.load_ulog(path, topics)
    except (OSError, ValueError) as exc:
        raise DiffError(f"cannot read ULog {path}: {exc}") from exc
    res, _ = pipeline_module.analyze_log(
        log, analyzers, checks=checks, vehicle_data=vehicle_data
    )
    res.log["path"] = str(path)
    return res, log.params


def diff_files(
    baseline_path: str | Path,
    candidate_path: str | Path,
    *,
    checks: CheckSet | None = None,
    vehicle_data: VehicleData | None = None,
    analyzers: Sequence[Analyzer] | None = None,
) -> FlightDiff:
    """Load and compare two `.results.json` or `.ulg` files (or one of each)."""
    active = tuple(ALL if analyzers is None else analyzers)
    b_res, b_params = _load_one(
        Path(baseline_path), checks=checks, vehicle_data=vehicle_data, analyzers=active
    )
    c_res, c_params = _load_one(
        Path(candidate_path), checks=checks, vehicle_data=vehicle_data, analyzers=active
    )
    return diff_results(b_res, c_res, baseline_params=b_params, candidate_params=c_params)


# --- terminal formatting ---------------------------------------------------------------------


def _fmt_val(v: float | None, unit: str = "") -> str:
    if v is None:
        return "—"
    txt = format_number(v)
    return f"{txt} {unit}".strip() if unit else txt


def _fmt_delta(delta: float | None, pct: float | None = None) -> str:
    if delta is None:
        return "—"
    sign = "+" if delta > 0 else ""
    base = f"{sign}{format_number(delta)}"
    if pct is not None:
        psign = "+" if pct > 0 else ""
        return f"{base} ({psign}{pct:.1f}%)"
    return base


def _table(rows: Sequence[Sequence[str]]) -> list[str]:
    widths = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    lines = ["  " + "  ".join(r[i].ljust(widths[i]) for i in range(len(widths))).rstrip()
             for r in rows]
    return [lines[0], "  " + "  ".join("-" * w for w in widths), *lines[1:]]


def format_diff(
    diff: FlightDiff, *, job: str | None = None, changed_only: bool = False
) -> list[str]:
    """Human-readable terminal diff report."""
    b_name = Path(diff.baseline["path"]).name or "baseline"
    c_name = Path(diff.candidate["path"]).name or "candidate"
    lines = [
        f"Flight diff: {b_name} -> {c_name}",
        f"Verdict: {diff.verdict} (checks: {diff.regressed_count} regressed, "
        f"{diff.improved_count} improved)",
        f"  Baseline : {b_name} ({diff.baseline['vehicle_class']}, "
        f"worst={diff.baseline['worst_level']})",
        f"  Candidate: {c_name} ({diff.candidate['vehicle_class']}, "
        f"worst={diff.candidate['worst_level']})",
    ]

    if diff.params:
        lines.extend(["", f"Changed PX4 parameters ({len(diff.params)})"])
        rows = [("parameter", "baseline", "candidate", "delta")]
        for p in diff.params:
            rows.append((p.name, _fmt_val(p.baseline), _fmt_val(p.candidate), _fmt_delta(p.delta)))
        lines.extend(_table(rows))

    checks = [c for c in diff.checks if not changed_only or c.status != "unchanged"]
    if checks:
        lines.extend(["", f"Checks ({len(checks)})"])
        rows = [("status", "check", "baseline", "candidate", "delta")]
        for c in checks:
            b_txt = f"{c.baseline_outcome or '—'} ({_fmt_val(c.baseline_value)})"
            c_txt = f"{c.candidate_outcome or '—'} ({_fmt_val(c.candidate_value)})"
            rows.append((c.status, c.name, b_txt, c_txt, _fmt_delta(c.delta)))
        lines.extend(_table(rows))

    measures = [m for m in diff.measures if job is None or m.job == job]
    if changed_only:
        measures = [
            m for m in measures
            if m.delta is None or not math.isclose(m.delta, 0.0, abs_tol=1e-9)
        ]
    if measures:
        lines.extend(["", f"Measures ({len(measures)})"])
        rows = [("measure", "unit", "baseline", "candidate", "delta")]
        for m in measures:
            rows.append((
                m.name,
                m.unit,
                _fmt_val(m.baseline),
                _fmt_val(m.candidate),
                _fmt_delta(m.delta, m.pct_change),
            ))
        lines.extend(_table(rows))

    return lines


# --- JSON & standalone HTML writers ----------------------------------------------------------


def as_json_dict(diff: FlightDiff) -> dict:
    return {
        "format": DIFF_FORMAT,
        "version": DIFF_VERSION,
        "created": _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "engine_version": __version__,
        "verdict": diff.verdict,
        "regressed_count": diff.regressed_count,
        "improved_count": diff.improved_count,
        "baseline": diff.baseline,
        "candidate": diff.candidate,
        "params": [asdict(p) for p in diff.params],
        "checks": [asdict(c) for c in diff.checks],
        "measures": [asdict(m) for m in diff.measures],
        "findings": [asdict(f) for f in diff.findings],
    }


def write_diff_json(diff: FlightDiff, out_path: str | Path) -> Path:
    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(as_json_dict(diff), indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    write_text_atomic(target, text)
    return target


def _esc(val: object) -> str:
    return html.escape("" if val is None else str(val), quote=True)


def render_diff_html(diff: FlightDiff) -> str:
    """Standalone, zero-dependency offline HTML5 two-flight comparison report."""
    b_name = Path(diff.baseline["path"]).name or "baseline"
    c_name = Path(diff.candidate["path"]).name or "candidate"

    def _badge(status: str) -> str:
        cls = {
            "regressed": "fail",
            "improved": "pass",
            "changed": "warn",
            "unchanged": "info",
        }.get(status, "info")
        return f'<span class="badge badge-{cls}">{_esc(status.upper())}</span>'

    params_html = ""
    if diff.params:
        rows = "".join(
            f"<tr><td><code>{_esc(p.name)}</code></td>"
            f"<td>{_esc(_fmt_val(p.baseline))}</td>"
            f"<td>{_esc(_fmt_val(p.candidate))}</td>"
            f"<td>{_esc(_fmt_delta(p.delta))}</td></tr>"
            for p in diff.params
        )
        params_html = (
            f"<section><h2>Changed PX4 parameters ({len(diff.params)})</h2>"
            "<table><thead><tr><th>Parameter</th><th>Baseline</th><th>Candidate</th>"
            f"<th>Delta</th></tr></thead><tbody>{rows}</tbody></table></section>"
        )

    checks_html = ""
    if diff.checks:
        rows = "".join(
            f"<tr><td>{_badge(c.status)}</td><td>{_esc(c.name)}</td>"
            f"<td><code>{_esc(c.measure)}</code></td>"
            f"<td>{_esc(c.baseline_outcome or '—')} ({_esc(_fmt_val(c.baseline_value))})</td>"
            f"<td>{_esc(c.candidate_outcome or '—')} ({_esc(_fmt_val(c.candidate_value))})</td>"
            f"<td>{_esc(_fmt_delta(c.delta))}</td></tr>"
            for c in diff.checks
        )
        checks_html = (
            f"<section><h2>Checks ({len(diff.checks)})</h2>"
            "<table><thead><tr><th>Status</th><th>Check</th><th>Measure</th>"
            "<th>Baseline</th><th>Candidate</th><th>Delta</th></tr></thead>"
            f"<tbody>{rows}</tbody></table></section>"
        )

    measures_rows = "".join(
        f"<tr><td><code>{_esc(m.name)}</code></td><td>{_esc(m.job)}</td>"
        f"<td>{_esc(m.unit)}</td><td>{_esc(_fmt_val(m.baseline))}</td>"
        f"<td>{_esc(_fmt_val(m.candidate))}</td>"
        f"<td>{_esc(_fmt_delta(m.delta, m.pct_change))}</td></tr>"
        for m in diff.measures
    )
    measures_html = (
        f"<section><h2>Measures ({len(diff.measures)})</h2>"
        "<table><thead><tr><th>Measure</th><th>Job</th><th>Unit</th>"
        "<th>Baseline</th><th>Candidate</th><th>Delta</th></tr></thead>"
        f"<tbody>{measures_rows}</tbody></table></section>"
        if diff.measures
        else ""
    )

    css = (
        "body{margin:0;padding:24px;background:#f6f8fa;color:#1f2328;"
        "font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;font-size:14px}"
        ".wrap{max-width:1020px;margin:0 auto}"
        "header,section{background:#fff;border:1px solid #d0d7de;border-radius:8px;"
        "padding:18px 22px;margin-bottom:16px}"
        "header{display:flex;justify-content:space-between;align-items:center;gap:12px;"
        "flex-wrap:wrap}h1{margin:0 0 4px 0;font-size:19px}h2{margin:0 0 10px 0;font-size:15px}"
        ".muted{color:#59636e;font-size:12.5px}"
        ".badge{display:inline-block;padding:2px 8px;border-radius:999px;font-size:11px;"
        "font-weight:700}.badge-fail{background:#ffebe9;color:#cf222e}"
        ".badge-pass{background:#dafbe1;color:#1a7f37}.badge-warn{background:#fff8c5;color:#9a6700}"
        ".badge-info{background:#ddf4ff;color:#0969da}"
        "table{width:100%;border-collapse:collapse;font-size:13px}"
        "th,td{text-align:left;padding:6px 8px;border-bottom:1px solid #eef2f6}"
        "th{color:#59636e;font-size:12px}code{font-family:ui-monospace,Consolas,monospace;"
        "font-size:12px}"
    )
    return (
        "<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n"
        "  <meta charset=\"utf-8\">\n"
        f"  <title>Diff: {_esc(b_name)} vs {_esc(c_name)} — spectra-flight</title>\n"
        f"  <style>{css}</style>\n</head>\n<body>\n<div class=\"wrap\">\n"
        f"<header><div><h1>{_esc(b_name)} → {_esc(c_name)}</h1>"
        f"<div class=\"muted\">Checks: {diff.regressed_count} regressed · "
        f"{diff.improved_count} improved · {len(diff.params)} parameter changes</div></div>"
        f"{_badge(diff.verdict)}</header>\n"
        f"{params_html}\n{checks_html}\n{measures_html}\n"
        f"<div class=\"muted\" style=\"text-align:center\">Generated offline by spectra-flight "
        f"{_esc(__version__)}.</div>\n"
        "</div>\n</body>\n</html>\n"
    )


def write_diff_html(diff: FlightDiff, out_path: str | Path) -> Path:
    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)
    write_text_atomic(target, render_diff_html(diff))
    return target
