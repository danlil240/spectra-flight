"""Offline importers for APC propeller `.dat` files and RCbenchmark / Tyto thrust-stand CSVs.

Both importers emit schema-validated catalog YAML dictionaries ready for `dump_catalog_entries`
or `save_user_entry`.
"""

from __future__ import annotations

import csv
import math
import os
import re
from collections import defaultdict
from collections.abc import Sequence
from pathlib import Path
from statistics import median
from typing import Any

import yaml

from .loader import user_catalog_dir
from .schema import CATALOG_FORMAT, CATALOG_VERSION, CatalogError, parse_catalog_file

_G = 9.80665
_LBF_TO_N = 4.4482216152605
_APC_RPM_RE = re.compile(r"PROP\s+RPM\s*=\s*([0-9]+(?:\.[0-9]+)?)", re.IGNORECASE)
_APC_DIM_RE = re.compile(r"(\d+(?:\.\d+)?)\s*[xX]\s*(\d+(?:\.\d+)?)\s*([A-Za-z]+)?")
_SLUG_RE = re.compile(r"[^a-z0-9._-]+")


def _slug(text: str) -> str:
    s = _SLUG_RE.sub("_", text.strip().lower()).strip("_")
    return re.sub(r"_+", "_", s)


def _parse_apc_dimensions(header_lines: list[str], filename: str) -> tuple[float, float, str, str]:
    """Extract (diameter_in, pitch_in, suffix, model_name) from APC header or filename."""
    for line in header_lines:
        m = _APC_DIM_RE.search(line)
        if m:
            d_str, p_str, suffix = m.group(1), m.group(2), (m.group(3) or "").upper()
            d_val, p_val = float(d_str), float(p_str)
            model = f"{d_val:g}x{p_val:g}" + (f" {suffix}" if suffix else "")
            return d_val, p_val, suffix.lower(), model

    stem = Path(filename).stem
    stem = re.sub(r"^PER\d*_", "", stem, flags=re.IGNORECASE)
    m = _APC_DIM_RE.search(stem)
    if m:
        d_val = float(m.group(1))
        p_raw = m.group(2)
        p_val = float(p_raw)
        # APC filenames sometimes omit decimal point in pitch (e.g. 10x45MR -> 10x4.5 MR)
        if "." not in p_raw and p_val >= 20.0 and p_val / d_val > 1.5:
            p_val = p_val / 10.0
        suffix = (m.group(3) or "").upper()
        model = f"{d_val:g}x{p_val:g}" + (f" {suffix}" if suffix else "")
        return d_val, p_val, suffix.lower(), model

    raise CatalogError(
        f"{filename}: could not determine APC propeller diameter/pitch from header or filename"
    )


def import_apc_dat(
    path: Path | str,
    *,
    entry_id: str | None = None,
    blades: int = 2,
    brand: str = "APC",
) -> dict[str, Any]:
    """Parse an APC `PER3_*.dat` performance file into a validated `propeller` catalog dict."""
    file_path = Path(path)
    try:
        lines = file_path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError as exc:
        raise CatalogError(f"{file_path}: cannot read APC .dat file: {exc}") from exc

    header_lines: list[str] = []
    static_rows: list[tuple[float, float, float]] = []  # (rpm, ct, cp)
    sweep_rows: dict[float, list[tuple[float, float, float]]] = {}  # rpm -> [(j, ct, cp)]
    current_rpm: float | None = None
    in_first_block = False

    for line in lines:
        rpm_match = _APC_RPM_RE.search(line)
        if rpm_match:
            current_rpm = float(rpm_match.group(1))
            in_first_block = True
            sweep_rows.setdefault(current_rpm, [])
            continue
        if not in_first_block:
            if line.strip():
                header_lines.append(line.strip())
            continue
        if current_rpm is None:
            continue
        parts = line.split()
        if len(parts) < 5:
            continue
        try:
            v = float(parts[0])
            j_val = float(parts[1])
            ct = float(parts[3])
            cp = float(parts[4])
        except ValueError:
            continue
        if not all(math.isfinite(x) for x in (v, j_val, ct, cp)):
            continue
        if j_val >= 0.0 and cp >= 0.0:
            sweep_rows[current_rpm].append((j_val, ct, cp))
        if abs(v) <= 1e-6 and ct > 0.0 and cp > 0.0:
            static_rows.append((current_rpm, ct, cp))

    if not static_rows:
        raise CatalogError(
            f"{file_path}: no static (V=0) RPM/Ct/Cp rows found in APC .dat file"
        )

    static_rows.sort(key=lambda r: r[0])
    # Drop lowest idle RPM block when at least 3 RPM sweeps exist
    usable = static_rows[1:] if len(static_rows) >= 3 else static_rows
    usable_rpms = {r[0] for r in usable}
    ct0 = float(median(r[1] for r in usable))
    cp0 = float(median(r[2] for r in usable))
    cq0 = cp0 / (2.0 * math.pi)
    max_rpm = max(r[0] for r in static_rows)

    # M6.1: Aggregate non-zero advance-ratio J rows from usable RPM blocks into C_T(J), C_Q(J).
    j_bins: dict[float, list[tuple[float, float]]] = {}
    for rpm_k in usable_rpms:
        for j_val, ct_val, cp_val in sweep_rows.get(rpm_k, ()):
            if j_val <= 1e-6:
                continue
            j_key = round(j_val / 0.05) * 0.05
            j_bins.setdefault(round(j_key, 4), []).append((ct_val, cp_val / (2.0 * math.pi)))

    advance_curve: list[dict[str, float]] = []
    if j_bins:
        advance_curve.append({"j": 0.0, "ct": round(ct0, 6), "cq": round(cq0, 6)})
        saw_nonpos = False
        for j_key in sorted(j_bins):
            cts = [pt[0] for pt in j_bins[j_key]]
            cqs = [pt[1] for pt in j_bins[j_key]]
            ct_m = float(median(cts))
            cq_m = max(0.0, float(median(cqs)))
            advance_curve.append({"j": round(j_key, 4), "ct": round(ct_m, 6), "cq": round(cq_m, 6)})
            if ct_m <= 0.0:
                if saw_nonpos:
                    break
                saw_nonpos = True

    d_in, p_in, suffix, model = _parse_apc_dimensions(header_lines, file_path.name)
    slug_parts = [_slug(brand), f"{d_in:g}x{p_in:g}"]
    if suffix:
        slug_parts.append(_slug(suffix))
    cid = _slug(entry_id) if entry_id else "_".join(p for p in slug_parts if p)

    entry: dict[str, Any] = {
        "id": cid,
        "category": "propeller",
        "brand": brand,
        "model": model,
        "diameter_in": round(d_in, 4),
        "pitch_in": round(p_in, 4),
        "blades": int(blades),
        "ct0": round(ct0, 6),
        "cq0": round(cq0, 6),
        "coeff_source": "apc_dynamic" if len(advance_curve) >= 2 else "apc_static",
        "material": "glass_nylon",
        "max_rpm": round(max_rpm, 1),
        "tags": ["apc", "imported"],
        "source_note": f"Imported from APC performance file {file_path.name}",
    }
    if len(advance_curve) >= 2:
        entry["advance_curve"] = advance_curve
    # Verify schema before returning
    parse_catalog_file(dump_catalog_entries([entry]), str(file_path))
    return entry


def _norm_header(name: str) -> str:
    return re.sub(r"\s+", " ", name.strip().lower().lstrip("\ufeff"))


def _find_col(headers: list[str], patterns: Sequence[str]) -> tuple[int, str] | None:
    normed = [_norm_header(h) for h in headers]
    for pat in patterns:
        for idx, h in enumerate(normed):
            if re.search(pat, h):
                return idx, h
    return None


def _to_float(raw: str | None) -> float | None:
    if raw is None:
        return None
    txt = raw.strip()
    if not txt:
        return None
    try:
        v = float(txt)
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def _thrust_scale(header: str) -> float:
    if "kgf" in header or "(kg)" in header:
        return _G
    if "gf" in header or "(g)" in header:
        return _G / 1000.0
    if "lbf" in header or "(lb)" in header:
        return _LBF_TO_N
    return 1.0  # Newtons


def import_thrust_stand_csv(
    path: Path | str,
    *,
    motor_id: str,
    propeller_id: str,
    esc_id: str | None = None,
    voltage_v: float | None = None,
    pwm_min: float = 1000.0,
    pwm_max: float = 2000.0,
    entry_id: str | None = None,
) -> dict[str, Any]:
    """Parse an RCbenchmark or Tyto thrust-stand CSV into a validated `bench_combo` dict."""
    file_path = Path(path)
    if pwm_max <= pwm_min:
        raise CatalogError(f"{file_path}: pwm_max ({pwm_max:g}) must exceed pwm_min ({pwm_min:g})")
    try:
        text = file_path.read_text(encoding="utf-8-sig", errors="replace")
    except OSError as exc:
        raise CatalogError(f"{file_path}: cannot read CSV file: {exc}") from exc

    rows = list(csv.reader(text.splitlines()))
    if not rows:
        raise CatalogError(f"{file_path}: CSV file is empty")
    headers = rows[0]

    thr_col = _find_col(headers, (r"\bthrottle\b", r"esc\s*signal", r"\bpwm\b"))
    thrust_col = _find_col(headers, (r"\bthrust\b", r"\bforce\b"))
    if thr_col is None:
        raise CatalogError(
            f"{file_path}: missing throttle / ESC signal column in headers: {headers}"
        )
    if thrust_col is None:
        raise CatalogError(f"{file_path}: missing thrust column in headers: {headers}")
    if len(rows) < 3:
        raise CatalogError(f"{file_path}: CSV must have a header and at least 2 data rows")

    torque_col = _find_col(headers, (r"\btorque\b",))
    volt_col = _find_col(headers, (r"\bvoltage\b", r"\bvolt\b"))
    curr_col = _find_col(headers, (r"\bcurrent\b", r"\bamp"))
    rpm_col = _find_col(headers, (r"\brpm\b", r"rotation\s*speed", r"electrical\s*speed"))
    power_col = _find_col(headers, (r"electrical\s*power", r"\bpower\b"))

    is_pwm_header = bool(
        re.search(r"(\b(us|µs|usec|pwm)\b|esc\s*signal|\(us\)|\(µs\))", thr_col[1])
    )
    is_pct_header = bool(re.search(r"(%|\bpct\b|\bpercent\b)", thr_col[1]))
    t_scale = _thrust_scale(thrust_col[1])

    # Pre-scan valid throttle values to determine column-level scale cleanly
    raw_rows: list[tuple[float, float, list[str]]] = []
    for row in rows[1:]:
        if len(row) <= max(thr_col[0], thrust_col[0]):
            continue
        raw_thr = _to_float(row[thr_col[0]])
        raw_thrust = _to_float(row[thrust_col[0]])
        if raw_thr is None or raw_thrust is None:
            continue
        raw_rows.append((raw_thr, raw_thrust, row))

    if not raw_rows:
        raise CatalogError(f"{file_path}: no valid numeric throttle/thrust rows found in CSV")

    max_thr = max(r[0] for r in raw_rows)
    if is_pwm_header or (not is_pct_header and max_thr > 200.0):
        thr_mode = "pwm"
    elif is_pct_header or max_thr > 1.0:
        thr_mode = "percent"
    else:
        thr_mode = "unit"

    buckets: dict[float, list[dict[str, float | None]]] = defaultdict(list)
    voltages: list[float] = []

    for raw_thr, raw_thrust, row in raw_rows:
        if thr_mode == "pwm":
            u = (raw_thr - pwm_min) / (pwm_max - pwm_min)
        elif thr_mode == "percent":
            u = raw_thr / 100.0
        else:
            u = raw_thr
        u = max(0.0, min(1.0, u))
        u_key = round(u, 3)

        thrust_n = max(0.0, raw_thrust * t_scale)
        torque_nm = None
        if torque_col is not None and len(row) > torque_col[0]:
            tv = _to_float(row[torque_col[0]])
            if tv is not None:
                torque_nm = abs(tv)
        curr_a = None
        if curr_col is not None and len(row) > curr_col[0]:
            cv = _to_float(row[curr_col[0]])
            if cv is not None:
                curr_a = max(0.0, cv)
        rpm = None
        if rpm_col is not None and len(row) > rpm_col[0]:
            rv = _to_float(row[rpm_col[0]])
            if rv is not None:
                rpm = max(0.0, rv)
        pwr = None
        if power_col is not None and len(row) > power_col[0]:
            pv = _to_float(row[power_col[0]])
            if pv is not None:
                pwr = max(0.0, pv)
        if volt_col is not None and len(row) > volt_col[0]:
            vv = _to_float(row[volt_col[0]])
            if vv is not None and vv > 0.0:
                voltages.append(vv)

        buckets[u_key].append(
            {
                "thrust_n": thrust_n,
                "current_a": curr_a,
                "rpm": rpm,
                "torque_nm": torque_nm,
                "power_w": pwr,
            }
        )

    if len(buckets) < 2:
        raise CatalogError(f"{file_path}: need at least 2 distinct throttle points in CSV")

    resolved_v = voltage_v
    if resolved_v is None:
        if not voltages:
            raise CatalogError(
                f"{file_path}: CSV has no voltage column; pass voltage_v explicitly"
            )
        resolved_v = float(median(voltages))

    points: list[dict[str, float]] = []
    for u_key in sorted(buckets):
        items = buckets[u_key]
        pt: dict[str, float] = {
            "throttle": u_key,
            "thrust_n": round(sum(float(i["thrust_n"]) for i in items) / len(items), 4),
        }
        for field_name in ("current_a", "rpm", "torque_nm", "power_w"):
            vals = [float(i[field_name]) for i in items if i[field_name] is not None]
            if vals:
                pt[field_name] = round(sum(vals) / len(vals), 5)
        points.append(pt)

    cid = (
        _slug(entry_id)
        if entry_id
        else _slug(f"combo_{motor_id}_{propeller_id}_{resolved_v:.0f}v")
    )
    entry: dict[str, Any] = {
        "id": cid,
        "category": "bench_combo",
        "motor_id": motor_id.strip(),
        "propeller_id": propeller_id.strip(),
        "voltage_v": round(float(resolved_v), 2),
        "tags": ["imported", "bench"],
        "source_note": f"Imported from thrust-stand CSV {file_path.name}",
        "points": points,
    }
    if esc_id is not None and esc_id.strip():
        entry["esc_id"] = esc_id.strip()

    parse_catalog_file(dump_catalog_entries([entry]), str(file_path))
    return entry


def dump_catalog_entries(entries: Sequence[dict[str, Any]]) -> str:
    """Serialize one or more catalog entry dicts into canonical catalog YAML."""
    doc = {
        "format": CATALOG_FORMAT,
        "version": CATALOG_VERSION,
        "entries": list(entries),
    }
    return yaml.safe_dump(doc, sort_keys=False, allow_unicode=True)


def save_user_entry(
    entry: dict[str, Any],
    filename: str | None = None,
    target_dir: Path | None = None,
) -> Path:
    """Validate and atomically write a catalog entry YAML file into the user catalog dir."""
    text = dump_catalog_entries([entry])
    parse_catalog_file(text, filename or f"{entry.get('id', 'entry')}.yaml")
    out_dir = Path(target_dir) if target_dir is not None else user_catalog_dir()
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = _slug(str(entry["id"]))
    out_path = out_dir / (filename if filename else f"{stem}.yaml")
    tmp = out_path.with_name(out_path.name + ".tmp")
    try:
        tmp.write_text(text, encoding="utf-8")
        os.replace(tmp, out_path)
    except OSError as exc:
        tmp.unlink(missing_ok=True)
        raise CatalogError(f"{out_path}: could not save catalog entry: {exc}") from exc
    return out_path
