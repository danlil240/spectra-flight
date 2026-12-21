"""The spectra-flight command: analyze a PX4 log and write the results file; fit the vehicle
model to logs and write the model file; score a model file on logs and write its validation
file; write a model file to a simulator; write a log's replay plan; compare a log with its
simulated replay."""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections.abc import Sequence
from dataclasses import replace
from pathlib import Path

import numpy as np

from spectra_flight import __version__
from spectra_flight.engine import export as export_module
from spectra_flight.engine import pipeline as pipeline_module
from spectra_flight.engine import segments as segments_module
from spectra_flight.engine import vehicle as vehicle_module
from spectra_flight.engine.analyzers import ALL, catalogue, required_topics
from spectra_flight.engine.analyzers import crash as crash_module
from spectra_flight.engine.analyzers import tuning as tuning_module
from spectra_flight.engine.analyzers.base import FITS
from spectra_flight.engine.analyzers.drag.grade import LETTERS as DRAG_LETTERS
from spectra_flight.engine.analyzers.model.build import ModelBuildError, build_model, same_file
from spectra_flight.engine.catalog import (
    RHO_ISA,
    CatalogError,
    PropulsionSpec,
    dump_catalog_entries,
    import_apc_dat,
    import_thrust_stand_csv,
    load_catalog,
    save_user_entry,
    solve_propulsion,
)
from spectra_flight.engine.checks import (
    NOT_MEASURED,
    CheckFileError,
    count_outcomes,
    load_checks,
)
from spectra_flight.engine.compare import REQUIRED_TOPICS as COMPARE_TOPICS
from spectra_flight.engine.compare import (
    CompareError,
    Comparison,
    compare_logs,
    format_comparison,
    write_comparison,
)
from spectra_flight.engine.diff import (
    DiffError,
    diff_files,
    format_diff,
    write_diff_html,
    write_diff_json,
)
from spectra_flight.engine.export import (
    Export,
    ExportError,
    ExportOptions,
    validation_block,
    write_export,
)
from spectra_flight.engine.formatting import entry_text, format_number, limit_text, value_text
from spectra_flight.engine.model_file import (
    ModelFile,
    ModelFileError,
    file_sha256,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.pipeline import InputError, analyze, analyze_log, build_context
from spectra_flight.engine.preflight import PreflightError, assemble_preflight_model
from spectra_flight.engine.replay import (
    MAX_S,
    SEGMENT_S,
    Plan,
    ReplayError,
    controller_params,
    plan_replay,
    read_plan,
    span_text,
    write_plan,
)
from spectra_flight.engine.replay import REQUIRED_TOPICS as REPLAY_TOPICS
from spectra_flight.engine.report import ReportError, write_html_report
from spectra_flight.engine.results import JOBS, Finding, Results, read_results
from spectra_flight.engine.rotors import GeometryError, rotor_geometry
from spectra_flight.engine.stability import (
    StabilityError,
    analyze_model_stability,
    stability_to_dict,
)
from spectra_flight.engine.validation import AXES as VALIDATION_AXES
from spectra_flight.engine.validation import (
    REGIMES,
    AxisScore,
    ValidationError,
    validate_logs,
    validation_path,
    write_validation,
)
from spectra_flight.engine.validation import Report as ValidationReport
from spectra_flight.engine.vehicle_file import (
    VehicleFileError,
    load_vehicle_file,
    with_mass,
)

EXIT_OK, EXIT_FAIL, EXIT_USAGE, EXIT_INTERNAL = 0, 1, 2, 3
_ALWAYS_TOPICS = vehicle_module.REQUIRED_TOPICS | segments_module.REQUIRED_TOPICS


def _write(text: str, stream=None) -> None:
    """Write a line to a stream; characters its encoding cannot hold become '?', never an error."""
    stream = stream or sys.stdout
    encoding = getattr(stream, "encoding", None) or "ascii"
    stream.write(text.encode(encoding, errors="replace").decode(encoding, errors="replace") + "\n")
    stream.flush()


def _window(f: Finding) -> str:
    return "" if f.window is None else f"{f.window[0]:.1f}-{f.window[1]:.1f} s"


def _table(rows: list[tuple[str, ...]]) -> list[str]:
    widths = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    return [
        "  ".join(cell.ljust(w) for cell, w in zip(r, widths, strict=True)).rstrip() for r in rows
    ]


def _param_value(value: float) -> str:
    """A parameter value as `param set` takes it: no exponent, no trailing zeros (0.15, 40, 1)."""
    return np.format_float_positional(float(value), trim="-")


def _drag_grade(results: Results, key: str = "drag.grade") -> str | None:
    """The drag fit's grade letter (A, B, C or none), or None without a drag grade."""
    score = results.measures.get(key)
    if score is None or not 0 <= score < len(DRAG_LETTERS):
        return None
    return DRAG_LETTERS[int(score)]


def _value_cell(f: Finding, results: Results) -> str:
    """The value column. A drag number never goes without its grade: the finding that carries
    the grade shows it ("grade B"), and every other drag value is followed by it."""
    text = value_text(f)
    if f.job != "drag":
        return text
    if f.id.startswith("drag.hover."):
        grade_key = "hover.drag.grade"
    elif f.id.startswith("drag.cruise."):
        grade_key = "cruise.drag.fw.grade"
    elif f.id.startswith("drag.fw."):
        grade_key = "drag.fw.grade"
    else:
        grade_key = "drag.grade"
    drag_grade = _drag_grade(results, grade_key)
    if drag_grade is None:
        return text
    if grade_key in f.measures:
        return f"grade {drag_grade}"
    return f"{text} (grade {drag_grade})" if text else ""


def _crash_finding_key(f: Finding, crash_block: dict | None) -> tuple[int, str]:
    """Keep crash findings in investigation rank order: onset, suspects, timeline, ruled out."""
    if f.id in ("crash.status", "crash.onset"):
        return (0, f.id)
    if f.id.startswith("crash.suspect."):
        key = f.id.removeprefix("crash.suspect.")
        ranks = {s["key"]: int(s["rank"]) for s in (crash_block or {}).get("suspects", ())}
        return (ranks.get(key, 50), f.id)
    if f.id == "crash.timeline":
        return (100, f.id)
    if f.id == "crash.ruled_out":
        return (110, f.id)
    return (120, f.id)


def format_results(results: Results, json_path: Path) -> list[str]:
    """The plain-text report: summary block, findings grouped by job, then the proposed
    parameters as `param set` lines to paste into the autopilot's console, after a `#` comment
    line for each note on them (where they come from, and each value that is not simply the
    measured one)."""
    lines = [f"Results: {json_path}", ""]
    if results.summary:
        lines.append("Summary")
        rows = [(e["label"], entry_text(e)) for e in results.summary.values()]
        lines += ["  " + line for line in _table(rows)]
        lines.append("")
    for job in JOBS:
        found = [f for f in results.findings if f.job == job]
        if not found:
            continue
        if job == "crash":
            found.sort(key=lambda f: _crash_finding_key(f, results.crash))
        lines.append(f"{job.capitalize()} findings")
        rows = [("level", "finding", "value", "limit", "window")]
        rows += [(f.level, f.title, _value_cell(f, results), limit_text(f), _window(f))
                 for f in found]
        lines += ["  " + line for line in _table(rows)]
        lines.append("")
    if results.proposals:
        lines.append("Proposed parameters")
        lines += [f"# {note}" for note in results.proposal_notes or []]
        lines += [f"param set {name} {_param_value(value)}"
                  for name, value in results.proposals.items()]
        lines.append("")
    for item in results.not_applicable:
        lines.append(f"Not applicable: {item['analyzer']} ({item['reason']})")
    lines += _check_lines(results)
    return lines


def _selection(row: dict) -> str:
    """`over <when> (<selected> s)` for a check with a `when`, else nothing."""
    if not row.get("when"):
        return ""
    seconds = row.get("selected_s")
    return f"over {row['when']}" + ("" if seconds is None else f" ({seconds:.0f} s)")


def _check_lines(results: Results) -> list[str]:
    """The checks that no finding in the table carries (a measure the flight did not give) and
    the checks with a `when` (with the selection and its seconds), then the count of every
    outcome."""
    block = results.checks
    if not block or not block.get("results"):
        return []
    lines = [""] if results.not_applicable else []
    source = block.get("file", "")
    vehicle = f", vehicle {block['vehicle']}" if block.get("vehicle") else ""
    lines.append(f"Checks ({source}{vehicle})")
    listed = [r for r in block["results"] if r.get("finding") is None or r.get("when")]
    if listed:
        rows = [(r["outcome"], r["name"], r["measure"], _selection(r)) for r in listed]
        lines += ["  " + line for line in _table(rows)]
    counts = count_outcomes(block)
    lines.append(
        f"  {counts['pass']} passed, {counts['warning']} warnings, {counts['fail']} failed, "
        f"{counts[NOT_MEASURED]} not measured"
    )
    return lines


def _holdout_every(text: str) -> int:
    """--holdout-every's value: an integer of at least 2 (1 would hold out everything)."""
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not a whole number") from None
    if value < 2:
        raise argparse.ArgumentTypeError(f"{value}: must be at least 2 (1 holds out every block)")
    return value


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="spectra-flight",
        description="PX4 flight log analysis",
        epilog="exit codes: 0 no failing finding (crash, model, validate, export, replay-plan, "
        "compare: the files written or report printed); 1 at least one finding of level fail (a "
        "check of level fail that does not hold); 2 usage or input error (missing or unreadable "
        "log, invalid check, vehicle or model file, a log the model cannot use, a model that "
        "cannot be exported to the target, a log with nothing to replay, a plan of another log); "
        "3 internal error",
    )
    parser.add_argument("--version", action="version", version=f"spectra-flight {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("analyze", help="analyze a ULog file and write its results file")
    run.add_argument("log", type=Path, help="path to the .ulg file")
    run.add_argument("--out", type=Path, help="output folder (default: the log's folder)")
    run.add_argument(
        "--checks",
        type=Path,
        help="check file (YAML) that sets the limits; default: the built-in checks",
    )
    run.add_argument(
        "--vehicle",
        type=Path,
        help="vehicle data file (YAML): mass, reference areas, propulsion, wing",
    )
    run.add_argument(
        "--catalog",
        action="append",
        type=Path,
        default=[],
        help="extra propulsion catalog YAML file or directory (repeatable)",
    )
    run.add_argument(
        "--mass-kg", type=float, help="take-off mass for this log; overrides the vehicle file"
    )
    run.add_argument(
        "--model",
        type=Path,
        help="model file (YAML, from `spectra-flight model`) to score this log against: the "
        "validation job",
    )
    run.add_argument(
        "--fit",
        choices=FITS,
        default=FITS[0],
        help="how the multicopter model is fitted: accurate (default: the whole flight at the "
        "full rate, up to about a minute on a long flight) or fast (a few seconds, coarser)",
    )
    run.add_argument(
        "--html",
        action="store_true",
        help="also write a standalone offline HTML report (<stem>.html) beside the results file",
    )
    mode = run.add_mutually_exclusive_group()
    mode.add_argument("--quiet", action="store_true", help="print only the results path")
    mode.add_argument(
        "--progress-json",
        action="store_true",
        help="print one JSON object per line: progress, then {'done': path}",
    )
    listing = sub.add_parser(
        "measures", help="list the measures a check can name, with their values on a log"
    )
    listing.add_argument("log", type=Path, nargs="?", help="a .ulg file to take the values from")
    fit = sub.add_parser(
        "model",
        help="fit the vehicle model (multicopter, fixed-wing, or VTOL) to one or more logs and "
        "write the model file",
    )
    fit.add_argument("logs", type=Path, nargs="+", metavar="LOG", help="the .ulg files to fit")
    fit.add_argument("--out", type=Path, required=True, help="the model file to write (YAML)")
    fit.add_argument(
        "--vehicle",
        type=Path,
        help="vehicle data file (YAML): mass, rotor positions, torque per thrust, inertia",
    )
    fit.add_argument(
        "--catalog",
        action="append",
        type=Path,
        default=[],
        help="extra propulsion catalog YAML file or directory (repeatable)",
    )
    fit.add_argument(
        "--mass-kg", type=float, help="take-off mass for all the logs; overrides the vehicle file"
    )
    fit.add_argument(
        "--holdout-every", type=_holdout_every, metavar="N",
        help="leave every Nth 20 s block of each log's in-air time out of the fit (N >= 2) and "
        "record the spans in the model file, for validation",
    )
    fit.add_argument(
        "--holdout-log", type=Path, action="append", default=[], metavar="LOG",
        help="leave this whole log out of the fit and record it in the model file (repeatable; "
        "it need not be among the LOGs)",
    )
    fit.add_argument(
        "--refine-oe", action=argparse.BooleanOptionalAction, default=True,
        help="run Level-2 multiple-shooting output-error refinement after Level-1 identification "
             "(default: enabled; use --no-refine-oe for Level-1 only)",
    )
    fit.add_argument(
        "--quiet", action="store_true",
        help="print only the model file's path (no progress on stderr)",
    )
    check = sub.add_parser(
        "validate",
        help="score a model file on logs, pooled, and write MODEL.validation.json",
    )
    check.add_argument("model", type=Path, help="the model file (YAML, from `spectra-flight "
                       "model`)")
    check.add_argument("logs", type=Path, nargs="+", metavar="LOG", help="the .ulg files to "
                       "score: flights the model never saw, or ones it held out spans of")
    check.add_argument(
        "--vehicle",
        type=Path,
        help="vehicle data file (YAML): mass, rotor positions, torque per thrust, inertia",
    )
    check.add_argument(
        "--catalog",
        action="append",
        type=Path,
        default=[],
        help="extra propulsion catalog YAML file or directory (repeatable)",
    )
    check.add_argument("--out", type=Path, help="the validation file to write (JSON; default: "
                       "MODEL.validation.json beside the model)")
    check.add_argument(
        "--mode",
        choices=("conditional", "strict"),
        default="conditional",
        help="validation mode: conditional (default, allows missing trims/V_ref/drag wind to be "
             "estimated on the scored flight and reports them) or strict (frozen model parameters, "
             "no refitting on scored data)",
    )
    check.add_argument(
        "--wind",
        metavar="NORTH,EAST",
        help="independent horizontal wind (m/s NED, e.g. '3.0,-1.5') for air-relative velocity",
    )
    check.add_argument(
        "--quiet", action="store_true",
        help="print only the validation file's path (no progress on stderr)",
    )
    export = sub.add_parser(
        "export",
        help="write a model file to a simulator (--to NAME), with a manifest of what went out",
    )
    export.add_argument("model", type=Path, nargs="?", help="the model file (YAML, from "
                        "`spectra-flight model`)")
    export.add_argument("--to", metavar="NAME", help="the target: see --list")
    export.add_argument("--out", type=Path, help="the folder to write: it must not exist, be "
                        "empty or hold an earlier export")
    export.add_argument("--mass-kg", type=float, help="the vehicle's mass; default: the model's")
    export.add_argument("--thr-mdl-fac", type=float, metavar="F",
                        help="the vehicle's flown THR_MDL_FAC; default: the model's flights'")
    export.add_argument("--name", help="the exported vehicle's name; default: the model's")
    export.add_argument(
        "--vtol-model",
        choices=("blended", "component"),
        default="blended",
        help="VTOL MATLAB dynamics model: blended (scalar hover/cruise blend, default) or "
        "component (continuous rotor slipstream + post-stall wing/tail strips)",
    )
    export.add_argument("--list", action="store_true", help="print the registered targets")
    export.add_argument("--quiet", action="store_true", help="print only the folder written")
    replay = sub.add_parser(
        "replay-plan",
        help="write a log's attitude and thrust setpoint segments and its controller parameters, "
        "to fly in a simulator (plan.json, controller.params)",
    )
    replay.add_argument("log", type=Path, help="path to the .ulg file")
    replay.add_argument("--to", metavar="NAME", required=True,
                        help="the target the plan is flown on (see export --list): it decides "
                        "the rotor order of the allocation geometry")
    replay.add_argument("--out", type=Path, required=True, help="the folder to write: it must "
                        "not exist, be empty or hold an earlier plan")
    replay.add_argument("--segment-s", type=float, default=SEGMENT_S, metavar="S",
                        help=f"the length of a segment (default {SEGMENT_S:g} s)")
    replay.add_argument("--max-s", type=float, default=MAX_S, metavar="S",
                        help=f"the most time to keep, the most active segments first (default "
                        f"{MAX_S:g} s)")
    replay.add_argument("--quiet", action="store_true", help="print only the folder written")
    compare = sub.add_parser(
        "compare",
        help="compare a log with its simulated replay, segment by segment, and write "
        "SIM.comparison.json",
    )
    compare.add_argument("real", type=Path, help="the real flight's .ulg file")
    compare.add_argument("sim", type=Path, help="the simulated replay's .ulg file")
    compare.add_argument("--plan", type=Path, required=True,
                         help="the replay plan flown (plan.json, from `spectra-flight "
                         "replay-plan` of the real log)")
    compare.add_argument("--out", type=Path, help="the comparison file to write (JSON; default: "
                         "SIM.comparison.json beside the simulated log)")
    compare.add_argument("--quiet", action="store_true",
                         help="print only the comparison file's path")
    crash_cmd = sub.add_parser(
        "crash",
        help="investigate a crash or in-flight incident: onset, timeline, and ranked suspects",
    )
    crash_cmd.add_argument("log", type=Path, help="path to the .ulg file")
    crash_cmd.add_argument(
        "--model", type=Path,
        help="model file (YAML) for physical residual and per-rotor failure counterfactuals",
    )
    crash_cmd.add_argument(
        "--vehicle", type=Path, help="vehicle data file (YAML) for rotor geometry / mass"
    )
    crash_cmd.add_argument(
        "--catalog",
        action="append",
        type=Path,
        default=[],
        help="extra propulsion catalog YAML file or directory (repeatable)",
    )
    crash_cmd.add_argument(
        "--mass-kg", type=float, help="take-off mass for this log; overrides the vehicle file"
    )
    crash_cmd.add_argument(
        "--out", type=Path,
        help="optional output folder to write <stem>.results.json (+ derived signals)",
    )
    crash_cmd.add_argument("--quiet", action="store_true", help="print only the results path")
    report_cmd = sub.add_parser(
        "report",
        help="render a standalone offline HTML report from a .results.json file",
    )
    report_cmd.add_argument("results", type=Path, help="path to the .results.json file")
    report_cmd.add_argument(
        "--out",
        type=Path,
        help="output HTML path (default: <stem>.html beside the results file)",
    )
    report_cmd.add_argument(
        "--log",
        type=Path,
        help="optional .ulg file to plot raw topic signals (default: recorded log path if present)",
    )
    report_cmd.add_argument(
        "--no-plots",
        action="store_true",
        help="skip SVG plot rendering for a faster summary-only report",
    )
    report_cmd.add_argument("--quiet", action="store_true", help="print only the HTML path")
    diff_cmd = sub.add_parser(
        "diff",
        help="compare two flights (.ulg or .results.json): checks, measures, and PX4 parameters",
    )
    diff_cmd.add_argument("baseline", type=Path, help="baseline .ulg or .results.json file")
    diff_cmd.add_argument("candidate", type=Path, help="candidate .ulg or .results.json file")
    diff_cmd.add_argument(
        "--checks", type=Path, help="check file (YAML) evaluated on both flights"
    )
    diff_cmd.add_argument(
        "--vehicle", type=Path, help="vehicle data file (YAML) used when analyzing .ulg inputs"
    )
    diff_cmd.add_argument(
        "--catalog",
        action="append",
        type=Path,
        default=[],
        help="extra propulsion catalog YAML file or directory (repeatable)",
    )
    diff_cmd.add_argument(
        "--mass-kg", type=float, help="take-off mass override when analyzing .ulg inputs"
    )
    diff_cmd.add_argument("--job", choices=JOBS, help="filter measures table to one job")
    diff_cmd.add_argument(
        "--changed-only", action="store_true", help="show only checks and measures that changed"
    )
    diff_cmd.add_argument("--out", type=Path, help="optional path to write diff JSON")
    diff_cmd.add_argument("--html", type=Path, help="optional path to write offline HTML diff")
    diff_cmd.add_argument(
        "--fail-on-regression",
        action="store_true",
        help="exit 1 when any check regresses from baseline to candidate",
    )
    diff_cmd.add_argument(
        "--quiet", action="store_true", help="print only the verdict (or --out path)"
    )

    cat_cmd = sub.add_parser(
        "catalog",
        help="browse, solve, and import standard propulsion hardware (motors, ESCs, props, packs)",
    )
    cat_sub = cat_cmd.add_subparsers(dest="catalog_action", required=True)
    cat_choices = ("motor", "esc", "propeller", "battery", "combo", "bench_combo")

    cat_list = cat_sub.add_parser("list", help="list catalog components")
    cat_list.add_argument("--category", choices=cat_choices, help="filter to one category")
    cat_list.add_argument("--tag", help="filter to entries carrying this tag")
    cat_list.add_argument("--catalog", action="append", type=Path, default=[])

    cat_search = cat_sub.add_parser("search", help="search catalog entries by keyword")
    cat_search.add_argument("query", help="search text (matched across id, brand, model, tags)")
    cat_search.add_argument("--category", choices=cat_choices, help="filter to one category")
    cat_search.add_argument("--catalog", action="append", type=Path, default=[])

    cat_show = cat_sub.add_parser("show", help="show full datasheet fields for one component ID")
    cat_show.add_argument("id", help="component ID or alias")
    cat_show.add_argument("--catalog", action="append", type=Path, default=[])

    cat_solve = cat_sub.add_parser("solve", help="solve thrust curve, kappa & margins for a setup")
    cat_solve.add_argument("--motor", help="motor catalog ID")
    cat_solve.add_argument("--esc", help="ESC catalog ID")
    cat_solve.add_argument("--propeller", help="propeller catalog ID")
    cat_solve.add_argument("--battery", help="battery catalog ID")
    cat_solve.add_argument("--cells", type=int, help="LiPo cell count (S)")
    cat_solve.add_argument("--voltage", type=float, help="explicit pack nominal voltage [V]")
    cat_solve.add_argument("--rotors", type=int, default=1, help="number of rotors (default 1)")
    cat_solve.add_argument("--mass-kg", type=float, help="take-off mass [kg] for hover/TWR check")
    cat_solve.add_argument("--rho", type=float, default=RHO_ISA, help="air density [kg/m^3]")
    cat_solve.add_argument(
        "--airspeed",
        type=float,
        default=0.0,
        help="forward airspeed [m/s] for dynamic C_T(J)/C_Q(J) cruise thrust (default 0)",
    )
    cat_solve.add_argument(
        "--physics-only", action="store_true", help="skip bench combo tables and use physics solver"
    )
    cat_solve.add_argument("--json", action="store_true", help="output solution as JSON")
    cat_solve.add_argument("--catalog", action="append", type=Path, default=[])

    cat_apc = cat_sub.add_parser("import-apc", help="import an APC PER3_*.dat file to catalog YAML")
    cat_apc.add_argument("file", type=Path, help="APC .dat file")
    cat_apc.add_argument("--id", dest="entry_id", help="custom component ID slug")
    cat_apc.add_argument("--blades", type=int, default=2, help="blade count (default 2)")
    cat_apc.add_argument("--brand", default="APC", help="brand label (default APC)")
    cat_apc.add_argument("--out", type=Path, help="output YAML file (default: user catalog dir)")

    cat_csv = cat_sub.add_parser(
        "import-csv", help="import an RCbenchmark / Tyto thrust-stand CSV to catalog YAML"
    )
    cat_csv.add_argument("file", type=Path, help="thrust-stand CSV file")
    cat_csv.add_argument("--motor", required=True, help="motor catalog ID")
    cat_csv.add_argument("--propeller", required=True, help="propeller catalog ID")
    cat_csv.add_argument("--esc", help="optional ESC catalog ID")
    cat_csv.add_argument("--voltage", type=float, help="test voltage [V] if CSV has no voltage col")
    cat_csv.add_argument(
        "--pwm-min", type=float, default=1000.0, help="PWM min [us] (default 1000)"
    )
    cat_csv.add_argument(
        "--pwm-max", type=float, default=2000.0, help="PWM max [us] (default 2000)"
    )
    cat_csv.add_argument("--id", dest="entry_id", help="custom bench_combo ID slug")
    cat_csv.add_argument("--out", type=Path, help="output YAML file (default: user catalog dir)")

    pre = sub.add_parser(
        "preflight",
        help="assemble a pre-flight vehicle model YAML from hardware specs before first flight",
    )
    pre.add_argument("vehicle", type=Path, help="vehicle specification YAML file")
    pre.add_argument("--out", type=Path, required=True, help="output model YAML file")
    pre.add_argument("--mass-kg", type=float, default=None, help="override total mass in kg")

    stab = sub.add_parser(
        "stability",
        help="solve equilibrium trim, 3-param attitude linearization (A, B), modes, and rank",
    )
    stab.add_argument("model", type=Path, help="vehicle model YAML file")
    stab.add_argument(
        "--airspeed",
        type=float,
        default=None,
        help="trim airspeed in m/s (default: 0 for MC/VTOL hover, trim airspeed for fixed-wing)",
    )
    stab.add_argument(
        "--climb-deg", type=float, default=0.0, help="flight-path angle gamma in deg (default 0)"
    )
    stab.add_argument(
        "--turn-rate-deg-s",
        type=float,
        default=0.0,
        help="coordinated turn rate in deg/s (default 0)",
    )
    stab.add_argument(
        "--heading-deg", type=float, default=0.0, help="heading angle psi in deg (default 0)"
    )
    stab.add_argument(
        "--wind",
        type=str,
        default=None,
        help="ambient NED wind as 'N,E,D' or 'N,E' in m/s (default 0,0,0)",
    )
    stab.add_argument("--rho", type=float, default=RHO_ISA, help="air density in kg/m^3")
    stab.add_argument(
        "--tilt",
        type=float,
        default=None,
        help="optional VTOL nacelle tilt hint in [0, 1]",
    )
    stab.add_argument("--mass-kg", type=float, default=None, help="override vehicle mass in kg")
    stab.add_argument(
        "--require-lateral",
        action="store_true",
        help="fail if lateral sideslip derivatives are absent",
    )
    stab.add_argument("--out", type=Path, default=None, help="write full stability JSON to path")
    stab.add_argument("--json", action="store_true", help="print full stability JSON to stdout")
    return parser


def _measures(args: argparse.Namespace) -> int:
    values: dict[str, float] | None = None
    if args.log is not None:
        try:
            log = pipeline_module.load_ulog(args.log, required_topics(ALL) | _ALWAYS_TOPICS)
        except (OSError, ValueError) as exc:
            _write(f"spectra-flight: error: {exc}", sys.stderr)
            return EXIT_USAGE
        try:
            values = analyze_log(log, ALL)[0].measures
        except Exception as exc:
            _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
            return EXIT_INTERNAL
    rows = [("measure", "unit", "job", *(["value"] if values is not None else []), "selection",
             "description")]
    for name, (info, job) in catalogue().items():
        row = [name, info.unit, job]
        if values is not None:
            value = values.get(name)
            row.append(format_number(value) or NOT_MEASURED)
        rows.append((*row, info.selection, info.description))
    for line in _table(rows):
        _write(line)
    return EXIT_OK


def _analyze(args: argparse.Namespace) -> int:
    def progress(stage: str, fraction: float) -> None:
        if args.progress_json:
            _write(json.dumps({"stage": stage, "fraction": round(fraction, 4)}))

    try:
        checks = None if args.checks is None else load_checks(args.checks)
        vehicle_data = (
            None
            if args.vehicle is None
            else load_vehicle_file(args.vehicle, extra_catalogs=args.catalog)
        )
        if args.mass_kg is not None:
            vehicle_data = with_mass(vehicle_data, args.mass_kg)
        model = model_sha256 = None
        if args.model is not None:
            model, model_sha256 = read_model_file(args.model), file_sha256(args.model)
        out_dir = args.out
        if out_dir is not None:
            out_dir.mkdir(parents=True, exist_ok=True)
        json_path = analyze(
            args.log, out_dir, analyzers=ALL, progress=progress, checks=checks,
            vehicle_data=vehicle_data, model=model, model_sha256=model_sha256, fit=args.fit,
        )
        results = read_results(json_path)
        html_path = write_html_report(json_path, log_path=args.log) if args.html else None
    except (OSError, InputError, CheckFileError, VehicleFileError, ModelFileError,
            ReportError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:  # anything else is a bug; keep it apart from "a finding failed"
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.progress_json:
        _write(json.dumps({"done": str(json_path)}))
    elif args.quiet:
        _write(str(json_path))
    else:
        for line in format_results(results, json_path):
            _write(line)
        if html_path is not None:
            _write(f"HTML report: {html_path}")
    return EXIT_FAIL if results.worst_level() == "fail" else EXIT_OK


def format_model(model: ModelFile, path: Path) -> list[str]:
    """The plain-text report of a model file: its flights and every coefficient."""
    lines = [f"Model: {path}", f"Vehicle: {model.vehicle} ({model.type}), "
             f"{len(model.flights)} flight{'s' if len(model.flights) != 1 else ''}"]
    for flight in model.flights:
        lines.append(f"  {flight['log']}")
        spans = flight.get("holdout_s") or []
        if spans:
            seconds = sum(t1 - t0 for t0, t1 in spans)
            lines.append(f"    held out: {seconds:.0f} s in {len(spans)} "
                         f"span{'s' if len(spans) != 1 else ''}")
    lines.append("")
    lines.append("Coefficients")
    rows = [("coefficient", "value", "unit", "grade", "source")]
    rows += [(name, format_number(c.value) or "-", c.unit, c.grade, c.source)
             for name, c in model.coefficients.items()]
    lines += ["  " + line for line in _table(rows)]
    if not any(c.source == "identified" for c in model.coefficients.values()):
        lines.append("")
        lines.append("No coefficient was identified from these logs: every one is given, held "
                     "or not determined (the notes in the file say why, and what to fly).")
    return lines


def _model(args: argparse.Namespace) -> int:
    def progress(stage: str, fraction: float) -> None:
        if not args.quiet and stage != "done":
            _write(f"spectra-flight: {stage}", sys.stderr)

    clash = next((log for log in [*args.logs, *args.holdout_log] if same_file(args.out, log)),
                 None)
    if clash is not None:
        _write(f"spectra-flight: error: --out {args.out} is one of the logs ({clash}); the "
               "model file would overwrite it", sys.stderr)
        return EXIT_USAGE
    try:
        vehicle_data = (
            None
            if args.vehicle is None
            else load_vehicle_file(args.vehicle, extra_catalogs=args.catalog)
        )
        if args.mass_kg is not None:
            vehicle_data = with_mass(vehicle_data, args.mass_kg)
        model, warnings = build_model(
            args.logs, vehicle_data, progress, holdout_every=args.holdout_every,
            holdout_logs=args.holdout_log, refine_oe=bool(getattr(args, "refine_oe", True)))
        args.out.parent.mkdir(parents=True, exist_ok=True)
        write_model_file(model, args.out)
    except (OSError, VehicleFileError, ModelBuildError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    # anything else is a bug; a ModelFileError too: the engine built a model that would not
    # read back
    except Exception as exc:
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    for warning in warnings:
        _write(f"spectra-flight: warning: {warning}", sys.stderr)
    if args.quiet:
        _write(str(args.out))
    else:
        for line in format_model(model, args.out):
            _write(line)
    return EXIT_OK


def _score_cells(axis: str, s: AxisScore) -> tuple[str, str]:
    """(error, level 1 error) of an axis's score: the thrust's error is its bias."""
    if axis == "thrust":
        error = "-" if s.bias_pct is None else f"{round(s.bias_pct, 1) + 0.0:+.1f} %"  # no -0.0
    else:
        error = "-" if s.error is None else f"{s.error:.3g}"
    return error, "-" if s.accel_error is None else f"{s.accel_error:.3g}"


def format_validation(report: ValidationReport, path: Path) -> list[str]:
    """The plain-text report of a validation file: the pooled scores, axis by regime (the drag
    over the whole flights only), then one line per log with its scope."""
    count = f"{len(report.logs)} log{'s' if len(report.logs) != 1 else ''}"
    if report.scope == "in_sample":
        said = "the pooled scores are in-sample, graded C at best"
    else:
        said = "the pooled scores are on data the fit did not see"
        if report.axes["drag"].in_sample:  # the drag job fits whole logs
            said += "; the drag: in-sample, see its note"
    lines = [f"Validation: {path}", f"Model: sha256 {report.model_sha256}",
             f"Scope: {report.scope} ({count}; {said})",
             f"Mode: {report.mode}", ""]
    rows = [("axis", "regime", "windows", "error", "level 1", "grade", "note")]
    for axis in VALIDATION_AXES:
        regimes = [("all", report.axes[axis])]
        if axis != "drag":
            regimes += [(r.replace("_", " "), report.regimes[r][axis]) for r in REGIMES]
        for regime, s in regimes:
            rows.append((axis, regime, str(s.windows), *_score_cells(axis, s), s.grade, s.note))
    lines.append("Pooled scores (error: level 2 for roll, pitch and yaw, the bias for thrust, "
                 "level 1 for drag; windows: drag samples for drag)")
    lines += ["  " + line for line in _table(rows)]
    lines.append("")
    lines.append("Logs")
    pooled_drag_in_sample = report.axes["drag"].in_sample
    rows = []
    for entry in report.logs:
        left_out = []
        if entry["scope"] == "in_sample" and report.scope != "in_sample":
            left_out.append("left out of the pooled scores (in-sample)")
        elif entry["axes"]["drag"].in_sample and not pooled_drag_in_sample:
            # not excited: no sums to pool; else the drag job fitted this log
            why = ("not excited" if entry["axes"]["drag"].note.startswith("not excited")
                   else "in-sample")
            left_out.append(f"its drag left out of the pooled drag ({why})")
        windows = max(entry["axes"][axis].windows for axis in ("roll", "pitch", "yaw", "thrust"))
        rows.append((entry["log"], entry["scope"], f"{windows} windows",
                     "; ".join([*left_out, entry["scope_note"]])))
    lines += ["  " + line for line in _table(rows)]
    return lines


def _validate(args: argparse.Namespace) -> int:
    def progress(stage: str, fraction: float) -> None:
        if not args.quiet and stage != "done":
            _write(f"spectra-flight: {stage}", sys.stderr)

    out = args.out if args.out is not None else validation_path(args.model)
    if same_file(out, args.model):
        _write(f"spectra-flight: error: --out {out} is the model file; the validation file "
               "would overwrite it", sys.stderr)
        return EXIT_USAGE
    clash = next((log for log in args.logs if same_file(out, log)), None)
    if clash is not None:
        _write(f"spectra-flight: error: --out {out} is one of the logs ({clash}); the "
               "validation file would overwrite it", sys.stderr)
        return EXIT_USAGE
    wind_ne: tuple[float, float] | None = None
    if getattr(args, "wind", None) is not None:
        parts = [p.strip() for p in str(args.wind).split(",")]
        if len(parts) != 2:
            _write("spectra-flight: error: --wind must be NORTH,EAST (m/s NED)", sys.stderr)
            return EXIT_USAGE
        try:
            wind_ne = (float(parts[0]), float(parts[1]))
        except ValueError:
            _write(f"spectra-flight: error: invalid --wind {args.wind!r}", sys.stderr)
            return EXIT_USAGE
    mode = getattr(args, "mode", "conditional")
    try:
        vehicle_data = (
            None
            if args.vehicle is None
            else load_vehicle_file(args.vehicle, extra_catalogs=args.catalog)
        )
        model, model_sha256 = read_model_file(args.model), file_sha256(args.model)
        report = validate_logs(model, model_sha256, args.logs, vehicle_data, progress,
                               mode=mode, wind_ne=wind_ne)
        out.parent.mkdir(parents=True, exist_ok=True)
        write_validation(report, out)
    except (OSError, VehicleFileError, ModelFileError, ValidationError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:  # anything else is a bug
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.quiet:
        _write(str(out))
    else:
        for line in format_validation(report, out):
            _write(line)
    return EXIT_OK


def format_export(result: Export, out_dir: Path, validation_line: str | None) -> list[str]:
    """The plain-text report of an export: the files written, what was assumed and dropped, and
    the validation line when the model is not validated."""
    lines = [f"Export: {out_dir} ({result.target_version})", "Files"]
    lines += [f"  {out_dir / name}" for name in (*result.files, "manifest.json", "MANIFEST.md")]
    for title, notes in (("Assumed", result.assumed), ("Dropped", result.dropped)):
        lines += ["", title]
        lines += [f"  {n.what}: {n.text}" for n in notes] or ["  nothing"]
    if validation_line is not None:
        lines += ["", validation_line]
    return lines


def _export(args: argparse.Namespace) -> int:
    registered = export_module.exporters()
    if args.list:
        for name in sorted(registered):
            _write(name)
        return EXIT_OK
    missing = [flag for flag, value in (("MODEL", args.model), ("--to", args.to),
                                        ("--out", args.out)) if value is None]
    if missing:
        _write(f"spectra-flight: error: export needs {', '.join(missing)}", sys.stderr)
        return EXIT_USAGE
    if args.to not in registered:
        _write(f"spectra-flight: error: no exporter named {args.to!r}; registered: "
               f"{', '.join(sorted(registered)) or 'none'}", sys.stderr)
        return EXIT_USAGE
    try:
        model = read_model_file(args.model)
        options = ExportOptions(
            args.mass_kg, args.thr_mdl_fac, args.name, vtol_model=args.vtol_model
        )
        result = write_export(model, args.model, args.to, options, args.out)
        _, validation_line = validation_block(args.model, file_sha256(args.model))
    except (OSError, ModelFileError, ExportError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:  # anything else is a bug
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.quiet:
        _write(str(args.out))
    else:
        for line in format_export(result, args.out, validation_line):
            _write(line)
    return EXIT_OK


def format_replay(plan: Plan, out_dir: Path) -> list[str]:
    """The plain-text report of a replay plan: the files written, the segments (start, length,
    lowest height), the skipped stretches, and the plan's notes and those on the controller
    parameters."""
    seconds = sum(len(s.roll_deg) for s in plan.segments) / plan.sample_hz
    count = f"{len(plan.segments)} segment{'s' if len(plan.segments) != 1 else ''}"
    lines = [f"Replay plan: {out_dir} ({count}, {seconds:.1f} s, from {plan.log}, for "
             f"{plan.target})", "Files", f"  {out_dir / 'plan.json'}",
             f"  {out_dir / 'controller.params'}", "", "Segments"]
    rows = [("start", "length", "lowest")]
    rows += [(f"{s.t0:.1f} s", f"{len(s.roll_deg) / plan.sample_hz:.1f} s",
              "-" if s.min_height_m is None else f"{s.min_height_m:.1f} m")
             for s in plan.segments]
    lines += ["  " + line for line in _table(rows)]
    lines += ["", "Skipped"]
    lines += [f"  {span_text(s['t0'], s['t1'])}  {s['reason']}" for s in plan.skipped] or [
        "  nothing"]
    lines += ["", "Notes"]
    lines += [f"  {note}" for note in [*plan.notes, *plan.controller_notes]] or ["  nothing"]
    return lines


def _replay_plan(args: argparse.Namespace) -> int:
    registered = export_module.exporters()
    if args.to not in registered:
        _write(f"spectra-flight: error: no target named {args.to!r}; registered: "
               f"{', '.join(sorted(registered)) or 'none'}", sys.stderr)
        return EXIT_USAGE
    try:
        try:
            log = pipeline_module.load_ulog(args.log, REPLAY_TOPICS | _ALWAYS_TOPICS)
        except ValueError as exc:  # not a readable ULog
            raise InputError(str(exc)) from exc
        sha256 = file_sha256(args.log)
        plan = plan_replay(build_context(log), args.log.name, sha256, args.to,
                           args.segment_s, args.max_s)
        # the log's own allocation geometry: the simulated PX4 splits the torque as the real
        # one did (the physical arms belong to the export)
        controller, notes = controller_params(log.params, rotor_geometry(log.params, None),
                                              args.to)
        plan = replace(plan, controller_notes=notes)
        write_plan(plan, controller, args.out)
    except (OSError, InputError, GeometryError, ReplayError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:  # anything else is a bug
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.quiet:
        _write(str(args.out))
    else:
        for line in format_replay(plan, args.out):
            _write(line)
    return EXIT_OK


def comparison_path(sim: Path) -> Path:
    """SIM.comparison.json beside the simulated log (flight.ulg: flight.comparison.json)."""
    return sim.with_name(f"{sim.stem}.comparison.json")


def _load_for_compare(path: Path):
    try:
        return pipeline_module.load_ulog(
            path, COMPARE_TOPICS | REPLAY_TOPICS | _ALWAYS_TOPICS
            | required_topics(tuning_module.ANALYZERS))
    except ValueError as exc:  # not a readable ULog
        raise InputError(str(exc)) from exc


def _compare(args: argparse.Namespace) -> int:
    out = args.out if args.out is not None else comparison_path(args.sim)
    clash = next((p for p in (args.real, args.sim, args.plan) if same_file(out, p)), None)
    if clash is not None:
        _write(f"spectra-flight: error: --out {out} is one of the inputs ({clash}); the "
               "comparison would overwrite it", sys.stderr)
        return EXIT_USAGE
    try:
        plan = read_plan(args.plan)
        real_log, sim_log = _load_for_compare(args.real), _load_for_compare(args.sim)
        comparison: Comparison = compare_logs(
            build_context(real_log), file_sha256(args.real), build_context(sim_log),
            file_sha256(args.sim), plan)
        out.parent.mkdir(parents=True, exist_ok=True)
        write_comparison(comparison, out)
    except (OSError, InputError, ReplayError, CompareError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:  # anything else is a bug
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.quiet:
        _write(str(out))
    else:
        for line in [f"Comparison: {out}", *format_comparison(comparison, args.real, args.sim)]:
            _write(line)
    return EXIT_OK


def format_crash(results: Results, json_path: Path | None = None) -> list[str]:
    """Full crash investigation report: onset, model check, ranked suspects, timeline, ruled out."""
    lines: list[str] = []
    if json_path is not None:
        lines += [f"Results: {json_path}", ""]
    block = results.crash or {}
    if not block.get("detected"):
        lines.append("Crash investigation: no crash or loss of control detected.")
        return lines

    sev = str(block.get("severity", "crash")).upper()
    t_onset = block.get("t_onset")
    t_event = block.get("t_event")
    win = block.get("window")
    lines.append(f"Incident ({sev})")
    lines.append(f"  Onset:   t = {t_onset:.2f} s" if t_onset is not None else "  Onset:   unknown")
    if t_event is not None and (t_onset is None or abs(t_event - t_onset) > 0.05):
        lines.append(f"  Trigger: t = {t_event:.2f} s")
    if win:
        lines.append(f"  Window:  {win[0]:.1f}-{win[1]:.1f} s")
    if block.get("backtracked_from"):
        lines.append(f"  Traced:  {block['backtracked_from']}")
    for tr in block.get("triggers", ()):
        lines.append(f"  - [{tr['kind']}] t = {tr['t']:.2f} s: {tr['detail']}")
    lines.append("")

    mg = block.get("model_gap")
    if mg and mg.get("checked"):
        lines.append("Physical model check")
        lines.append(f"  {mg['note']}")
        lines.append("")

    suspects = block.get("suspects", ())
    active = [s for s in suspects if s["status"] in ("strong", "possible", "secondary")]
    lines.append("Ranked candidate causes")
    if active:
        rows = [("rank", "evidence", "timing", "suspect", "first")]
        rows += [
            (str(s["rank"]), s["status"], s["timing"], s["title"],
             "" if s["first_t"] is None else f"{s['first_t']:.2f} s")
            for s in active
        ]
        lines += ["  " + line for line in _table(rows)]
        lines.append("")
        for s in active:
            lines.append(f"  {s['rank']}. {s['title']} [{s['status']}]: {s['summary']}")
    else:
        lines.append("  No specific suspect met evidence thresholds.")
    lines.append("")

    timeline = block.get("timeline", ())
    if timeline:
        lines.append("Pre-incident timeline")
        rows = [("t", "dt_onset", "category", "event")]
        rows += [
            (f"{e['t']:.2f} s", f"{e['dt_onset']:+.2f} s", e["category"], e["text"])
            for e in timeline
        ]
        lines += ["  " + line for line in _table(rows)]
        lines.append("")

    ruled = [s["title"] for s in suspects if s["status"] == "ruled_out"]
    unchecked = [f"{s['title']} ({s['summary'].rstrip('.')})"
                 for s in suspects if s["status"] == "not_checked"]
    if ruled:
        lines.append(f"Ruled out: {', '.join(ruled)}")
    if unchecked:
        lines.append("Not checked (missing topics):")
        lines += [f"  - {item}" for item in unchecked]
    return lines


def _crash(args: argparse.Namespace) -> int:
    try:
        vehicle_data = (
            None
            if args.vehicle is None
            else load_vehicle_file(args.vehicle, extra_catalogs=args.catalog)
        )
        if args.mass_kg is not None:
            vehicle_data = with_mass(vehicle_data, args.mass_kg)
        model = model_sha256 = None
        if args.model is not None:
            model, model_sha256 = read_model_file(args.model), file_sha256(args.model)
        if args.out is not None:
            args.out.mkdir(parents=True, exist_ok=True)
            json_path = analyze(
                args.log, args.out, analyzers=[crash_module.ANALYZER],
                vehicle_data=vehicle_data, model=model, model_sha256=model_sha256,
            )
            results = read_results(json_path)
        else:
            topics = required_topics([crash_module.ANALYZER]) | _ALWAYS_TOPICS
            try:
                log = pipeline_module.load_ulog(args.log, topics)
            except ValueError as exc:
                raise InputError(str(exc)) from exc
            results, _ = analyze_log(
                log, [crash_module.ANALYZER], vehicle_data=vehicle_data,
                model=model, model_sha256=model_sha256,
            )
            json_path = None
    except (OSError, InputError, VehicleFileError, ModelFileError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.quiet:
        _write(str(json_path) if json_path is not None else str(args.log))
    else:
        for line in format_crash(results, json_path):
            _write(line)
    return EXIT_OK


def _report(args: argparse.Namespace) -> int:
    try:
        html_path = write_html_report(
            args.results,
            args.out,
            log_path=args.log,
            include_plots=not args.no_plots,
        )
    except (OSError, ReportError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL
    if args.quiet:
        _write(str(html_path))
    else:
        _write(f"HTML report written: {html_path}")
    return EXIT_OK


def _diff(args: argparse.Namespace) -> int:
    try:
        checks = None if args.checks is None else load_checks(args.checks)
        vehicle_data = (
            None
            if args.vehicle is None
            else load_vehicle_file(args.vehicle, extra_catalogs=args.catalog)
        )
        if args.mass_kg is not None:
            vehicle_data = with_mass(vehicle_data, args.mass_kg)
        diff = diff_files(
            args.baseline, args.candidate, checks=checks, vehicle_data=vehicle_data,
            analyzers=ALL,
        )
        json_path = None if args.out is None else write_diff_json(diff, args.out)
        html_path = None if args.html is None else write_diff_html(diff, args.html)
    except (OSError, DiffError, InputError, CheckFileError, VehicleFileError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.quiet:
        _write(str(json_path or html_path or diff.verdict))
    else:
        for line in format_diff(diff, job=args.job, changed_only=args.changed_only):
            _write(line)
        if json_path is not None:
            _write(f"Diff JSON: {json_path}")
        if html_path is not None:
            _write(f"Diff HTML: {html_path}")
    if args.fail_on_regression and diff.regressed_count > 0:
        return EXIT_FAIL
    return EXIT_OK


def _norm_cat(category: str | None) -> str | None:
    return "bench_combo" if category == "combo" else category


def _catalog(args: argparse.Namespace) -> int:
    action = args.catalog_action
    try:
        if action in ("list", "search"):
            cat = load_catalog(args.catalog)
            category = _norm_cat(args.category)
            entries = (
                cat.list(category=category, tag=args.tag)
                if action == "list"
                else cat.search(args.query, category=category)
            )
            if not entries:
                _write("No matching catalog entries.")
                return EXIT_OK
            rows = [("id", "category", "label", "tags")]
            for e in entries:
                rows.append((e.id, e.category, e.label, ", ".join(e.tags)))
            for line in _table(rows):
                _write(line)
            return EXIT_OK

        if action == "show":
            cat = load_catalog(args.catalog)
            entry = cat.require(args.id)
            _write(f"id: {entry.id}")
            _write(f"category: {entry.category}")
            _write(f"label: {entry.label}")
            for field_name in entry.__dataclass_fields__:
                if field_name in ("id", "category", "brand", "model", "origin", "points"):
                    continue
                val = getattr(entry, field_name)
                if val is None or val == "" or val == ():
                    continue
                _write(f"{field_name}: {val}")
            if hasattr(entry, "points"):
                _write(f"points: {len(entry.points)}")
                p_rows = [("throttle", "thrust_n", "current_a", "rpm", "torque_nm")]
                for pt in entry.points:
                    p_rows.append(
                        (
                            f"{pt.throttle:.2f}",
                            f"{pt.thrust_n:.2f}",
                            "-" if pt.current_a is None else f"{pt.current_a:.1f}",
                            "-" if pt.rpm is None else f"{pt.rpm:.0f}",
                            "-" if pt.torque_nm is None else f"{pt.torque_nm:.4f}",
                        )
                    )
                for line in _table(p_rows):
                    _write("  " + line)
            return EXIT_OK

        if action == "solve":
            cat = load_catalog(args.catalog)
            sol = solve_propulsion(
                cat,
                PropulsionSpec(
                    motor_id=args.motor,
                    esc_id=args.esc,
                    propeller_id=args.propeller,
                    battery_id=args.battery,
                    battery_cells=args.cells,
                    voltage_v=args.voltage,
                    rotor_count=args.rotors,
                    mass_kg=args.mass_kg,
                    rho_kg_m3=args.rho,
                    physics_only=args.physics_only,
                    airspeed_m_s=args.airspeed,
                ),
            )
            if args.json:
                payload = {
                    "tier": sol.tier,
                    "voltage_v": sol.voltage_v,
                    "voltage_source": sol.voltage_source,
                    "cells_s": sol.cells_s,
                    "rho_kg_m3": sol.rho_kg_m3,
                    "airspeed_m_s": sol.airspeed_m_s,
                    "v_zero_thrust_m_s": sol.v_zero_thrust_m_s,
                    "prop_diameter_m": sol.prop_diameter_m,
                    "thrust_curve": [
                        {"throttle": u, "thrust_n": t} for u, t in sol.thrust_curve
                    ],
                    "thrust_curve_source": sol.thrust_curve_source,
                    "torque_to_thrust_m": sol.torque_to_thrust_m,
                    "torque_to_thrust_source": sol.torque_to_thrust_source,
                    "max_thrust_per_rotor_n": sol.max_thrust_per_rotor_n,
                    "total_max_thrust_n": sol.total_max_thrust_n,
                    "max_current_per_motor_a": sol.max_current_per_motor_a,
                    "hover_throttle": sol.hover_throttle,
                    "twr": sol.twr,
                    "propulsion_mass_kg": sol.propulsion_mass_kg,
                    "combo_id": sol.combo_id,
                    "warnings": list(sol.warnings),
                    "notes": list(sol.notes),
                }
                _write(json.dumps(payload, indent=2))
                return EXIT_OK
            _write(f"Source tier:      {sol.tier}" + (f" ({sol.combo_id})" if sol.combo_id else ""))
            if sol.voltage_v is not None:
                _write(f"Pack voltage:     {sol.voltage_v:.2f} V ({sol.voltage_source})")
            if sol.prop_diameter_m is not None:
                _write(f"Prop diameter:    {sol.prop_diameter_m:.4f} m")
            if sol.torque_to_thrust_m is not None:
                _write(
                    f"Torque/thrust k:  {sol.torque_to_thrust_m:.5f} m "
                    f"[{sol.torque_to_thrust_source}]"
                )
            if sol.max_thrust_per_rotor_n is not None:
                _write(
                    f"Max thrust:       {sol.max_thrust_per_rotor_n:.2f} N/rotor "
                    f"({sol.total_max_thrust_n:.2f} N total)"
                )
            if sol.v_zero_thrust_m_s is not None:
                _write(f"Zero-thrust V_0:  {sol.v_zero_thrust_m_s:.1f} m/s")
            if sol.max_current_per_motor_a is not None:
                _write(f"Max current:      {sol.max_current_per_motor_a:.1f} A/motor")
            if sol.twr is not None:
                ht = "-" if sol.hover_throttle is None else f"{sol.hover_throttle:.2f}"
                _write(f"TWR / Hover thr:  {sol.twr:.2f} / {ht}")
            if sol.propulsion_mass_kg is not None:
                _write(f"Propulsion mass:  {sol.propulsion_mass_kg:.3f} kg")
            if sol.points:
                _write("")
                rows = [("Throttle", "Thrust [N]", "RPM", "Current [A]", "Torque [Nm]")]
                for pt in sol.points:
                    rows.append(
                        (
                            f"{pt.throttle:.2f}",
                            f"{pt.thrust_n:.2f}",
                            "-" if pt.rpm is None else f"{pt.rpm:.0f}",
                            "-" if pt.current_a is None else f"{pt.current_a:.1f}",
                            "-" if pt.torque_nm is None else f"{pt.torque_nm:.4f}",
                        )
                    )
                for line in _table(rows):
                    _write(line)
            for note in sol.notes:
                _write(f"Note: {note}")
            for warn in sol.warnings:
                _write(f"Warning: {warn}")
            return EXIT_OK

        if action == "import-apc":
            entry = import_apc_dat(
                args.file, entry_id=args.entry_id, blades=args.blades, brand=args.brand
            )
            if args.out is not None:
                args.out.parent.mkdir(parents=True, exist_ok=True)
                args.out.write_text(dump_catalog_entries([entry]), encoding="utf-8")
                written = args.out
            else:
                written = save_user_entry(entry)
            _write(f"Imported propeller {entry['id']} -> {written}")
            return EXIT_OK

        if action == "import-csv":
            entry = import_thrust_stand_csv(
                args.file,
                motor_id=args.motor,
                propeller_id=args.propeller,
                esc_id=args.esc,
                voltage_v=args.voltage,
                pwm_min=args.pwm_min,
                pwm_max=args.pwm_max,
                entry_id=args.entry_id,
            )
            if args.out is not None:
                args.out.parent.mkdir(parents=True, exist_ok=True)
                args.out.write_text(dump_catalog_entries([entry]), encoding="utf-8")
                written = args.out
            else:
                written = save_user_entry(entry)
            _write(f"Imported bench combo {entry['id']} -> {written}")
            return EXIT_OK
    except (OSError, CatalogError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL
    return EXIT_USAGE


def _preflight(args: argparse.Namespace) -> int:
    try:
        vdata = load_vehicle_file(args.vehicle)
        asm = assemble_preflight_model(vdata, mass_kg=args.mass_kg)
        write_model_file(asm.model, args.out)
    except (OSError, VehicleFileError, PreflightError, ModelFileError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL
    _write(
        f"Assembled pre-flight model {asm.model.vehicle} -> {args.out} "
        f"(TWR {asm.twr:.2f}, hover throttle {asm.hover_throttle:.2f})"
    )
    for w in asm.warnings:
        _write(f"  warning: {w}")
    return EXIT_OK


def _parse_wind_ned(text: str | None) -> np.ndarray | None:
    if text is None:
        return None
    parts = [p.strip() for p in text.split(",") if p.strip()]
    if len(parts) not in (2, 3):
        raise ValueError(f"--wind {text!r}: expected 'N,E' or 'N,E,D' in m/s")
    vals = [float(p) for p in parts]
    if len(vals) == 2:
        vals.append(0.0)
    return np.array(vals, dtype=np.float64)


def _stability(args: argparse.Namespace) -> int:
    try:
        model = read_model_file(args.model)
        wind = _parse_wind_ned(args.wind)
        res = analyze_model_stability(
            model,
            airspeed=args.airspeed,
            flight_path_angle_rad=math.radians(args.climb_deg),
            turn_rate_rad_s=math.radians(args.turn_rate_deg_s),
            heading_rad=math.radians(args.heading_deg),
            wind_ned=wind,
            rho=args.rho,
            tilt_hint=args.tilt,
            mass_kg=args.mass_kg,
            require_lateral=args.require_lateral,
        )
        payload = stability_to_dict(res)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError, ModelFileError, ExportError, StabilityError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.json:
        _write(json.dumps(payload, indent=2))
        return EXIT_OK

    t = res.trim
    _write(
        f"Stability ({res.vehicle}, {res.vehicle_type}) — regime: {t.regime}, "
        f"V={t.airspeed_m_s:.2f} m/s, converged={t.converged} (res={t.residual_norm:.2e})"
    )
    _write(
        f"Trim attitude: roll={math.degrees(t.phi_rad):+.2f} deg, "
        f"pitch={math.degrees(t.theta_rad):+.2f} deg, yaw={math.degrees(t.psi_rad):+.2f} deg"
    )
    u_pairs = ", ".join(
        f"{name}={val:.4g}"
        for name, val in zip(res.linear.input_names, t.u, strict=True)
    )
    _write(f"Trim inputs:   {u_pairs}")
    ctrl = res.controllability
    _write(
        f"Core (A, B):   {res.linear.A_core.shape[0]}x{res.linear.A_core.shape[1]}, "
        f"controllability rank {ctrl.rank}/{ctrl.state_dim} "
        f"({'controllable' if ctrl.is_controllable else 'rank-deficient'})"
    )
    _write("")
    rows = [("mode", "eigenvalue", "wn [rad/s]", "zeta", "f [Hz]", "tau [s]", "stable")]
    for m in res.modes.modes:
        eig_str = (
            f"{m.eigval.real:+.4g} ± {abs(m.eigval.imag):.4g}j"
            if m.is_oscillatory
            else f"{m.eigval.real:+.4g}"
        )
        tau_str = f"{m.time_constant_s:.3g}" if math.isfinite(m.time_constant_s) else "inf"
        rows.append((
            m.kind,
            eig_str,
            f"{m.omega_n:.4g}",
            f"{m.zeta:.3f}" if m.is_oscillatory else "-",
            f"{m.freq_hz:.3g}" if m.is_oscillatory else "-",
            tau_str,
            "yes" if m.is_stable else "NO",
        ))
    for line in _table(rows):
        _write(line)
    for w in res.modes.warnings:
        _write(f"Warning: {w}")
    if args.out is not None:
        _write(f"Wrote stability JSON -> {args.out}")
    return EXIT_OK


def main(argv: Sequence[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    commands = {"measures": _measures, "model": _model, "validate": _validate,
                "export": _export, "replay-plan": _replay_plan, "compare": _compare,
                "crash": _crash, "report": _report, "diff": _diff, "catalog": _catalog,
                "preflight": _preflight, "stability": _stability}
    return commands.get(args.command, _analyze)(args)


if __name__ == "__main__":
    sys.exit(main())
