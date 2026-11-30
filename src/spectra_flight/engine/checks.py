"""Check files: limits on catalogue measures, kept as YAML beside a vehicle's parameters.

A check names a measure, a limit and the level a finding takes when the limit does not hold.
Checks are the only source of warning and failure levels that come from comparing a number
with a limit: the analyzers measure and describe, and `apply_checks` sets the levels.

```yaml
vehicle: quad_x500        # optional free text
defaults: extend          # extend (default): the built-in checks run too; replace: only these
checks:
  - name: Roll rate overshoot
    measure: rate.roll.overshoot
    max: 0.20
    level: warning        # fail (default) | warning
  - name: Roll step response was measured
    measure: rate.roll.overshoot
    required: true        # a measure the flight did not give counts as not holding
```
"""

from __future__ import annotations

import difflib
import functools
import math
import re
from dataclasses import dataclass
from importlib import resources
from pathlib import Path
from typing import Any

import yaml

from .check_selection import SAMPLE_NAMES, Clause, parse_when
from .results import Finding

CHECK_LEVELS = ("fail", "warning")
NOT_MEASURED = "not measured"
# Most severe first; a finding takes the worst outcome of the checks on its measures.
OUTCOMES = ("fail", "warning", "pass", NOT_MEASURED)
DEFAULT_SOURCE = "default"
_DEFAULT_FILE = "checks_default.yaml"
_CLASS_DEFAULT_FILES = {
    "fixed_wing": "checks_fixed_wing.yaml",
    "vtol": "checks_vtol.yaml",
}
_FILE_KEYS = {"vehicle", "defaults", "checks"}
_CHECK_KEYS = {"name", "measure", "max", "min", "level", "required", "when", "min_duration_s"}


class CheckFileError(ValueError):
    """A check file that cannot be used; the message names the file, the check and the reason."""


@dataclass(frozen=True)
class Check:
    name: str
    measure: str
    max: float | None = None
    min: float | None = None
    level: str = "fail"
    required: bool = False
    when: tuple[Clause, ...] = ()  # the part of the flight the measure is held over
    when_text: str = ""  # `when` as written, for messages
    min_duration_s: float = 0.0  # the least selected time for the check to count

    def holds(self, value: float) -> bool:
        return (self.max is None or value <= self.max) and (self.min is None or value >= self.min)

    def bound(self, value: float | None) -> tuple[float | None, str | None]:
        """The limit to show beside `value`: the bound it breaks, else the maximum, else the
        minimum; (None, None) for a check that only requires the measure."""
        if value is not None and self.min is not None and value < self.min:
            return self.min, "min"
        if self.max is not None:
            return self.max, "max"
        if self.min is not None:
            return self.min, "min"
        return None, None


@dataclass(frozen=True)
class CheckSet:
    checks: tuple[Check, ...]
    source: str = DEFAULT_SOURCE  # the file's path, or "default"
    vehicle: str = ""


def _catalogue() -> dict:
    from .analyzers import catalogue  # the analyzers import this module's caller (base)

    return catalogue()


def _number(value: Any, where: str, key: str) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise CheckFileError(f"{where}: {key} must be a number, not {value!r}")
    return float(value)


def _parse_selection(
    item: dict, where: str, measure: str, selection: str
) -> tuple[tuple[Clause, ...], str]:
    """The `when` of a check, parsed and checked against what the measure's selection kind
    takes: nothing for a whole-flight measure, span clauses for a mode or event measure, sample
    clauses too for a sample measure, and `in_air == false` for an event measure only."""
    if "when" not in item:
        return (), ""
    text = item["when"]
    if not isinstance(text, str):
        raise CheckFileError(f"{where}: when must be text, not {text!r}")
    try:
        clauses = parse_when(text)
    except ValueError as exc:
        raise CheckFileError(f"{where}: when {text!r}: {exc}") from exc
    for clause in clauses:
        if selection == "flight":
            raise CheckFileError(
                f"{where}: {measure} is a whole-flight number and takes no when "
                f"(found {clause.name})"
            )
        if clause.name in SAMPLE_NAMES and selection != "sample":
            raise CheckFileError(
                f"{where}: {measure} cannot be selected by {clause.name}: only the "
                "setpoint-response measures (commands.position.*, commands.altitude_*, "
                "commands.velocity.*) take conditions on samples"
            )
        ground = clause.value is (clause.op == "!=")  # in_air == false, or in_air != true
        if clause.name == "in_air" and ground and selection != "event":
            raise CheckFileError(
                f"{where}: {measure} is measured in the air, so in_air == false selects "
                "nothing; only the command counts (commands.sent_count and the like) take it"
            )
    return clauses, text.strip()


def _parse_check(item: Any, where: str, known: dict) -> Check:
    if not isinstance(item, dict):
        raise CheckFileError(f"{where}: a check must be a mapping, not {item!r}")
    name = item.get("name")
    if not isinstance(name, str) or not name.strip():
        raise CheckFileError(f"{where}: a check needs a name")
    where = f"{where}, check {name!r}"
    unknown = sorted(str(k) for k in item.keys() - _CHECK_KEYS)
    if unknown:
        raise CheckFileError(
            f"{where}: unknown key {', '.join(unknown)} (known: {', '.join(sorted(_CHECK_KEYS))})"
        )
    measure = item.get("measure")
    if not isinstance(measure, str):
        raise CheckFileError(f"{where}: a check needs a measure")
    if measure not in known:
        near = difflib.get_close_matches(measure, list(known), n=3, cutoff=0.6)
        hint = f"; did you mean {', '.join(near)}?" if near else ""
        raise CheckFileError(
            f"{where}: {measure!r} is not a measure{hint} "
            "(`spectra-flight measures` lists them)"
        )
    high = _number(item.get("max"), where, "max")
    low = _number(item.get("min"), where, "min")
    required = item.get("required", False)
    if not isinstance(required, bool):
        raise CheckFileError(f"{where}: required must be true or false, not {required!r}")
    if high is None and low is None and not required:
        raise CheckFileError(f"{where}: a check needs max, min or required: true")
    if high is not None and low is not None and low > high:
        raise CheckFileError(f"{where}: min {low:g} is above max {high:g}")
    level = item.get("level", "fail")
    if level not in CHECK_LEVELS:
        raise CheckFileError(f"{where}: level must be one of {CHECK_LEVELS}, not {level!r}")
    when, when_text = _parse_selection(item, where, measure, known[measure][0].selection)
    min_duration = _number(item.get("min_duration_s"), where, "min_duration_s")
    if min_duration is not None and (not when or min_duration < 0):
        reason = "needs a when" if not when else f"must be 0 or more, not {min_duration:g}"
        raise CheckFileError(f"{where}: min_duration_s {reason}")
    return Check(name.strip(), measure, high, low, level, required, when, when_text,
                 min_duration or 0.0)


def parse_checks(text: str, source: str, known: dict | None = None) -> tuple[CheckSet, str]:
    """Parse a check file's text. Returns its own checks and its `defaults` mode ("extend" or
    "replace"); `load_checks` merges the built-in ones in. Raises CheckFileError."""
    known = _catalogue() if known is None else known
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise CheckFileError(f"{source}: not valid YAML: {exc}") from exc
    if not isinstance(data, dict):
        raise CheckFileError(f"{source}: a check file is a mapping with a `checks` list")
    unknown = sorted(str(k) for k in data.keys() - _FILE_KEYS)
    if unknown:
        raise CheckFileError(
            f"{source}: unknown key {', '.join(unknown)} (known: {', '.join(sorted(_FILE_KEYS))})"
        )
    mode = data.get("defaults", "extend")
    if mode not in ("extend", "replace"):
        raise CheckFileError(f"{source}: defaults must be extend or replace, not {mode!r}")
    vehicle = data.get("vehicle", "")
    if not isinstance(vehicle, str | int | float):
        raise CheckFileError(f"{source}: vehicle must be text")
    items = data.get("checks")
    if items is None:
        items = []
    if not isinstance(items, list):
        raise CheckFileError(f"{source}: checks must be a list")
    checks = [_parse_check(item, source, known) for item in items]
    seen: set[str] = set()
    for check in checks:
        if check.name in seen:
            raise CheckFileError(f"{source}: the name {check.name!r} is used by two checks")
        seen.add(check.name)
    return CheckSet(tuple(checks), source, str(vehicle)), mode


@functools.cache
def default_checks(vehicle_class: str | None = None) -> CheckSet:
    """The built-in checks for `vehicle_class` (default multicopter/generic set when None)."""
    fname = _CLASS_DEFAULT_FILES.get(vehicle_class or "", _DEFAULT_FILE)
    text = resources.files(__package__).joinpath(fname).read_text(encoding="utf-8")
    return parse_checks(text, DEFAULT_SOURCE)[0]


def load_checks(path: str | Path, vehicle_class: str | None = None) -> CheckSet:
    """Read a check file and merge the built-in checks in, unless it says `defaults: replace`.

    A check in the file replaces every built-in check on the same measure, so a limit is
    relaxed by restating it. Raises CheckFileError (also for a file that cannot be read).
    """
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise CheckFileError(f"{path}: cannot read the check file: {exc}") from exc
    own, mode = parse_checks(text, str(path))
    if mode == "replace":
        return own
    # a selected check is another number from the whole-flight one, so it restates nothing
    restated = {c.measure for c in own.checks if not c.when}
    kept = [c for c in default_checks(vehicle_class).checks if c.measure not in restated]
    clash = {c.name for c in kept} & {c.name for c in own.checks}
    if clash:
        raise CheckFileError(
            f"{path}: the name {sorted(clash)[0]!r} is also a built-in check on another measure"
        )
    return CheckSet((*kept, *own.checks), own.source, own.vehicle)


def _slug(name: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")


def _value(measures: dict[str, float], name: str) -> float | None:
    value = measures.get(name)
    if value is None or not math.isfinite(value):
        return None
    return float(value)


def _outcome(check: Check, value: float | None) -> str:
    if value is None:
        return check.level if check.required else NOT_MEASURED
    return "pass" if check.holds(value) else check.level


def apply_checks(
    checks: CheckSet, findings: list[Finding], measures: dict[str, float]
) -> dict:
    """Evaluate the checks and set the levels and limits of the findings they bear on.

    A check on a measure that a finding shows (`Finding.measures`) sets that finding's level,
    limit and `check`; of several checks on one finding the worst outcome decides, and when all
    hold the first one's limit shows. A check on a measure no finding shows gets a finding of
    its own (appended to `findings`), unless the measure is missing and not required. A finding
    with measures and no check on any of them keeps the level its analyzer gave. A check with
    a `when` touches no finding here: its row (the only kind with `when` and `selected_s`;
    a whole-flight row has neither) stays "not measured" until run_analyzers evaluates it on
    the selected spans (`selected_check`).

    Returns the `checks` block of the results file.
    """
    known = _catalogue()
    carrier: dict[str, Finding] = {}
    for finding in findings:
        for name in finding.measures:
            carrier.setdefault(name, finding)

    grouped: dict[str, tuple[Finding, list[tuple[Check, float | None, str]]]] = {}
    rows: list[dict] = []
    for check in checks.checks:
        if check.when:
            # A selected check never sets the level of a whole-flight finding; run_analyzers
            # evaluates it on the selected spans and fills its row in.
            rows.append({"name": check.name, "measure": check.measure, "value": None,
                         "outcome": NOT_MEASURED, "finding": None,
                         "when": check.when_text, "selected_s": None})
            continue
        value = _value(measures, check.measure)
        outcome = _outcome(check, value)
        finding = carrier.get(check.measure)
        if finding is None and outcome != NOT_MEASURED:
            info, job = known.get(check.measure, (None, "summary"))
            finding = Finding(
                f"check.{_slug(check.measure)}", job, "info", check.name,
                (info.description if info else check.measure)
                + ("." if value is not None else ": not measured in this flight."),
                value, info.unit if info else "",
                measures={check.measure: 1.0},
            )
            findings.append(finding)
            carrier[check.measure] = finding
        if finding is not None:
            grouped.setdefault(finding.id, (finding, []))[1].append((check, value, outcome))
        rows.append({
            "name": check.name,
            "measure": check.measure,
            "value": value,
            "outcome": outcome,
            "finding": finding.id if finding is not None else None,
        })

    for finding, results in grouped.values():
        check, value, outcome = min(results, key=lambda r: OUTCOMES.index(r[2]))
        scale = finding.measures.get(check.measure, 1.0)
        bound, kind = check.bound(value)
        finding.limit = None if bound is None else bound * scale
        finding.limit_kind = kind
        finding.check = check.name
        if outcome != NOT_MEASURED:
            finding.level = outcome
    return {"file": checks.source, "vehicle": checks.vehicle, "results": rows}


def selected_check(
    check: Check,
    spans: list[tuple[float, float]] | None,
    value: float | None,
    reason: str | None,
    carrier: Finding | None,
) -> tuple[Finding, dict]:
    """The finding of a check with a `when` and the fields of its row in the `checks` block.

    `spans` is what the `when` selected (None when it could not be evaluated), `value` the
    measure over it (None with the `reason`). `carrier` is the whole-flight finding that shows
    the measure, if any: the selected finding takes its display factor, unit, signals and
    plot, and leaves it unchanged."""
    info, job = _catalogue()[check.measure]
    scale = carrier.measures[check.measure] if carrier is not None else 1.0
    selected_s = None if spans is None else float(sum(t1 - t0 for t0, t1 in spans))
    outcome = _outcome(check, value)
    bound, kind = check.bound(value)
    if value is not None:
        detail = f"{info.description} over {check.when_text}: {selected_s:.0f} s selected."
    else:
        detail = f"Not measured over {check.when_text}: {reason}."
    finding = Finding(
        f"check.{_slug(check.name)}", job, "info" if outcome == NOT_MEASURED else outcome,
        check.name, detail,
        None if value is None else value * scale,
        carrier.unit if carrier is not None else info.unit,
        None if bound is None else bound * scale, kind,
        (spans[0][0], spans[-1][1]) if spans else None,
        list(carrier.signals) if carrier is not None else [],
        carrier.plot if carrier is not None else None,
        measures={check.measure: scale},
        check=check.name,
    )
    row = {"value": value, "outcome": outcome, "finding": finding.id,
           "when": check.when_text, "selected_s": selected_s}
    return finding, row


def count_outcomes(block: dict | None) -> dict[str, int]:
    """How many checks ended in each outcome, in OUTCOMES order (zero counts included)."""
    counts = dict.fromkeys(OUTCOMES, 0)
    for row in (block or {}).get("results", []):
        counts[row["outcome"]] = counts.get(row["outcome"], 0) + 1
    return counts
