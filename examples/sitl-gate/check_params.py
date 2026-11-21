"""Check that a flight log holds the parameters of the file it was meant to fly with.

    python check_params.py PARAM_FILE LOG

PARAM_FILE has one "NAME VALUE" per line, # comments (run_sitl.sh's format; CRLF line ends are
fine). Exit 0 when every NAME is a parameter of the log with that VALUE at the start of the
log; exit 2, naming each difference, when one is not (a name PX4 does not know, a value it did
not take) or the file cannot be read. run_sitl.sh runs it after the flight, so that a
parameter file that did not apply never gates a flight with other parameters.

Needs pyulog (a dependency of spectra-flight).
"""

from __future__ import annotations

import math
import re
import sys

from pyulog import ULog

_NAME = re.compile(r"^[A-Z][A-Z0-9_]*$")


def read_params(path: str) -> dict[str, float]:
    """NAME -> value; ValueError naming the line that is not "NAME NUMBER"."""
    out: dict[str, float] = {}
    with open(path, encoding="utf-8") as f:
        for number, line in enumerate(f, 1):
            words = line.split("#", 1)[0].split()
            if not words:
                continue
            if len(words) != 2 or not _NAME.match(words[0]):
                raise ValueError(f"{path}:{number}: not NAME VALUE: {line.strip()!r}")
            try:
                value = float(words[1])
            except ValueError:
                raise ValueError(
                    f"{path}:{number}: {words[1]!r} is not a number") from None
            if not math.isfinite(value):
                raise ValueError(f"{path}:{number}: {words[1]!r} is not a number")
            out[words[0]] = value
    return out


def differences(wanted: dict[str, float], logged: dict[str, float]) -> list[str]:
    """One line per parameter of `wanted` the log does not hold with that value (to float32
    precision, which is how PX4 stores a float parameter)."""
    out = []
    for name, value in wanted.items():
        if name not in logged:
            out.append(f"{name}: not a parameter in the log (a typo, or not in this PX4)")
        elif not math.isclose(float(logged[name]), value, rel_tol=1e-6, abs_tol=1e-9):
            out.append(f"{name}: the file says {value:g}, the log has {float(logged[name]):g}")
    return out


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print("usage: check_params.py PARAM_FILE LOG", file=sys.stderr)
        return 2
    params, log = argv
    try:
        wanted = read_params(params)
    except (OSError, ValueError) as exc:
        print(f"check_params: {exc}", file=sys.stderr)
        return 2
    try:
        logged = ULog(log, []).initial_parameters   # the header only, no topic
    except Exception as exc:  # noqa: BLE001 - any reason pyulog cannot read it
        print(f"check_params: cannot read {log}: {exc}", file=sys.stderr)
        return 2
    wrong = differences(wanted, logged)
    for line in wrong:
        print(f"check_params: {line}", file=sys.stderr)
    if wrong:
        print(f"check_params: {log} was not flown with {params}", file=sys.stderr)
        return 2
    print(f"check_params: the log holds the {len(wanted)} parameters of {params}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
