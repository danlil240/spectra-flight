"""Vehicle detection: what kind of vehicle flew, from the log's status topics and parameters."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import topic_map
from .signals import FlightLog

VEHICLE_CLASSES = (
    "multicopter", "fixed_wing", "vtol", "helicopter", "rover", "boat", "underwater",
    "airship", "unknown",
)
VTOL_TYPES = ("standard", "tiltrotor", "tailsitter", "unknown")

_MOTOR_OUTPUTS = [f"motors.output{i}" for i in range(12)]
REQUIRED_TOPICS: set[str] = topic_map.topics_for(
    [
        "status.vehicle_type", "status.is_vtol", "status.is_vtol_tailsitter",
        "status.arming_state", *_MOTOR_OUTPUTS,
    ]
)

_ARMED = 2  # vehicle_status.arming_state ARMING_STATE_ARMED
# vehicle_status.vehicle_type: 0 unknown, 1 rotary wing, 2 fixed wing, 3 rover, 4 airship.
_VEHICLE_TYPE_CLASS = {1: "multicopter", 2: "fixed_wing", 3: "rover", 4: "airship"}
# CA_AIRFRAME: 0 multirotor, 1 fixed wing, 2 standard VTOL, 3 tiltrotor VTOL, 4 tailsitter VTOL.
_CA_AIRFRAME_CLASS = {0: "multicopter", 1: "fixed_wing", 2: "vtol", 3: "vtol", 4: "vtol"}
_CA_AIRFRAME_VTOL = {2: "standard", 3: "tiltrotor", 4: "tailsitter"}
# PX4 VT_TYPE: 0 tailsitter, 1 tiltrotor, 2 standard (quadplane).
_VT_TYPE_MAP = {0: "tailsitter", 1: "tiltrotor", 2: "standard"}
# MAV_TYPE (MAVLink), the subset PX4 airframes use.
_MAV_TYPE_CLASS = {
    1: "fixed_wing", 2: "multicopter", 3: "multicopter", 4: "helicopter", 7: "airship",
    10: "rover", 11: "boat", 12: "underwater", 13: "multicopter", 14: "multicopter",
    15: "multicopter", 19: "vtol", 20: "vtol", 21: "vtol", 22: "vtol", 23: "vtol",
    24: "vtol", 25: "vtol",
}
_MAV_TYPE_VTOL = {
    19: "tailsitter", 20: "tailsitter", 21: "tiltrotor", 22: "standard", 23: "tailsitter",
}
_MAX_ROTORS = 12


@dataclass
class VehicleInfo:
    vehicle_class: str
    is_vtol: bool
    airframe_id: int | None  # SYS_AUTOSTART
    rotor_count: int | None  # CA_ROTOR_COUNT
    rotor_positions_m: list[tuple[float, float, float]] = field(default_factory=list)  # body frame
    firmware: str = ""  # e.g. "v1.14.3"
    hardware: str = ""
    sys_name: str = ""
    source: str = "unknown"  # which evidence decided the class, e.g. "vehicle_status.vehicle_type"
    vtol_type: str | None = None  # "standard" | "tiltrotor" | "tailsitter" | "unknown" (VTOL only)


def _armed_mode(values: np.ndarray, armed: np.ndarray | None) -> int | None:
    """Most common integer value of `values`, among armed samples when there are any."""
    ints = np.asarray(values).astype(np.int64)
    if armed is not None and armed.any():
        ints = ints[armed]
    if len(ints) == 0:
        return None
    uniq, counts = np.unique(ints, return_counts=True)
    return int(uniq[np.argmax(counts)])


def _armed_samples(log: FlightLog, t: np.ndarray) -> np.ndarray | None:
    """Armed flag at sample times `t` (step-hold of the arming state), None without arming data."""
    arming = topic_map.get(log, "status.arming_state")
    if arming is None or len(arming.t) == 0:
        return None
    idx = np.clip(np.searchsorted(arming.t, t, side="right") - 1, 0, len(arming.t) - 1)
    return arming.y[idx] == _ARMED


def _status_class(log: FlightLog) -> tuple[str, bool, str] | None:
    """(class, is_vtol, source) from vehicle_status, None when it decides nothing."""
    vtol_sig = topic_map.get(log, "status.is_vtol")
    if vtol_sig is not None:
        armed = _armed_samples(log, vtol_sig.t)
        if _armed_mode(vtol_sig.y != 0, armed) == 1:
            return "vtol", True, "vehicle_status.is_vtol"
    type_sig = topic_map.get(log, "status.vehicle_type")
    if type_sig is not None:
        armed = _armed_samples(log, type_sig.t)
        value = _armed_mode(type_sig.y, armed)
        if value in _VEHICLE_TYPE_CLASS:
            return _VEHICLE_TYPE_CLASS[value], False, "vehicle_status.vehicle_type"
    return None


def _param_class(log: FlightLog) -> tuple[str, bool, str] | None:
    for name, table in (("CA_AIRFRAME", _CA_AIRFRAME_CLASS), ("MAV_TYPE", _MAV_TYPE_CLASS)):
        if name in log.params and int(log.params[name]) in table:
            cls = table[int(log.params[name])]
            return cls, cls == "vtol", f"param:{name}"
    if "VT_TYPE" in log.params and int(log.params["VT_TYPE"]) in _VT_TYPE_MAP:
        return "vtol", True, "param:VT_TYPE"
    return None


def _vtol_type(log: FlightLog) -> str:
    """Resolve VTOL architecture: standard (quadplane), tiltrotor, tailsitter, or unknown."""
    ts_sig = topic_map.get(log, "status.is_vtol_tailsitter")
    if ts_sig is not None:
        armed = _armed_samples(log, ts_sig.t)
        if _armed_mode(ts_sig.y != 0, armed) == 1:
            return "tailsitter"
    for name, table in (
        ("VT_TYPE", _VT_TYPE_MAP),
        ("CA_AIRFRAME", _CA_AIRFRAME_VTOL),
        ("MAV_TYPE", _MAV_TYPE_VTOL),
    ):
        if name in log.params and int(log.params[name]) in table:
            return table[int(log.params[name])]
    return "unknown"


def _firmware(log: FlightLog) -> str:
    """"v<major>.<minor>.<patch>" from ver_sw_release (0xMMmmpptt), else the raw ver_sw string."""
    raw = log.info.get("ver_sw_release", "")
    try:
        release = int(raw)
    except (TypeError, ValueError):
        release = 0
    if release > 0:
        return f"v{(release >> 24) & 0xFF}.{(release >> 16) & 0xFF}.{(release >> 8) & 0xFF}"
    return str(log.info.get("ver_sw", ""))


def _rotor_count(log: FlightLog) -> int | None:
    if "CA_ROTOR_COUNT" in log.params:
        return int(log.params["CA_ROTOR_COUNT"])
    count = 0
    for name in _MOTOR_OUTPUTS:  # only outputs that carry data: unused ones resolve as all-NaN
        sig = topic_map.get(log, name)
        if sig is not None and np.isfinite(sig.y).any():
            count += 1
    return count or None


def _rotor_positions(log: FlightLog, count: int | None) -> list[tuple[float, float, float]]:
    positions: list[tuple[float, float, float]] = []
    for i in range(min(count or 0, _MAX_ROTORS)):
        px, py = log.params.get(f"CA_ROTOR{i}_PX"), log.params.get(f"CA_ROTOR{i}_PY")
        if px is None or py is None:
            return []
        pz = log.params.get(f"CA_ROTOR{i}_PZ", 0.0)
        # Params are float32 on the wire; round away the float32 noise (0.2330000043 -> 0.233).
        positions.append((round(float(px), 6), round(float(py), 6), round(float(pz), 6)))
    return positions


def detect_vehicle(log: FlightLog) -> VehicleInfo:
    """Classify the vehicle: vehicle_status first, then CA_AIRFRAME / MAV_TYPE, then unknown."""
    decided = _status_class(log) or _param_class(log) or ("unknown", False, "unknown")
    vehicle_class, is_vtol, source = decided
    count = _rotor_count(log)
    # Guard against PX4 fixed-wing logs whose vehicle_status.vehicle_type stayed at 1 (rotary)
    # despite CA_AIRFRAME=1 (fixed-wing), is_vtol=0, and <=2 rotors (cannot be a multicopter).
    if (
        vehicle_class == "multicopter"
        and not is_vtol
        and source == "vehicle_status.vehicle_type"
        and "CA_AIRFRAME" in log.params
        and int(log.params["CA_AIRFRAME"]) == 1
        and (count is None or count <= 2)
    ):
        vehicle_class, is_vtol, source = "fixed_wing", False, "param:CA_AIRFRAME"
    autostart = log.params.get("SYS_AUTOSTART")
    return VehicleInfo(
        vehicle_class=vehicle_class,
        is_vtol=bool(is_vtol),
        airframe_id=None if autostart is None else int(autostart),
        rotor_count=count,
        rotor_positions_m=_rotor_positions(log, count),
        firmware=_firmware(log),
        hardware=str(log.info.get("ver_hw", "")),
        sys_name=str(log.info.get("sys_name", "")),
        source=source,
        vtol_type=_vtol_type(log) if is_vtol else None,
    )
