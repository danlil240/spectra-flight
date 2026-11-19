"""Read PX4 ULog files into FlightLog (pyulog does the parsing)."""

from __future__ import annotations

from collections.abc import Iterable
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from pyulog import ULog

from .signals import FlightLog, LogMessage

_US = 1e-6
_TIME_FIELDS = ("timestamp", "timestamp_sample")

# Loaded on every filtered pass even when not requested, then dropped again unless asked for:
# vehicle_status is logged until the end of the log, so the last loaded timestamp (pyulog's only
# notion of "last") stays within about half a second of the true end; the GPS topics carry the
# only UTC reference PX4 logs reliably (the "time_ref_utc" info message is a timezone offset
# on the public logs, not a time).
_INTERNAL_TOPICS = ("vehicle_status", "vehicle_gps_position", "sensor_gps")
_GPS_TOPICS = ("vehicle_gps_position", "sensor_gps")


def _logged_factory(owner: type = ULog):
    """pyulog's private subscription-message class, or None when this pyulog does not have it."""
    return getattr(owner, "_MessageAddLogged", None)


class _RecordingULog(ULog):
    """ULog that remembers every (topic, instance) the log subscribes to.

    pyulog drops filtered-out subscriptions without keeping their names, so a filtered load
    could not otherwise report which topics the file holds. Hooking the subscription message
    gets the full list in the same single pass, at no extra cost. If a pyulog version has no such
    hook, or stops calling it, `subscribed` stays empty and the reader falls back to the topics
    that carry data (after a filtered load that is only the requested topics).
    """

    def __init__(self, source, names: list[str] | None):
        self.subscribed: set[tuple[str, int]] = set()
        factory = _logged_factory()
        if factory is not None:

            def record(data, header, message_formats):  # noqa: ANN001
                message = factory(data, header, message_formats)
                self.subscribed.add((message.message_name, message.multi_id))
                return message

            self._MessageAddLogged = record
        super().__init__(source, names)


def _open(path: Path, names: Iterable[str] | None) -> _RecordingULog:
    if not path.is_file():
        raise FileNotFoundError(f"log file not found: {path}")
    filter_list = None if names is None else sorted(set(names))
    try:
        # pyulog leaves a file it opened itself unclosed when the header is bad, so own the handle.
        with open(path, "rb") as handle:
            return _RecordingULog(handle, filter_list)
    except Exception as exc:  # pyulog raises ULogException, struct.error, ... on bad input
        raise ValueError(f"cannot parse ULog {path}: {exc}") from exc


def _arrays(ulog: ULog) -> dict[tuple[str, int], dict[str, np.ndarray]]:
    """Every loaded topic as contiguous arrays, timestamps in seconds from log start.

    Consumes ulog.data_list so each topic's raw byte buffer is freed as soon as it is copied.
    """
    start = int(ulog.start_timestamp)
    topics: dict[tuple[str, int], dict[str, np.ndarray]] = {}
    data_list = ulog.data_list
    while data_list:
        dataset = data_list.pop()
        fields: dict[str, np.ndarray] = {}
        for name, values in dataset.data.items():
            if name in _TIME_FIELDS:
                fields[name] = (values.astype(np.int64) - start) * _US
            else:
                fields[name] = np.array(values)
        topics[(dataset.name, dataset.multi_id)] = fields
    return topics


def _utc_start(topics: dict[tuple[str, int], dict[str, np.ndarray]]) -> str | None:
    """Wall-clock time of log start from the first GPS sample that carries a UTC time."""
    for name in _GPS_TOPICS:
        data = topics.get((name, 0))
        if not data or "time_utc_usec" not in data:
            continue
        valid = np.nonzero(data["time_utc_usec"] > 946_684_800_000_000)[0]  # after year 2000
        if len(valid) == 0:
            continue
        i = valid[0]
        start_s = float(data["time_utc_usec"][i]) * _US - float(data["timestamp"][i])
        try:
            stamp = datetime.fromtimestamp(start_s, tz=timezone.utc)
        except (OverflowError, OSError, ValueError):
            return None
        return stamp.isoformat(timespec="seconds").replace("+00:00", "Z")
    return None


def _messages(ulog: ULog) -> list[LogMessage]:
    start = int(ulog.start_timestamp)
    raw = list(ulog.logged_messages)
    for tagged in ulog.logged_messages_tagged.values():
        raw.extend(tagged)
    out = [
        LogMessage((m.timestamp - start) * _US, m.log_level_str().lower(), m.message.strip())
        for m in raw
    ]
    out.sort(key=lambda m: m.t)
    return out


def load_ulog(path: str | Path, topics: Iterable[str] | None = None) -> FlightLog:
    """Read a ULog file.

    topics=None loads every topic; otherwise only the named topics (all instances).
    logged_topics always lists every topic in the file. A truncated or partly corrupt log loads
    whatever pyulog recovered. Raises FileNotFoundError for a missing file and ValueError (with
    the path) for a file that is not a readable ULog.

    With a topic filter duration_s is the last timestamp seen among the loaded topics (plus
    vehicle_status, always read internally), so it can fall short of the unfiltered value by a
    fraction of a second.
    """
    path = Path(path)
    wanted = None if topics is None else set(topics)
    ulog = _open(path, None if wanted is None else wanted | set(_INTERNAL_TOPICS))
    start = int(ulog.start_timestamp)

    loaded = _arrays(ulog)
    start_time_utc = _utc_start(loaded)
    if wanted is not None:
        loaded = {key: value for key, value in loaded.items() if key[0] in wanted}

    defaults: dict[str, float] = {}
    for kind in (0, 1):  # firmware defaults, then the defaults of the current airframe setup
        defaults.update({k: float(v) for k, v in ulog.get_default_parameters(kind).items()})

    subscribed = ulog.subscribed or {key for key in loaded}
    return FlightLog(
        path=path,
        duration_s=(int(ulog.last_timestamp) - start) * _US,
        start_time_utc=start_time_utc,
        topics=loaded,
        logged_topics=sorted(subscribed),
        params={k: float(v) for k, v in ulog.initial_parameters.items()},
        default_params=defaults,
        changed_params=[
            ((ts - start) * _US, name, float(value)) for ts, name, value in ulog.changed_parameters
        ],
        messages=_messages(ulog),
        info={k: str(v) for k, v in ulog.msg_info_dict.items()},
        dropouts=[((d.timestamp - start) * _US, d.duration * 1e-3) for d in ulog.dropouts],
    )


def ensure_topics(log: FlightLog, topics: Iterable[str]) -> None:
    """Load the named topics that the log holds on disk but not yet in memory, in one pass.

    A no-op when every named topic that exists in the file is already in log.topics.
    """
    loaded = {name for name, _ in log.topics}
    in_file = {name for name, _ in log.logged_topics}
    missing = {name for name in topics if name not in loaded and name in in_file}
    if not missing:
        return
    if log.path is None:
        raise ValueError(f"log has no path to load {sorted(missing)} from")
    ulog = _open(Path(log.path), missing)
    log.topics.update(_arrays(ulog))
