"""Shared fixtures: the public PX4 logs, the SITL gate logs and the quad log loaded once per
session."""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.signals import FlightLog
from spectra_flight.engine.topic_map import CANONICAL, topics_for

REPO_ROOT = Path(__file__).resolve().parent.parent
QUAD_LOG_NAME = "47d788e6-2ce2-44d3-a9ff-fc62a00c3a3f.ulg"  # 60 MB, 21 min quadrotor
OCTO_LOG_NAME = "34d336ff-3d61-4b6f-a03f-a285c1ffca82.ulg"  # 228 MB, 30 min octorotor
FIFO_CLEAN_LOG_NAME = "bf15f2d3-34b1-43b2-883f-41e83f98993c.ulg"  # quad, 59 s in air, flies well
FIFO_VIBRATING_LOG_NAME = "fe53b4ce-501f-4772-9b26-0740dc411402.ulg"  # same quad, vibrating
# same quad, unstable: motors from 0 to 100 %
FIFO_UNSTABLE_LOG_NAME = "0e913883-de30-43f4-8539-aa82b6da9375.ulg"
# octo, 36 s in air in STAB: no position or velocity setpoint
FIFO_OCTO_LOG_NAME = "e8a25ffb-249b-42d0-9ce6-2e71cb0885d6.ulg"
FIFO_OCTO_QUIET_LOG_NAME = "5bb11f24-a27a-4ac2-a00a-ac00abca78be.ulg"  # same octo, little stick


def log_dir() -> Path:
    override = os.environ.get("SPECTRA_FLIGHT_TEST_LOGS")
    return Path(override) if override else REPO_ROOT / "spike" / "logs"


def sitl_log_dir() -> Path:
    """The logs of examples/sitl-gate, one folder per run (stock-1, bad_rate_gain, ...)."""
    override = os.environ.get("SPECTRA_FLIGHT_SITL_LOGS")
    return Path(override) if override else REPO_ROOT / "spike" / "sitl-logs"


def _require(name: str) -> Path:
    path = log_dir() / name
    if not path.is_file():
        pytest.skip(f"public test log not found: {path}")
    return path


@pytest.fixture(scope="session")
def quad_log_path() -> Path:
    return _require(QUAD_LOG_NAME)


@pytest.fixture(scope="session")
def octo_log_path() -> Path:
    return _require(OCTO_LOG_NAME)


@pytest.fixture(scope="session")
def fifo_clean_path() -> Path:
    return _require(FIFO_CLEAN_LOG_NAME)


@pytest.fixture(scope="session")
def fifo_vibrating_path() -> Path:
    return _require(FIFO_VIBRATING_LOG_NAME)


@pytest.fixture(scope="session")
def fifo_unstable_path() -> Path:
    return _require(FIFO_UNSTABLE_LOG_NAME)


@pytest.fixture(scope="session")
def fifo_octo_path() -> Path:
    return _require(FIFO_OCTO_LOG_NAME)


@pytest.fixture(scope="session")
def fifo_octo_quiet_path() -> Path:
    return _require(FIFO_OCTO_QUIET_LOG_NAME)


@pytest.fixture(scope="session")
def quad_log(quad_log_path: Path) -> FlightLog:
    """The quadrotor log, loaded once with every topic the canonical set needs."""
    return load_ulog(quad_log_path, topics_for(CANONICAL))


@pytest.fixture(scope="session")
def sitl_log():
    """The log of one examples/sitl-gate run by its folder name; skips when it is absent."""

    def get(run: str) -> Path:
        path = sitl_log_dir() / run / "flight.ulg"
        if not path.is_file():
            pytest.skip(f"SITL gate log not found: {path}")
        return path

    return get
