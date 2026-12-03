"""Tests for offline APC .dat and RCbenchmark / Tyto thrust-stand CSV importers."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from spectra_flight.engine.catalog.importers import (
    dump_catalog_entries,
    import_apc_dat,
    import_thrust_stand_csv,
    save_user_entry,
)
from spectra_flight.engine.catalog.loader import load_catalog
from spectra_flight.engine.catalog.schema import (
    BenchComboSpec,
    CatalogError,
    PropellerSpec,
    parse_catalog_file,
)


def test_import_apc_dat_extracts_static_ct0_and_cq0(tmp_path: Path):
    dat = tmp_path / "PER3_10x45MR.dat"
    dat.write_text(
        """
    10x4.5MR (10x4.5MR)

    PROP RPM =    2000
      V       J      Pe       Ct       Cp      PWR     Torque   Thrust
    (mph)                             (Hp)     (In-Lbf)  (Lbf)
     0.0     0.00   0.0000   0.1100   0.0410   0.001   0.020   0.040
     5.0     0.15   0.3500   0.0950   0.0390   0.001   0.019   0.035

    PROP RPM =    5000
      V       J      Pe       Ct       Cp      PWR     Torque   Thrust
     0.0     0.00   0.0000   0.1160   0.0430   0.015   0.120   0.260

    PROP RPM =    7000
      V       J      Pe       Ct       Cp      PWR     Torque   Thrust
     0.0     0.00   0.0000   0.1180   0.0440   0.042   0.235   0.520
""",
        encoding="utf-8",
    )
    entry = import_apc_dat(dat)
    assert entry["id"] == "apc_10x4.5_mr"
    assert entry["diameter_in"] == pytest.approx(10.0)
    assert entry["pitch_in"] == pytest.approx(4.5)
    assert entry["coeff_source"] == "apc_static"
    # Drops lowest idle block (2000 RPM) and takes median of 5000 & 7000 RPM blocks
    assert entry["ct0"] == pytest.approx(0.117, rel=1e-3)
    assert entry["cq0"] == pytest.approx(0.0435 / (2.0 * math.pi), rel=1e-3)
    parsed = parse_catalog_file(dump_catalog_entries([entry]), "out.yaml")
    assert isinstance(parsed[0], PropellerSpec)


def test_import_rcbenchmark_csv_handles_pwm_kgf_and_noisy_idle(tmp_path: Path):
    csv_path = tmp_path / "run.csv"
    csv_path.write_text(
        "ESC signal (µs),Thrust (kgf),Torque (N·m),Voltage (V),Current (A),"
        "Motor Electrical Speed (RPM)\n"
        "1000,0.0,0.0,22.2,0.1,0\n"
        "1000,0.002,0.0,22.2,0.1,0\n"
        "1500,0.65,0.11,22.1,6.2,4800\n"
        "1500,0.67,0.12,22.1,6.4,4850\n"
        "1800,1.25,0.22,21.9,14.5,6900\n"
        "2000,1.65,0.30,21.8,21.0,7900\n",
        encoding="utf-8",
    )
    entry = import_thrust_stand_csv(
        csv_path,
        motor_id="tmotor_mn3508_kv580",
        propeller_id="tmotor_p15x5_cf",
    )
    parsed = parse_catalog_file(dump_catalog_entries([entry]), "combo.yaml")
    combo = parsed[0]
    assert isinstance(combo, BenchComboSpec)
    throttles = [p.throttle for p in combo.points]
    assert throttles == sorted(set(throttles))
    assert combo.points[-1].thrust_n == pytest.approx(1.65 * 9.80665, rel=1e-3)
    assert combo.points[-1].torque_nm == pytest.approx(0.30)
    assert 21.8 <= combo.voltage_v <= 22.2


def test_import_tyto_csv_newtons_and_save_user_entry(tmp_path: Path):
    csv_path = tmp_path / "tyto.csv"
    csv_path.write_text(
        "Throttle,Thrust (N),Torque (Nm),Voltage (V),Current (A),Rotation speed (RPM)\n"
        "0.2,1.5,0.02,14.8,1.2,2800\n"
        "0.6,6.8,0.11,14.7,8.4,6900\n"
        "1.0,12.1,0.20,14.5,19.8,9400\n",
        encoding="utf-8",
    )
    entry = import_thrust_stand_csv(
        csv_path,
        motor_id="holybro_2216_kv920",
        propeller_id="holybro_1045",
        entry_id="custom_tyto_run",
    )
    saved = save_user_entry(entry, target_dir=tmp_path)
    cat = load_catalog([saved], include_bundled=True, include_user=False, include_env=False)
    loaded = cat.require("custom_tyto_run", category="bench_combo")
    assert isinstance(loaded, BenchComboSpec)
    assert loaded.points[-1].thrust_n == pytest.approx(12.1)


def test_importers_reject_malformed_files(tmp_path: Path):
    bad_dat = tmp_path / "empty.dat"
    bad_dat.write_text("not an apc file\n", encoding="utf-8")
    with pytest.raises(CatalogError, match="static|RPM|APC"):
        import_apc_dat(bad_dat)

    bad_csv = tmp_path / "bad.csv"
    bad_csv.write_text("foo,bar\n1,2\n", encoding="utf-8")
    with pytest.raises(CatalogError, match="throttle|column|thrust"):
        import_thrust_stand_csv(bad_csv, motor_id="m", propeller_id="p")


def test_import_csv_percent_throttle_and_user_header_word_boundary(tmp_path: Path):
    pct_csv = tmp_path / "pct.csv"
    pct_csv.write_text(
        "Throttle (%),Thrust (N),Voltage (V),Current (A)\n"
        "20,2.0,22.2,1.5\n"
        "50,7.5,22.0,6.0\n"
        "80,14.5,21.8,14.0\n"
        "100,20.0,21.5,22.0\n",
        encoding="utf-8",
    )
    entry = import_thrust_stand_csv(
        pct_csv, motor_id="tmotor_mn4014_kv330", propeller_id="tmotor_p16x5.4_cf"
    )
    throttles = [p["throttle"] for p in entry["points"]]
    assert throttles == [0.2, 0.5, 0.8, 1.0]

    # Header containing "user" must NOT trigger microsecond "us" substring match
    user_csv = tmp_path / "user.csv"
    user_csv.write_text(
        "User Throttle,Thrust (N),Voltage (V)\n"
        "0.25,2.5,14.8\n"
        "0.75,8.5,14.6\n"
        "1.0,12.0,14.4\n",
        encoding="utf-8",
    )
    entry2 = import_thrust_stand_csv(
        user_csv, motor_id="holybro_2216_kv920", propeller_id="holybro_1045"
    )
    assert [p["throttle"] for p in entry2["points"]] == [0.25, 0.75, 1.0]
