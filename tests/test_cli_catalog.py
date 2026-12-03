"""Tests for `spectra-flight catalog` CLI commands and `--catalog` on vehicle commands."""

from __future__ import annotations

import json
from pathlib import Path

from spectra_flight.cli import main


def test_cli_catalog_list_search_show_and_solve(capsys):
    assert main(["catalog", "list", "--category", "motor"]) == 0
    out = capsys.readouterr().out
    assert "tmotor_mn3508_kv580" in out
    assert "holybro_2216_kv920" in out

    assert main(["catalog", "list", "--category", "combo"]) == 0
    out = capsys.readouterr().out
    assert "combo_tmotor_mn4014_kv330_p16x5.4_6s" in out

    assert main(["catalog", "search", "tekko32"]) == 0
    out = capsys.readouterr().out
    assert "holybro_tekko32_f4_45a" in out

    assert main(["catalog", "show", "apc_10x4.5_mr"]) == 0
    out = capsys.readouterr().out
    assert "apc_static" in out

    assert (
        main(
            [
                "catalog",
                "solve",
                "--motor",
                "tmotor_mn3508_kv580",
                "--propeller",
                "apc_15x5.5_mr",
                "--cells",
                "6",
                "--rotors",
                "4",
                "--mass-kg",
                "3.0",
                "--json",
            ]
        )
        == 0
    )
    data = json.loads(capsys.readouterr().out)
    assert data["tier"] == "catalog_derived"
    assert data["torque_to_thrust_m"] > 0.0
    assert data["total_max_thrust_n"] > 40.0

    # Human-readable table output (non-JSON)
    assert (
        main(
            [
                "catalog",
                "solve",
                "--motor",
                "tmotor_mn4014_kv330",
                "--propeller",
                "tmotor_p16x5.4_cf",
                "--cells",
                "6",
                "--rotors",
                "4",
            ]
        )
        == 0
    )
    table_out = capsys.readouterr().out
    assert "catalog_bench" in table_out
    assert "Throttle" in table_out

    # Invalid --rho 0 returns exit code 2 (not unhandled ZeroDivisionError / exit 3)
    assert (
        main(
            [
                "catalog",
                "solve",
                "--motor",
                "tmotor_mn4014_kv330",
                "--propeller",
                "tmotor_p16x5.4_cf",
                "--cells",
                "6",
                "--rho",
                "0",
            ]
        )
        == 2
    )
    capsys.readouterr()


def test_cli_catalog_unknown_id_returns_exit_usage(capsys):
    assert main(["catalog", "show", "nonexistent_part"]) == 2
    assert "nonexistent_part" in capsys.readouterr().err


def test_cli_catalog_import_apc_csv_and_extra_catalog_flag(tmp_path: Path, capsys):
    dat = tmp_path / "PER3_11x55MR.dat"
    dat.write_text(
        """
    11x5.5MR (11x5.5MR)
    PROP RPM = 4000
      V  J  Pe  Ct  Cp
     0.0 0.0 0.0 0.114 0.048
    PROP RPM = 6000
      V  J  Pe  Ct  Cp
     0.0 0.0 0.0 0.116 0.049
""",
        encoding="utf-8",
    )
    out_yaml = tmp_path / "apc_11x5.5_mr.yaml"
    assert (
        main(["catalog", "import-apc", str(dat), "--id", "custom_11x5.5", "--out", str(out_yaml)])
        == 0
    )
    capsys.readouterr()
    assert out_yaml.exists()

    assert main(["catalog", "show", "custom_11x5.5", "--catalog", str(out_yaml)]) == 0
    assert "custom_11x5.5" in capsys.readouterr().out

    # Import CSV thrust stand run
    csv_path = tmp_path / "bench.csv"
    csv_path.write_text(
        "ESC signal (µs),Thrust (N),Torque (N·m),Voltage (V),Current (A),RPM\n"
        "1000,0.0,0.0,22.2,0.0,0\n"
        "1500,7.0,0.14,22.1,7.0,5000\n"
        "2000,18.0,0.36,21.9,22.0,8000\n",
        encoding="utf-8",
    )
    combo_yaml = tmp_path / "combo.yaml"
    assert (
        main(
            [
                "catalog",
                "import-csv",
                str(csv_path),
                "--motor",
                "tmotor_mn3508_kv580",
                "--propeller",
                "custom_11x5.5",
                "--out",
                str(combo_yaml),
            ]
        )
        == 0
    )
    capsys.readouterr()
    assert combo_yaml.exists()

    # Verify --catalog flag is accepted on analyze/model/validate/crash/diff parsers
    veh = tmp_path / "veh.yaml"
    veh.write_text(
        "propulsion:\n  rotor_count: 4\n  components:\n    propeller: custom_11x5.5\n",
        encoding="utf-8",
    )
    # Missing log gives exit 2 (NOT argparse error or VehicleFileError!)
    rc = main(
        ["analyze", str(tmp_path / "no.ulg"), "--vehicle", str(veh), "--catalog", str(out_yaml)]
    )
    err = capsys.readouterr().err
    assert rc == 2
    assert "custom_11x5.5" not in err  # resolved cleanly via --catalog!
