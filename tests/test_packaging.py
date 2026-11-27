"""Packaging, metadata, packaged data files, workflows, and documentation link checks."""

from __future__ import annotations

import importlib.resources

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib  # type: ignore[no-redef]

from tests.conftest import REPO_ROOT


def test_license_and_pyproject_metadata():
    license_path = REPO_ROOT / "LICENSE"
    assert license_path.is_file(), "root MIT LICENSE file is missing"
    license_text = license_path.read_text(encoding="utf-8")
    assert "MIT License" in license_text and "Daniel Lilintal" in license_text

    data = tomllib.loads((REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    project = data["project"]
    assert "version" in project.get("dynamic", []), "version must come from __init__.py"
    assert "version" not in project, "version must not be duplicated in pyproject.toml"
    assert data["tool"]["hatch"]["version"]["path"] == "src/spectra_flight/__init__.py"
    assert project["urls"]["Repository"] == "https://github.com/danlil240/spectra-flight"
    assert project.get("authors") and project.get("classifiers") and project.get("keywords")
    app_deps = project["optional-dependencies"]["app"]
    assert "spectra-plot>=0.4.2; sys_platform == 'linux'" in app_deps
    sdist_include = data["tool"]["hatch"]["build"]["targets"]["sdist"]["include"]
    assert "src/" in sdist_include and "LICENSE" in sdist_include
    assert not any("spike" in entry for entry in sdist_include)


def test_packaged_data_files_load_via_importlib_resources():
    """Review Focus 1: checks_default.yaml and gazebo_template.sdf load as package resources."""
    checks = importlib.resources.files("spectra_flight.engine").joinpath("checks_default.yaml")
    template = importlib.resources.files("spectra_flight.engine.export").joinpath(
        "gazebo_template.sdf"
    )
    assert checks.is_file() and checks.read_text(encoding="utf-8").strip()
    assert template.is_file() and "<sensor" in template.read_text(encoding="utf-8")


def test_sitl_gate_workflow_uses_pip_install():
    workflow = (REPO_ROOT / "examples" / "sitl-gate" / "github-workflow.yml").read_text(
        encoding="utf-8"
    )
    assert "pip install spectra-flight" in workflow
    assert "repository: danlil240/spectra-flight" not in workflow
