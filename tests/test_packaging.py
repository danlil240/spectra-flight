"""Packaging, metadata, packaged data files, workflows, and documentation link checks."""

from __future__ import annotations

import importlib.resources
import re

import pytest
import yaml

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
    entry_pts = project.get("entry-points", {}).get("spectra_flight.exporters", {})
    assert {"sih", "gazebo", "matlab"} <= set(entry_pts)
    sdist_include = data["tool"]["hatch"]["build"]["targets"]["sdist"]["only-include"]
    assert "src" in sdist_include and "LICENSE" in sdist_include
    assert not any("spike" in entry for entry in sdist_include)


def test_packaged_data_files_load_via_importlib_resources():
    """Packaged check files and Gazebo SDF template load cleanly as package resources."""
    for name in ("checks_default.yaml", "checks_fixed_wing.yaml", "checks_vtol.yaml"):
        checks = importlib.resources.files("spectra_flight.engine").joinpath(name)
        assert checks.is_file() and checks.read_text(encoding="utf-8").strip(), name
    template = importlib.resources.files("spectra_flight.engine.export").joinpath(
        "gazebo_template.sdf"
    )
    assert template.is_file() and "<sensor" in template.read_text(encoding="utf-8")


def test_sitl_gate_workflow_uses_pip_install():
    workflow = (REPO_ROOT / "examples" / "sitl-gate" / "github-workflow.yml").read_text(
        encoding="utf-8"
    )
    assert "pip install spectra-flight" in workflow
    assert "repository: danlil240/spectra-flight" not in workflow


def test_github_workflows_are_valid_yaml():
    if not (REPO_ROOT / ".github").is_dir():
        pytest.skip(".github/ is not packaged in sdist")
    ci_path = REPO_ROOT / ".github" / "workflows" / "ci.yml"
    rel_path = REPO_ROOT / ".github" / "workflows" / "release.yml"
    ci_text = ci_path.read_text(encoding="utf-8")
    rel_text = rel_path.read_text(encoding="utf-8")
    ci = yaml.safe_load(ci_text)
    rel = yaml.safe_load(rel_text)

    assert {"lint", "test", "package"} <= set(ci["jobs"])
    assert "ruff check src tests" in ci_text
    assert "pytest" in ci_text
    assert "python -m build" in ci_text and "twine check" in ci_text
    assert "default_checks" in ci_text and "gazebo_template.sdf" in ci_text
    assert "tarfile" in ci_text and "/spike/" in ci_text

    # PyYAML 1.1 parses bare `on:` as boolean True
    triggers = rel.get("on", rel.get(True))
    assert "v*" in triggers["push"]["tags"]
    assert "spectra_flight.__version__" in rel_text
    assert "pypa/gh-action-pypi-publish" in rel_text
    assert rel["jobs"]["publish-pypi"]["permissions"]["id-token"] == "write"


def test_docs_and_readme_links():
    """Review Focus 5: README is concise with absolute GitHub links (PyPI-safe) that all exist,
    four user guides exist under docs/guide/, and CHANGELOG.md has a [0.1.0] entry."""
    changelog = (REPO_ROOT / "CHANGELOG.md").read_text(encoding="utf-8")
    assert "## [0.1.0]" in changelog
    assert "## [0.2.0]" in changelog

    guides = (
        "getting-started.md",
        "checks-and-ci.md",
        "crash-investigation.md",
        "drag-and-model.md",
        "export-and-replay.md",
        "fixed-wing.md",
        "vtol.md",
    )
    for name in guides:
        path = REPO_ROOT / "docs" / "guide" / name
        assert path.is_file() and path.stat().st_size > 500, path

    readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
    lines = readme.splitlines()
    assert 100 <= len(lines) <= 260, f"README.md has {len(lines)} lines"
    assert "pip install spectra-flight" in readme
    assert 'pip install "spectra-flight[app]"' in readme
    # No relative repo links in README (PyPI does not resolve relative Markdown links)
    assert not re.search(r"\]\((?:docs|examples|src|LICENSE|CHANGELOG)", readme)
    # Every GitHub blob/tree link to this repository must point to a real path
    prefix = "https://github.com/danlil240/spectra-flight/"
    urls = re.findall(r"https://github\.com/danlil240/spectra-flight/(?:blob|tree)/main/([^)#\s]+)",
                      readme)
    assert urls, f"expected full {prefix} links in README.md"
    has_design_docs = (REPO_ROOT / "docs" / "design").is_dir()
    for rel_path in urls:
        if rel_path.startswith("docs/design/") and not has_design_docs:
            continue
        assert (REPO_ROOT / rel_path).exists(), f"broken README link: {rel_path}"

    # Verify SITL failure-injection script syntax and crash pattern exposure
    import ast

    fly_src = (REPO_ROOT / "examples" / "sitl-gate" / "fly.py").read_text(encoding="utf-8")
    ast.parse(fly_src)
    assert '"crash": fly_crash' in fly_src and '"--failure"' in fly_src
