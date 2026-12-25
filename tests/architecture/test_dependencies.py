"""Enforces the dependency rules in docs/architecture.md by scanning the sources."""

import ast
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
CPP = ROOT / "cpp"
PACKAGE = ROOT / "python" / "quadnav"
ROTORPY_ADAPTER = PACKAGE / "adapters" / "rotorpy"

ALLOWED_INCLUDES = {
    "common": {"common"},
    "planning": {"common", "planning"},
    "trajectory": {"common", "trajectory"},
    "control": {"common", "control"},
    "allocation": {"common", "allocation"},
}
QUADNAV_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]quadnav/(\w+)/', re.MULTILINE)
PYTHON_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"](?:pybind11/|Python\.h)', re.MULTILINE)


def cpp_violations(module: str, source: str) -> set[str]:
    found = set(QUADNAV_INCLUDE.findall(source)) - ALLOWED_INCLUDES[module]
    if PYTHON_INCLUDE.search(source):
        found.add("python")
    return found


def imported_packages(source: str) -> set[str]:
    names = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Import):
            names.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            names.add(node.module.split(".")[0])
    return names


@pytest.mark.parametrize("module", ALLOWED_INCLUDES)
def test_cpp_module_includes_only_allowed_modules(module):
    files = [p for p in (CPP / module).rglob("*") if p.suffix in {".hpp", ".h", ".cpp"}]
    violations = {str(p.relative_to(ROOT)): cpp_violations(module, p.read_text()) for p in files}
    assert not {path: found for path, found in violations.items() if found}


def test_every_cpp_module_is_covered():
    modules = {p.name for p in CPP.iterdir() if p.is_dir()} - {"bindings", "tests"}
    assert modules == set(ALLOWED_INCLUDES)


def test_rotorpy_is_imported_only_by_its_adapter():
    offenders = [
        str(path.relative_to(ROOT))
        for path in PACKAGE.rglob("*.py")
        if not path.is_relative_to(ROTORPY_ADAPTER)
        and "rotorpy" in imported_packages(path.read_text())
    ]
    assert not offenders


def test_scanners_detect_violations():
    assert cpp_violations("planning", '#include "quadnav/trajectory/x.hpp"') == {"trajectory"}
    assert cpp_violations("control", "#include <pybind11/numpy.h>") == {"python"}
    assert cpp_violations("control", '#include "quadnav/common/x.hpp"') == set()
    assert "rotorpy" in imported_packages("from rotorpy.world import World")
