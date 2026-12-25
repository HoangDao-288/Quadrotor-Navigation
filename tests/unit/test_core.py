import tomllib
from pathlib import Path

import quadnav

ROOT = Path(__file__).resolve().parents[2]


def test_extension_version_matches_pyproject():
    project = tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]
    assert quadnav.version() == project["version"]
