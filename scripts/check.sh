#!/usr/bin/env bash
# Builds the project and runs every check.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh

cmake --preset dev
cmake --build --preset dev
ctest --preset dev
ruff check python tests
ruff format --check python tests
pytest
