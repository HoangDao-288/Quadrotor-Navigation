#!/usr/bin/env bash
# Creates the development environment inside the repository. Never uses sudo and
# never touches the system Python packages. Safe to re-run.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh

missing=()
for package in g++ libeigen3-dev libgtest-dev python3-venv; do
  dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -q 'install ok installed' || missing+=("$package")
done
if ((${#missing[@]})); then
  echo "Missing system packages. Install them, then re-run:" >&2
  echo "  sudo apt install ${missing[*]}" >&2
  exit 1
fi

if [ ! -x .tools/bin/uv ]; then
  /usr/bin/python3 -m venv .tools
  .tools/bin/pip install --quiet uv==0.14.0
fi
.tools/bin/uv python install --no-bin 3.12
.tools/bin/uv sync --locked --managed-python
echo "Ready. Run scripts/check.sh to build and test."
