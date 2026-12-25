# Source this file: `source scripts/env.sh`
#
# Activates the project venv and removes ROS from this shell only. A sourced ROS
# Humble puts Python 3.10 packages on PYTHONPATH and its own prefix on PATH,
# where Python 3.12, pytest and CMake would pick them up.
_quadnav_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

unset PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v '^/opt/ros/' | paste -sd:)"
export PATH
export UV_PYTHON_INSTALL_DIR="$_quadnav_root/.tools/python"

if [ -f "$_quadnav_root/.venv/bin/activate" ]; then
  source "$_quadnav_root/.venv/bin/activate"
fi
unset _quadnav_root
