# quadnav

Modular autonomous navigation for a quadrotor: 3D path planning, trajectory generation and flight
control in C++17, simulated with [RotorPy](https://github.com/spencerfolk/rotorpy) from Python 3.12.

**Status:** C++ data types and interfaces are defined. No algorithm is implemented yet. See the
[roadmap](docs/roadmap.md).

## Setup

System packages (install these yourself if they are missing):

```bash
sudo apt install g++ libeigen3-dev libgtest-dev python3-venv git
```

Everything else is installed inside the repository, without sudo:

```bash
scripts/bootstrap.sh   # creates .tools (uv, Python 3.12) and .venv (locked dependencies)
scripts/check.sh       # builds, then runs the C++ tests, lint and Python tests
```

For interactive work, run `source scripts/env.sh` first. It activates the venv and removes ROS from
that shell only; a sourced ROS Humble otherwise leaks Python 3.10 packages into the project.

## Layout

| Path | Contents |
|---|---|
| `cpp/common` | Shared data types; depends only on Eigen |
| `cpp/planning`, `cpp/trajectory`, `cpp/control`, `cpp/allocation` | Algorithm modules; each depends only on `common` |
| `cpp/bindings` | pybind11 extension, the only C++ that knows about Python |
| `cpp/tests` | GoogleTest unit tests |
| `python/quadnav/adapters/rotorpy` | The only code that imports RotorPy |
| `python/quadnav/scenarios` | World and scenario generation |
| `python/quadnav/orchestration` | Wires the modules together and runs experiments |
| `python/quadnav/visualization` | Plots and reports |
| `scenarios` | Scenario data files |
| `tests` | pytest: unit, architecture rules, RotorPy contract |

## Documentation

- [Architecture](docs/architecture.md)
- [Interfaces and Python bridge](docs/interfaces.md)
- [Decision records](docs/adr/README.md)
- [RotorPy 3.0.0 API notes](docs/rotorpy_api.md)
- [Roadmap](docs/roadmap.md)
