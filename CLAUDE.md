# quadnav

Autonomous quadrotor navigation. C++17 algorithms, pybind11 bindings, RotorPy simulation in Python 3.12.
Read `docs/architecture.md` before adding a module or changing an interface, and
`docs/rotorpy_api.md` before touching the RotorPy adapter.

## Commands

```bash
scripts/bootstrap.sh          # create or update the environment
scripts/check.sh              # build and run every check
source scripts/env.sh         # needed before the commands below
cmake --build --preset dev    # incremental build
ctest --preset dev            # C++ tests
pytest tests/unit             # one group of Python tests
cmake --preset asan && cmake --build --preset asan && ctest --preset asan
```

Add a dependency by editing `pyproject.toml`, then running `.tools/bin/uv lock` and `scripts/bootstrap.sh`.

## Architecture rules

- `planning`, `trajectory` and `control` include only their own headers and `common`.
- No C++ outside `cpp/bindings` includes pybind11 or Python headers.
- Only `python/quadnav/adapters/rotorpy` imports `rotorpy`.
- Modules are combined only in `python/quadnav/orchestration`.
- `tests/architecture` enforces the first three. Fix the design, not the test.

## Conventions

- SI units, radians. World frame is z-up; body frame is x-forward, y-left, z-up.
- Attitude rotates body to world. Quaternions cross every boundary as `[x, y, z, w]`.
  `Eigen::Quaterniond(w, x, y, z)` takes w first, so build from `coeffs()` or named components.
- Body rates are in the body frame; position, velocity and acceleration are in the world frame.

## Working rules

- Never run sudo or change the system Python; ask the user.
- Never edit RotorPy inside `.venv`. Check its installed source before relying on an API.
- Make small, reviewable changes, one module at a time, each with tests.
- Explain the design and trade-offs before a major architectural change.
- Report the commands and tests run. Never claim a test passed without running it.
