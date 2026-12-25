# Roadmap

Each milestone is one or more small pull requests and ends with `scripts/check.sh` passing.

## Done

- **Phase 1:** isolated Python 3.12 environment, toolchain and lock file.
- **Phase 2:** local Git repository. The GitHub remote is still to be connected.
- **Phase 3:** RotorPy 3.0.0 investigated, with contract tests.
- **Phase 4:** architecture, CMake skeleton and dependency tests.

## Next: Phase 5, interface design

- Settle the open questions in [architecture.md](architecture.md).
- Implement the `common` types and the abstract interfaces, with validation and unit tests.
- Bind them to Python. Test round trips for shapes, quaternion order and invalid input.

*Done when* a Python test passes every common type to C++ and back unchanged.

## Phase 6, implementation planning

- Choose the first algorithm for each module and define its acceptance tests.
- Define benchmark scenarios and metrics: tracking error, clearance, planning time, success rate.

## Implementation milestones

The order gives a flying system early, then replaces the simple parts.

1. **RotorPy adapter.** Convert states and commands, validate commands and check world bounds.
   *Done when* RotorPy's own controller flies through our adapter with results matching a direct run.
2. **Controller.** Geometric SE(3) controller with motor allocation and saturation.
   *Done when* hover and step responses meet limits set in Phase 6, compared with `SE3Control`.
3. **Trajectory generation.** Minimum-snap polynomials with time allocation.
   *Done when* continuity and dynamic limits are tested, and the controller tracks the result.
4. **Planning.** Grid A* as a baseline, then a sampling-based planner behind the same interface.
   *Done when* paths keep the required clearance and impossible problems are reported as such.
5. **Full system.** Obstacle scenarios from start to goal, including trajectory collision checks.
   *Done when* a fixed set of seeded scenarios completes without collision.
6. **Robustness.** Wind, sensor noise and model mismatch.

## Known risks

- Smooth trajectories can cut corners into obstacles even when the path is clear (milestones 3 and 5).
- Low Crazyflie thrust-to-weight makes saturation likely; trajectories need explicit limits.
- Development is on Ubuntu 22.04 while the target is 24.04. CI on 24.04 would cover the difference.
