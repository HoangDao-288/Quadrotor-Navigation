# Roadmap

Each milestone is one or more small pull requests and ends with `scripts/check.sh` passing.

## Done

- **M0 Foundation.** Environment, Git and GitHub, build skeleton, RotorPy investigation.
- **M1 Architecture and C++ interfaces.** Common types, validation, abstract interfaces and decision records.

## Next

- **M2 Python bindings.** Implement the bridge in [interfaces.md](interfaces.md).
  *Done when* every common type passes to C++ and back unchanged, values are read-only, and bad shapes and
  NaN raise the documented errors.
- **M3 RotorPy adapter.** Conversions, command validation, bounds check, logging and stop reasons.
  *Done when* RotorPy's own controller gives matching results through the adapter and in a direct run, and
  a failed run still returns its log.
- **M4 Actuator allocator.** Allocation matrix and a saturation policy.
  *Done when* it matches RotorPy's matrix for the Crazyflie and PX4 layouts, and saturation is tested.
- **M5 Controller.** Geometric SE(3) controller.
  *Done when* hover and step responses meet limits agreed beforehand, compared with RotorPy's `SE3Control`.
- **M6 Trajectory generation.** Minimum-snap polynomials with time allocation.
  *Done when* continuity, limits and end conditions are tested, and M5 tracks the result.
- **M7 Planning.** Grid A* as a baseline, then a sampling-based planner behind the same interface.
  *Done when* paths keep their clearance and impossible problems return the right status.
- **M8 Full system.** Seeded obstacle scenarios from start to goal, with metrics.
  *Done when* the agreed scenario set completes without collision.
- **M9 Robustness.** Wind, sensor noise, model mismatch and lower control rates.

Allocation comes before control so that the first controller flies through the real command path. Planning
comes last because hand-written paths are enough to test everything before it.

## Decisions still needed

- Saturation policy in M4. Recommendation: keep roll and pitch moments first, then thrust, then yaw.
- Acceptance limits for M5 and the scenario set for M8.

## Risks

- Smooth trajectories can cut corners into obstacles even when the path is clear (M6, M8).
- Low Crazyflie thrust-to-weight makes saturation likely; trajectories need explicit limits.
- Development is on Ubuntu 22.04 while the target is 24.04. CI on 24.04 would cover the difference.
