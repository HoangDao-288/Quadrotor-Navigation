# Architecture

## Goal

Planner, trajectory generator, controller and simulator can each be replaced and tested alone. They
exchange plain data types and never call each other.

## Dependencies

Arrows mean "depends on".

```mermaid
flowchart TD
    subgraph Python
        ORCH[orchestration]
        VIS[visualization]
        SCN[scenarios]
        ADP[adapters/rotorpy]
    end
    RPY[RotorPy]
    BIND[cpp/bindings]
    subgraph Core["C++ core"]
        PLAN[planning]
        TRAJ[trajectory]
        CTRL[control]
        COM[common]
    end
    EIG[Eigen]

    ORCH --> SCN
    ORCH --> VIS
    ORCH --> ADP
    ORCH --> BIND
    ADP --> RPY
    ADP --> BIND
    BIND --> PLAN
    BIND --> TRAJ
    BIND --> CTRL
    PLAN --> COM
    TRAJ --> COM
    CTRL --> COM
    COM --> EIG
```

| Rule | Enforced by |
|---|---|
| Algorithm modules depend only on `common` | Separate CMake include roots, and `tests/architecture` |
| Core C++ does not depend on Python | `tests/architecture`; the `asan` preset also builds without Python |
| Only the adapter imports RotorPy | `tests/architecture` |

## Runtime flow

1. `scenarios` produces a world, a start and a goal.
2. The planner turns them into a geometric path: positions, with no timing.
3. The trajectory generator turns the path into a time-parameterised trajectory.
4. On every control step the orchestrator samples the trajectory and passes the sample and the
   vehicle state to the controller, which returns a command.
5. The adapter converts RotorPy state to common types, and the command back to RotorPy's format.

RotorPy's `simulate()` owns the loop. It accepts any objects with the right `update()` methods, so the
adapter supplies a trajectory object and a controller object that delegate to the core.

## Proposed data contracts

These are inputs to Phase 5, not implemented types.

| Type | Contents | From → to |
|---|---|---|
| `WorldMap` | Bounds and axis-aligned boxes | scenarios → planner, trajectory |
| `Path` | Ordered 3D waypoints | planner → trajectory |
| `FlatOutput` | Position to snap; yaw and its first two derivatives | trajectory → controller |
| `VehicleState` | Position, velocity, attitude, body rates | adapter → controller |
| `VehicleParams` | Mass, inertia, rotor geometry, coefficients and limits | adapter → trajectory, controller |
| `ControlCommand` | Collective thrust and body moment, or motor speeds | controller → adapter |

Interfaces (`PathPlanner`, `TrajectoryGenerator`, `Trajectory`, `Controller`) will be abstract C++ classes
living in the module that implements them, because no other C++ module needs them.

Conventions for units, frames and quaternions are in `CLAUDE.md`.

## Decisions and trade-offs

**Modules are combined in Python, not in C++.** The C++ modules stay free of glue, and experiments are
quick to change. The cost is one Python/C++ call per control step, small next to RotorPy's own Python
integration step. A C++ pipeline can be added later without changing the modules.

**The trajectory generator may read the world map.** A smooth trajectory through collision-free
waypoints can still cut a corner into an obstacle. Since `WorldMap` lives in `common`, the generator can
check this without depending on the planner.

**The world is a set of boxes, not a voxel grid.** This is exact and matches RotorPy's own model.
Planners that need a grid build one internally. Sensor-built maps would need a new representation.

**The extension is built straight into `python/quadnav`.** There is a single build path and no install
step. The cost is that the project cannot be installed with pip; adding scikit-build-core would fix that.

**RotorPy is pinned to an exact version.** Its behaviour differs from its documentation in several
places, so upgrades must be deliberate. `tests/rotorpy` shows what changed.

## Open questions for Phase 5

- Command level: thrust and moment (simulator allocates motors) or motor speeds (controller owns
  allocation and saturation). Recommendation: motor speeds, so that saturation is handled in our code.
- Failure reporting for "no path found" and "infeasible trajectory". Recommendation: a result type with
  a status, keeping exceptions for programming errors.
- Whether the controller runs at the simulator rate or at its own fixed rate.
