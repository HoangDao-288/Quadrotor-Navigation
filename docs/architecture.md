# Architecture

Each module can be replaced and tested alone. Modules exchange plain data types and never call each
other. Exact contracts are in [interfaces.md](interfaces.md), simulator behaviour in
[rotorpy_api.md](rotorpy_api.md), and the reasoning in the [decision records](adr/README.md).

**Implemented:** the common types, their validation, and the abstract C++ interfaces.
**Designed only:** the Python bindings, the RotorPy adapter, the orchestrator and every algorithm.

## System

```mermaid
flowchart LR
    SCN[Scenario] -->|Map3D, start, goal| PLAN[Planner]
    PLAN -->|Path| GEN[Trajectory generator]
    SCN -->|Map3D| GEN
    GEN -->|CoreTrajectory| TRJ[Trajectory]

    subgraph Loop["Every control step"]
        TRJ -->|TrajectoryPoint| CTRL[Flight controller]
        CTRL -->|WrenchCommand| ALLOC[Actuator allocator]
        ALLOC -->|ActuatorCommand| ADP[Simulator adapter]
        ADP -->|VehicleState| CTRL
        ADP <-->|dicts| SIM[RotorPy]
    end
```

## Modules

| Module | Responsible for | Must not know about |
|---|---|---|
| `planning` | A collision-free geometric path | Time, dynamics, the vehicle model |
| `trajectory` | Timing, smoothness, speed and acceleration limits, clearance after smoothing | Which planner made the path; the controller |
| `control` | The wrench that tracks the reference | Rotor geometry and limits; where the reference comes from |
| `allocation` | Rotor speeds for a wrench, and saturation | Why the wrench was requested |
| `adapters/rotorpy` | Converting types, calling RotorPy, validating, stopping and logging | Algorithm internals |
| `orchestration` | Choosing implementations, connecting them, handling failures | RotorPy's data formats |

## Module dependencies

Arrows mean "depends on".

```mermaid
flowchart TD
    ORCH[orchestration] --> SCN[scenarios]
    ORCH --> VIS[visualization]
    ORCH --> ADP[adapters/rotorpy]
    ORCH --> BIND[cpp/bindings]
    ADP --> RPY[RotorPy]
    ADP --> BIND
    SCN --> BIND
    BIND --> PLAN[planning]
    BIND --> TRAJ[trajectory]
    BIND --> CTRL[control]
    BIND --> ALLOC[allocation]
    PLAN --> COM[common]
    TRAJ --> COM
    CTRL --> COM
    ALLOC --> COM
    COM --> EIG[Eigen]
```

| Rule | Enforced by |
|---|---|
| Algorithm modules depend only on `common` | Each header is compiled alone against its allowed libraries; `tests/architecture` |
| Core C++ does not depend on Python | `tests/architecture`; the `asan` preset builds without Python |
| Only the adapter imports RotorPy | `tests/architecture` |

## Validation

Problems this design could have, and how each is handled. "Planned" items belong to the milestone named.

### Circular dependencies

None: the graph above is acyclic, and every algorithm module is one level above `common`. The likely
way to create a cycle is the adapter importing the orchestrator to report results. It must return
results instead. Planned: extend `tests/architecture` to cover this when both exist (M3).

### Tight coupling

- **Trajectory and map.** The generator takes a `Map3D` because smoothing can leave a clear path. It
  depends on the map type, not on the planner ([ADR 6](adr/0006-map-as-boxes.md)).
- **Controller and allocator.** Saturation affects integrators, but the controller is not told about it.
  If anti-windup is needed, the orchestrator can pass `AllocationResult::achieved` back through a new
  controller method.
- **Model values.** RotorPy's `quad_params` is the only source of `VehicleParameters`. Copying numbers
  into C++ would let the two drift apart.
- **`common` growing too large.** A type belongs there only if two modules exchange it.

### Data ownership

| Risk | Handling |
|---|---|
| RotorPy passes its live state; changing it corrupts the simulation (tested) | The adapter copies every array into a `VehicleState` |
| A trajectory outlives its path or generator | It owns all its data; tested in `test_interfaces.cpp` |
| NumPy views of C++ members change after later writes (seen in a prototype) | Python values are read-only and built once ([ADR 5](adr/0005-python-bridge.md)) |
| Two vehicles share one stateful controller | One instance per vehicle; `reset()` before each run |

### Frames

| Risk | Handling |
|---|---|
| `[x, y, z, w]` against Eigen's `(w, x, y, z)` constructor | Convert only through `coeffs()`; the order is tested in C++ and against RotorPy |
| Body rates taken as world rates | The frame is stated on every field; rates are always body frame |
| Rotor numbering differs between vehicles (tested: Crazyflie and PX4) | Order and signs come from `VehicleParameters`, never from an assumed layout |
| Yaw jumps at ±π | Trajectory yaw is continuous; the controller must wrap the *error* |
| RotorPy's IMU treats body angular acceleration as world, and ignores sensor rotation for the gyro | Harmless with the default IMU at the centre of mass; do not trust an offset IMU |

### Units

Everything is SI, with angles in radians. Two places need care:

- Rotor commands are speeds in rad/s, not thrusts in N, RPM or a 0–1 throttle.
- `TrajectoryPoint::acceleration` excludes gravity, while RotorPy's `cmd_acc` includes it. We do not use
  `cmd_acc`.

### Timing

| Risk | Handling |
|---|---|
| RotorPy runs physics, trajectory and controller at one rate | The adapter can run the controller every Nth step and hold the command. It counts steps instead of comparing times |
| Time is accumulated, so it drifts by about 1e-13 s and a 5 s run at 100 Hz ends at 5.01 s | `sample()` is defined for all times; never compare times for equality |
| RotorPy may ask for the reference at `inf` | `sample(inf)` returns the final position at rest |
| Commands are held for one step, and Crazyflie motors lag by 0.072 s | The motor lag dominates at 100 Hz and limits attitude gains; tune with the real motor model |
| A slow planner would delay a real vehicle, but simulated time simply waits | Record planning time as a metric |

Measured on the development machine: RotorPy takes about 1.8 ms per step at 100 Hz. A prototype state
conversion plus C++ call took about 3 µs, so crossing the language boundary is not a bottleneck.
