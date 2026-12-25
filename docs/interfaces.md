# Interfaces

The headers in `cpp/*/include` are the definitions; this page shows how they fit together.

## Common types

```mermaid
classDiagram
    class VehicleState {
        Vector3d position
        Vector3d velocity
        Quaterniond attitude
        Vector3d angular_velocity
    }
    class Map3D {
        Box3D bounds
        vector~Obstacle3D~ obstacles
    }
    class Obstacle3D {
        Box3D box
    }
    class Box3D {
        Vector3d min
        Vector3d max
    }
    class Path {
        vector~Vector3d~ waypoints
    }
    class TrajectoryPoint {
        Vector3d position
        Vector3d velocity
        Vector3d acceleration
        Vector3d jerk
        Vector3d snap
        double yaw
        double yaw_rate
        double yaw_acceleration
    }
    class VehicleParameters {
        double mass
        Matrix3d inertia
        Rotor[4] rotors
        double thrust_coefficient
        double torque_coefficient
        double min_rotor_speed
        double max_rotor_speed
        double motor_time_constant
        double gravity
    }
    class Rotor {
        Vector3d position
        int yaw_torque_sign
    }
    class WrenchCommand {
        double collective_thrust
        Vector3d moment
    }
    class ActuatorCommand {
        Vector4d rotor_speeds
    }
    Map3D *-- Obstacle3D
    Map3D *-- Box3D
    Obstacle3D *-- Box3D
    VehicleParameters *-- Rotor
```

| Quantity | Frame | Unit |
|---|---|---|
| Positions, velocities, accelerations, boxes | World, z-up | m, s |
| Attitude | Rotates body to world | Unit quaternion |
| Angular velocity, moment, thrust direction (+z) | Body: x-forward, y-left, z-up | rad/s, N·m, N |
| Rotor speeds | Vehicle's own rotor order | rad/s |

Each type that crosses a module boundary has a `validate()` function that throws `InvalidInput`.

`VehicleParameters` leaves out drag, so controllers treat it as a disturbance. Add the coefficients when an
algorithm needs them.

## Core interfaces

```mermaid
classDiagram
    class CorePlanner {
        <<abstract>>
        plan(Map3D, PlanRequest) PlanResult
    }
    class CoreTrajectoryGenerator {
        <<abstract>>
        generate(Map3D, TrajectoryRequest) TrajectoryResult
    }
    class CoreTrajectory {
        <<abstract>>
        duration() double
        sample(double time) TrajectoryPoint
    }
    class CoreController {
        <<abstract>>
        reset()
        update(double time, VehicleState, TrajectoryPoint) WrenchCommand
    }
    class CoreActuatorAllocator {
        <<abstract>>
        allocate(WrenchCommand) AllocationResult
    }
    class PlanResult {
        PlanStatus status
        Path path
        string message
    }
    class TrajectoryResult {
        TrajectoryStatus status
        unique_ptr~CoreTrajectory~ trajectory
        string message
    }
    class AllocationResult {
        ActuatorCommand command
        WrenchCommand achieved
        bool saturated
    }
    CorePlanner ..> PlanResult
    CoreTrajectoryGenerator ..> TrajectoryResult
    TrajectoryResult *-- CoreTrajectory
    CoreActuatorAllocator ..> AllocationResult
```

Settings such as gains, grid resolution or `VehicleParameters` go to the implementation's constructor, so
the interfaces do not change when an algorithm does.

| Interface | Can hold state | Expected failures |
|---|---|---|
| `CorePlanner` | Yes, such as a random generator | `PlanStatus` |
| `CoreTrajectoryGenerator` | Yes | `TrajectoryStatus` |
| `CoreTrajectory` | No, immutable | None |
| `CoreController` | Yes, cleared by `reset()` | None |
| `CoreActuatorAllocator` | No | `saturated` flag |

## Python/C++ bridge (design)

`cpp/bindings` exposes the types, interfaces and implementations as `quadnav._core`. It only converts
types; behaviour belongs in the core or the adapter.

| C++ | Python |
|---|---|
| Common types | Classes built with keyword arguments; read-only afterwards |
| `Vector3d`, `Vector4d`, `Matrix3d` | `float64` arrays; a wrong shape raises `TypeError` |
| `Quaterniond` | Array `[x, y, z, w]` |
| Status enums | `enum.Enum` |
| `unique_ptr<const CoreTrajectory>` | Object owned by Python, or `None` |
| `InvalidInput` | `quadnav.InvalidInput`, a `ValueError` |

`plan()` and `generate()` release the GIL because they can be slow. `sample()`, `update()` and `allocate()`
keep it, since releasing it would gain nothing on such short calls.

### Before the flight

```mermaid
sequenceDiagram
    participant O as Orchestrator (Python)
    participant P as CorePlanner (C++)
    participant G as CoreTrajectoryGenerator (C++)
    participant A as RotorPy adapter (Python)
    O->>P: plan(map, request)
    P-->>O: PlanResult
    Note over O: stop here if status is not success
    O->>G: generate(map, request with path)
    G-->>O: TrajectoryResult
    Note over O: stop here if status is not success
    O->>A: run(map, vehicle, trajectory, controller, allocator)
```

### One simulation step

```mermaid
sequenceDiagram
    participant R as simulate() (RotorPy)
    participant T as Trajectory adapter
    participant C as Controller adapter
    participant K as C++ core
    R->>R: vehicle.step(state, held command)
    R->>T: update(t)
    T->>K: trajectory.sample(t)
    K-->>T: TrajectoryPoint
    T-->>R: flat output dict
    R->>C: update(t, state dict, flat dict)
    C->>C: copy state into VehicleState
    C->>K: controller.update(t, state, point)
    K-->>C: WrenchCommand
    C->>K: allocator.allocate(wrench)
    K-->>C: AllocationResult
    C->>C: validate and log
    C-->>R: cmd_motor_speeds
```

RotorPy sees two ordinary Python objects with `update()` methods. The state it passes to the controller
adapter is the feedback path: true state by default, or noisy motion capture with `use_mocap=True`, which
has only `x`, `v`, `q` and `w`. The adapter must therefore not depend on `rotor_speeds` or `wind`.

### Adapter mapping

| Core | RotorPy |
|---|---|
| `VehicleState` position, velocity, attitude, angular_velocity | `x`, `v`, `q`, `w` |
| `TrajectoryPoint` | `x`, `x_dot`, `x_ddot`, `x_dddot`, `x_ddddot`, `yaw`, `yaw_dot`, `yaw_ddot` |
| `ActuatorCommand::rotor_speeds` | `cmd_motor_speeds` |
| `Box3D` min, max | `extents` = `[xmin, xmax, ymin, ymax, zmin, zmax]` |
| `rotors[i]` position, yaw_torque_sign | i-th entry of `rotor_pos`, `rotor_directions[i]` |
| `thrust_coefficient`, `torque_coefficient` | `k_eta`, `k_m` |
| `motor_time_constant` | `tau_m` |

### Errors

| Event | What happens |
|---|---|
| No path, or infeasible trajectory | Status returned; the orchestrator records it and does not fly |
| Malformed input | `InvalidInput` passes through pybind11 and RotorPy to the adapter |
| Rotor saturation | Flag logged; the flight continues |
| Collision, over-speed, over-spin | RotorPy's `ExitStatus`, converted to our own type |
| Vehicle outside the map | Our `terminate` callback stops the run, because RotorPy may not check |
| Any exception during the flight | `simulate()` loses its history, so the adapter returns its own log with the error |
