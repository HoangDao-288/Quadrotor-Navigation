# RotorPy 3.0.0 API notes

Taken from the source installed in `.venv`. Items marked **[tested]** are checked by
`tests/rotorpy/test_rotorpy_contract.py`.

## Entry points

- `rotorpy.environments.Environment(vehicle, controller, trajectory, wind_profile=None, imu=None,
  mocap=None, world=None, estimator=None, camera=None, sim_rate=100, safety_margin=0.25)`; `run(...)`
  returns a dict of time histories.
- `rotorpy.simulate.simulate(...)` is the loop that `run()` calls. It returns a 10-tuple: time, state,
  control, flat, IMU, IMU ground truth, mocap, state estimate, exit status, camera.
- `rotorpy.vehicles.multirotor.Multirotor(quad_params, initial_state=..., control_abstraction=...,
  aero=True, enable_ground=False, integrator_kwargs=None)`.

## Objects we must supply

**Trajectory:** `update(t)` returns a dict with `x`, `x_dot`, `x_ddot`, `x_dddot`, `x_ddddot`, `yaw`,
`yaw_dot`, `yaw_ddot`. With `terminate=None`, RotorPy also calls `update(np.inf)` to find the end point.

**Controller:** `update(t, state, flat_output)` returns a dict. The key read depends on the vehicle's
`control_abstraction`:

| `control_abstraction` | Keys read |
|---|---|
| `cmd_motor_speeds` (default) | `cmd_motor_speeds`, rad/s |
| `cmd_motor_thrusts` | `cmd_motor_thrusts`, N |
| `cmd_ctbm` | `cmd_thrust`, N; `cmd_moment`, N·m |
| `cmd_ctbr` | `cmd_thrust`; `cmd_w`, rad/s |
| `cmd_ctatt` | `cmd_thrust`; `cmd_q` |
| `cmd_vel` | `cmd_v`, m/s |
| `cmd_acc` | `cmd_acc`, m/s², gravity included |

## State and conventions

State keys: `x`, `v` (world frame), `q` (`[x, y, z, w]`, body to world), `w` (body frame), `wind`,
`rotor_speeds`. The world is z-up and gravity is 9.81 m/s². **[tested]**

The rotor force to thrust and moment matrix for the Crazyflie is, with `a = 0.043/√2` and
`k = k_m/k_eta` **[tested]**:

```
[ 1   1   1   1 ]   thrust
[ a  -a  -a   a ]   roll
[-a  -a   a   a ]   pitch
[ k  -k   k  -k ]   yaw
```

Crazyflie limits: 0.03 kg, 2500 rad/s maximum rotor speed, 0.072 s motor time constant. Hover is at about
1789 rad/s and maximum thrust-to-weight is about 1.95, which limits how aggressive trajectories can be.

## Loop order

Each iteration checks exit conditions, holds the previous command over one step, then samples the
trajectory and calls the controller at the new time. The controller gets the true state unless
`use_mocap=True`.

## Worlds

`World({'bounds': {'extents': [xmin, xmax, ymin, ymax, zmin, zmax]}, 'blocks': [{'extents': [...],
'color': ...}]})`. Blocks are axis-aligned boxes. Helpers: `World.empty`, `grid_forest`, `random_forest`,
`from_file`, `to_file`.

## Behaviour to watch for

1. **World bounds are ignored when there are no blocks.** The vehicle can leave an empty world without
   any error. **[tested]**
2. **A NaN command raises `ValueError`.** `NAN_VALUE`, `INF_VALUE` and `FLY_AWAY` exist but are never
   returned; an infinite speed is silently clipped to the maximum. The adapter must validate commands.
   **[tested for NaN]**
3. **`OVER_SPEED` triggers when any velocity component exceeds 20 m/s**, although its message says 100.
   **[tested]**
4. **`Environment.run()` needs `cmd_q`, `cmd_thrust`, `cmd_moment` and `cmd_motor_speeds`** whatever the
   abstraction, because it always builds a plotter. Calling `simulate()` avoids this. **[tested for
   `cmd_q`]**
5. **The controller template documents `cmd_rotor_thrusts`,** but the vehicle reads `cmd_motor_thrusts`.
6. **`safety_margin` applies to blocks, not to world bounds.** Bounds are checked at the vehicle's centre.
7. **The state vector is hardcoded to four rotors.**
8. **Ground contact is off by default,** so the vehicle can fall through z = 0.
9. **Sensor and motor noise use NumPy's global random state.** Call `np.random.seed()` for repeatable runs.
