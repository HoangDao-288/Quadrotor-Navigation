"""Smoke test and contract for the pinned RotorPy version.

These tests record the behaviour described in docs/rotorpy_api.md. If one fails
after a RotorPy upgrade, review the adapter before changing the test.
"""

from importlib.metadata import version

import numpy as np
import pytest
from rotorpy.controllers.quadrotor_control import SE3Control
from rotorpy.environments import Environment
from rotorpy.simulate import ExitStatus, simulate
from rotorpy.trajectories.hover_traj import HoverTraj
from rotorpy.vehicles.crazyflie_params import quad_params
from rotorpy.vehicles.multirotor import Multirotor
from rotorpy.world import World

G = 9.81
HOVER_SPEED = np.sqrt(quad_params["mass"] * G / (4 * quad_params["k_eta"]))


class ConstantMotorSpeed:
    def __init__(self, speed):
        self.speed = speed

    def update(self, t, state, flat_output):
        return {"cmd_motor_speeds": np.full(4, self.speed)}


def initial_state(position=(0.0, 0.0, 0.0)):
    return {
        "x": np.array(position, dtype=float),
        "v": np.zeros(3),
        "q": np.array([0.0, 0.0, 0.0, 1.0]),
        "w": np.zeros(3),
        "wind": np.zeros(3),
        "rotor_speeds": np.full(4, HOVER_SPEED),
    }


def run(controller, position=(0.0, 0.0, 0.0), target=(0.0, 0.0, 0.0), world=None, t_final=5.0):
    """Runs simulate() directly and returns (time, state, control, exit status)."""
    vehicle = Multirotor(quad_params, initial_state=initial_state(position))
    env = Environment(vehicle, controller, HoverTraj(np.array(target)), world=world)
    time, state, control, *_, exit_status, _camera = simulate(
        env.world,
        vehicle.initial_state,
        vehicle,
        controller,
        env.trajectory,
        env.wind_profile,
        env.imu,
        env.mocap,
        env.estimator,
        t_final,
        0.01,
        env.safety_margin,
        False,
        terminate=False,
    )
    return time, state, control, exit_status


def test_version_is_pinned():
    assert version("rotorpy") == "3.0.0"


def test_reference_controller_reaches_hover_target():
    time, state, control, exit_status = run(SE3Control(quad_params), position=(0.5, 0.0, 0.0))
    assert exit_status is ExitStatus.TIMEOUT
    assert np.linalg.norm(state["x"][-1]) < 0.01
    assert set(state) == {"x", "v", "q", "w", "wind", "rotor_speeds"}
    assert control["cmd_motor_speeds"].shape == (len(time), 4)


def test_world_is_z_up_and_quaternion_is_xyzw():
    half_angle = np.pi / 8  # 45 degree positive pitch: +x is where thrust should point
    tilted = initial_state() | {"q": np.array([0, np.sin(half_angle), 0, np.cos(half_angle)])}
    vehicle = Multirotor(quad_params, aero=False)
    command = {"cmd_motor_speeds": np.full(4, HOVER_SPEED)}
    acceleration = vehicle.statedot(tilted, command, 0.01)["vdot"]
    expected = G * np.array([np.sin(np.pi / 4), 0.0, np.cos(np.pi / 4) - 1])
    np.testing.assert_allclose(acceleration, expected, atol=1e-9)


def test_allocation_matrix_matches_documentation():
    arm = 0.043 * np.sqrt(0.5)
    k = quad_params["k_m"] / quad_params["k_eta"]
    expected = [
        [1, 1, 1, 1],
        [arm, -arm, -arm, arm],
        [-arm, -arm, arm, arm],
        [k, -k, k, -k],
    ]
    np.testing.assert_allclose(Multirotor(quad_params).f_to_TM, expected, atol=1e-9)


def test_over_speed_limit_is_20_not_100():
    _, state, _, exit_status = run(ConstantMotorSpeed(0.0))
    assert exit_status is ExitStatus.OVER_SPEED
    assert 20 < abs(state["v"][-1, 2]) < 21


def test_nan_command_raises_instead_of_returning_nan_value():
    with pytest.raises(ValueError):
        run(ConstantMotorSpeed(np.nan))


def test_world_bounds_are_checked_only_when_blocks_exist():
    extents = [-1, 1, -1, 1, -1, 1]
    outside = (5.0, 0.0, 0.0)
    block = {"extents": [-0.9, -0.8, -0.9, -0.8, -1, 1]}
    empty = World.empty(extents)
    occupied = World({"bounds": {"extents": extents}, "blocks": [block]})

    def exit_status(world):
        return run(SE3Control(quad_params), outside, outside, world, t_final=0.1)[-1]

    assert exit_status(empty) is ExitStatus.TIMEOUT
    assert exit_status(occupied) is ExitStatus.COLLISION


def test_environment_run_requires_more_than_the_motor_command():
    env = Environment(Multirotor(quad_params), ConstantMotorSpeed(HOVER_SPEED), HoverTraj())
    with pytest.raises(KeyError, match="cmd_q"):
        env.run(t_final=0.1, terminate=False)


class RecordingController:
    """Wraps RotorPy's controller and records when and with what it is called."""

    def __init__(self, corrupt_state=False):
        self.inner = SE3Control(quad_params)
        self.corrupt_state = corrupt_state
        self.times = []

    def update(self, t, state, flat_output):
        self.times.append(t)
        self.state_keys = set(state)
        command = self.inner.update(t, state, flat_output)
        if self.corrupt_state:
            state["x"][:] = state["x"] + 0.01
        return command


def test_controller_runs_once_per_step_starting_at_zero():
    controller = RecordingController()
    time, *_ = run(controller, t_final=0.1)
    assert controller.times == list(time)
    assert time[0] == 0
    np.testing.assert_allclose(time, np.arange(len(time)) * 0.01, atol=1e-12)


def test_controller_receives_the_live_simulation_state():
    _, clean, *_ = run(RecordingController(), t_final=1.0)
    _, corrupted, *_ = run(RecordingController(corrupt_state=True), t_final=1.0)
    assert np.linalg.norm(clean["x"][-1] - corrupted["x"][-1]) > 0.1


def test_rotor_order_differs_between_vehicles():
    from rotorpy.vehicles.px4_sihsim_quadx_params import quad_params as px4_params

    crazyflie = np.sign(Multirotor(quad_params).f_to_TM)
    px4 = np.sign(Multirotor(px4_params).f_to_TM)
    assert not np.array_equal(crazyflie, px4)
    # Same formula for both: roll arm is +y, pitch arm is -x.
    for params in (quad_params, px4_params):
        positions = np.array(list(params["rotor_pos"].values()))
        matrix = Multirotor(params).f_to_TM
        np.testing.assert_allclose(matrix[1], positions[:, 1])
        np.testing.assert_allclose(matrix[2], -positions[:, 0])


def test_terminate_callback_can_return_our_own_stop_reason():
    vehicle = Multirotor(quad_params, initial_state=initial_state())
    controller = SE3Control(quad_params)
    env = Environment(vehicle, controller, HoverTraj())
    time, *_, exit_status, _camera = simulate(
        env.world,
        vehicle.initial_state,
        vehicle,
        controller,
        env.trajectory,
        env.wind_profile,
        env.imu,
        env.mocap,
        env.estimator,
        1.0,
        0.01,
        env.safety_margin,
        False,
        terminate=lambda t, state: "out of bounds" if t > 0.045 else None,
    )
    assert exit_status == "out of bounds"
    assert len(time) == 6
