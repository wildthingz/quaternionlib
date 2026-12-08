"""Smooth physical motion in must give smooth Euler angles out, including through gimbal lock."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import quaternionlib as ql

from test_truth_table import ORDERS


def run(order, rotations, dt=1.0):
    conv = ql.Converter(getattr(ql.RotationOrder, order))
    return np.array([conv.update(q, dt).angles for q in rotations.as_quat()])


def max_step_deg(angles):
    return np.degrees(np.abs(np.diff(angles, axis=0))).max()


@pytest.mark.filterwarnings("ignore:Gimbal lock")  # expected from SciPy on this motion
def test_loop_the_loop_has_no_jumps():
    # One full loop at constant rate about a fixed axis, passing straight through both poles.
    pitch = np.linspace(0, 360, 361)
    rots = Rotation.from_euler("ZYX", np.c_[np.full(361, 10.0), pitch, np.full(361, 20.0)], degrees=True)
    out = run("ZYX", rots)
    assert max_step_deg(out) < 1.5
    # Pitch keeps climbing past 90 instead of bouncing back, so it ends one full turn later.
    assert np.degrees(out[-1, 1]) == pytest.approx(360, abs=1e-6)
    # SciPy, a stateless converter, jumps by over 150 deg in a single frame on the same motion.
    assert max_step_deg(np.unwrap(rots.as_euler("ZYX"), axis=0)) > 150


def test_pole_crossing_with_moving_yaw_and_roll():
    t = np.linspace(0, 1, 300)
    angles = np.c_[np.sin(t * 10) * 20 + 10, np.interp(t, [0, 1], [80, 100]), t * 50 + 45]
    out = run("ZYX", Rotation.from_euler("ZYX", angles, degrees=True))
    assert max_step_deg(out) < 3


def test_exact_pole_frame_balances_prediction():
    # Pitch hits exactly 90 with yaw and roll both moving; the locked frame must sit on their trend.
    n = 41
    angles = np.c_[np.linspace(0, 20, n), np.linspace(80, 100, n), np.linspace(0, 40, n)]
    out = np.degrees(run("ZYX", Rotation.from_euler("ZYX", angles, degrees=True)))
    assert np.abs(np.diff(out, axis=0)).max(axis=0) == pytest.approx([0.5, 0.5, 1.0], abs=0.05)


def test_variable_dt_is_used():
    # Same motion sampled with uneven time steps must stay smooth through the pole.
    rng = np.random.default_rng(1)
    dts = rng.uniform(0.5, 1.5, 200)
    pitch = 80 + np.cumsum(dts) * 0.1
    rots = Rotation.from_euler("ZYX", np.c_[np.full(200, 10.0), pitch, np.full(200, 20.0)], degrees=True)
    conv = ql.Converter(ql.RotationOrder.ZYX)
    out = np.array([conv.update(q, dt).angles for q, dt in zip(rots.as_quat(), dts)])
    assert max_step_deg(out) < 1


@pytest.mark.parametrize("order", ORDERS)
def test_random_smooth_trajectories(order):
    rng = np.random.default_rng(ORDERS.index(order))
    t = np.linspace(0, 1, 200)
    for _ in range(5):
        f = rng.uniform(0.5, 2.0, 3)
        a = rng.uniform(10, 120, 3)
        angles = np.c_[np.sin(t * f[0]) * a[0], np.cos(t * f[1]) * a[1], np.sin(t * f[2]) * a[2]]
        rots = Rotation.from_euler(order, angles, degrees=True)
        # Largest physical rotation between frames bounds how far any Euler angle may move,
        # with generous slack for the amplification near (not at) the singularity.
        physical = np.degrees((rots[1:] * rots[:-1].inv()).magnitude()).max()
        assert max_step_deg(run(order, rots)) < 10 * physical + 1
