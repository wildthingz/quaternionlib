"""Every output must describe the same orientation as the input (checked against SciPy)."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import quaternionlib as ql

ORDERS = ["XYX", "YZY", "ZXZ", "XZX", "YXY", "ZYZ", "XYZ", "YZX", "ZXY", "XZY", "YXZ", "ZYX"]
TAIT_BRYAN = ORDERS[6:]
PROPER = ORDERS[:6]


def orientation_error(order, q, angles):
    """1 - |<q, q'>|: 0 when the angles reproduce q (uppercase = intrinsic in SciPy)."""
    q_out = Rotation.from_euler(order, angles).as_quat()
    return 1.0 - abs(np.dot(q, q_out))


def convert(order, angles_deg, warmup=()):
    conv = ql.Converter(getattr(ql.RotationOrder, order))
    for a in warmup:
        conv.update(Rotation.from_euler(order, a, degrees=True).as_quat())
    q = Rotation.from_euler(order, angles_deg, degrees=True).as_quat()
    return q, conv.update(q).angles


@pytest.mark.parametrize("order", ORDERS)
def test_random_orientations(order):
    rng = np.random.default_rng(0)
    for angles in rng.uniform(-179, 179, size=(200, 3)):
        q, out = convert(order, angles)
        assert orientation_error(order, q, out) < 1e-10, angles


# Gimbal lock values of the middle angle, with and without history (the stateful path).
SINGULAR = [(o, b) for o in TAIT_BRYAN for b in (90, -90)] + [(o, b) for o in PROPER for b in (0, 180)]


@pytest.mark.parametrize("order,beta", SINGULAR)
@pytest.mark.parametrize("alpha,gamma", [(30, 40), (-70, 15), (0, 0), (120, -100)])
@pytest.mark.parametrize("with_history", [False, True])
def test_singularities(order, beta, alpha, gamma, with_history):
    near = beta - 2 if beta > 0 else beta + 2
    warmup = [(alpha, near, gamma), (alpha, (near + beta) / 2, gamma)] if with_history else []
    q, out = convert(order, (alpha, beta, gamma), warmup)
    assert orientation_error(order, q, out) < 1e-10
