import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import quaternionlib as ql


def test_identity():
    angles = ql.Converter(ql.RotationOrder.ZYX).update(np.array([0.0, 0.0, 0.0, 1.0])).angles
    assert np.allclose(angles, 0.0)


def test_scalar_last_order():
    # 90 deg about Z, as [x, y, z, w]
    q = Rotation.from_euler("Z", 90, degrees=True).as_quat()
    yaw, pitch, roll = np.degrees(ql.Converter(ql.RotationOrder.ZYX).update(q).angles)
    assert yaw == pytest.approx(90)
    assert pitch == pytest.approx(0, abs=1e-9)
    assert roll == pytest.approx(0, abs=1e-9)


def test_unnormalized_input_is_normalized():
    q = 3.0 * Rotation.from_euler("ZYX", [10, 20, 30], degrees=True).as_quat()
    angles = np.degrees(ql.Converter(ql.RotationOrder.ZYX).update(q).angles)
    assert np.allclose(angles, [10, 20, 30])


@pytest.mark.parametrize("coeffs", [
    [np.nan, 0, 0, 1],
    [np.inf, 0, 0, 1],
    [0, 0, 0, 0],
    [0, 0, 1],          # wrong length
    [[0, 0, 0, 1]],     # wrong shape
])
def test_bad_quaternion_raises(coeffs):
    with pytest.raises(ValueError):
        ql.Converter(ql.RotationOrder.ZYX).update(np.array(coeffs, dtype=float))


@pytest.mark.parametrize("dt", [-0.1, np.nan, np.inf])
def test_bad_dt_raises(dt):
    with pytest.raises(ValueError):
        ql.Converter(ql.RotationOrder.ZYX).update(np.array([0, 0, 0, 1.0]), dt)


@pytest.mark.parametrize("size", [0, 1])
def test_history_size_below_two_raises(size):
    with pytest.raises(ValueError):
        ql.Converter(ql.RotationOrder.ZYX, size)


def test_reset_forgets_unwrapping():
    conv = ql.Converter(ql.RotationOrder.ZYX)
    for yaw in range(0, 400, 10):  # unwraps past 360
        out = conv.update(Rotation.from_euler("ZYX", [yaw, 0, 0], degrees=True).as_quat())
    assert np.degrees(out.angles[0]) == pytest.approx(390)
    conv.reset()
    out = conv.update(Rotation.from_euler("ZYX", [390, 0, 0], degrees=True).as_quat())
    assert np.degrees(out.angles[0]) == pytest.approx(30)
