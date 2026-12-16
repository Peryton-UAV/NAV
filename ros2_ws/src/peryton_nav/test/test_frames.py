import numpy as np
import pytest

from peryton_nav.core import frames as F


def yaw_quat_enu(deg):
    h = np.radians(deg) / 2
    return np.array([np.cos(h), 0, 0, np.sin(h)])


def test_position_enu_to_ned():
    # 1 m East, 2 m North, 3 m Up -> 2 m North, 1 m East, 3 m up (z=-3)
    assert np.allclose(F.position_enu_to_ned([1, 2, 3]), [2, 1, -3])


@pytest.mark.parametrize("enu_yaw, ned_yaw", [(90, 0), (0, 90), (180, -90), (-90, 180)])
def test_heading_conversion(enu_yaw, ned_yaw):
    # ENU yaw is measured from East counter-clockwise; NED yaw from North clockwise.
    q = F.orientation_enu_flu_to_ned_frd(yaw_quat_enu(enu_yaw))
    got = F.yaw_ned_deg(q)
    assert abs(((got - ned_yaw) + 180) % 360 - 180) < 1e-6


def test_level_attitude_stays_level():
    q = F.orientation_enu_flu_to_ned_frd(yaw_quat_enu(37))
    R = F.quat_to_rot(q)
    # body z (down) must point along world z (down)
    assert np.allclose(R[:, 2], [0, 0, 1], atol=1e-9)


def test_roll_sign():
    # +roll about the forward axis in FLU raises the left side (y up toward z), i.e. right side down.
    # In FRD, +roll is also right side down, so the roll angle keeps its sign.
    h = np.radians(10) / 2
    q_enu = np.array([np.cos(h), np.sin(h), 0, 0])  # facing East, +10 deg about forward axis (FLU)
    q_ned = F.orientation_enu_flu_to_ned_frd(q_enu)
    R = F.quat_to_rot(q_ned)
    roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
    assert abs(roll - 10) < 1e-6


def test_quat_roundtrip_random():
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q = q if q[0] >= 0 else -q
        assert np.allclose(F.rot_to_quat(F.quat_to_rot(q)), q, atol=1e-9)


def test_body_vector_flu_to_frd():
    assert np.allclose(F.vector_flu_to_frd([1, 2, 3]), [1, -2, -3])


def test_covariance_swaps_xy():
    P = np.diag([1.0, 4.0, 9.0])
    assert np.allclose(np.diag(F.cov3_rotate(P, F.R_NED_ENU)), [4.0, 1.0, 9.0])


def test_invalid_pose_rejected():
    assert not F.is_valid_pose([np.nan, 0, 0], [1, 0, 0, 0])
    assert not F.is_valid_pose([0, 0, 0], [0, 0, 0, 0])
    assert F.is_valid_pose([0, 0, 0], [1, 0, 0, 0])
