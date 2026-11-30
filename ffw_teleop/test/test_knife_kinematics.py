import math
from pathlib import Path

import numpy as np
import pytest

from ffw_teleop.knife_kinematics import (R_to_quat_wxyz, T_inv, T_of, UrdfFK, axis_angle_R,
                                         quat_wxyz_to_R, rpy_R)

URDF = """<robot name="t">
  <link name="base_link"/><link name="a"/><link name="b"/><link name="c"/>
  <joint name="lift" type="prismatic"><parent link="base_link"/><child link="a"/>
    <origin xyz="0.1 0 1.0" rpy="0 0 0"/><axis xyz="0 0 1"/></joint>
  <joint name="j1" type="revolute"><parent link="a"/><child link="b"/>
    <origin xyz="0 -0.1 0" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
  <joint name="mount" type="fixed"><parent link="b"/><child link="c"/>
    <origin xyz="0 0 -0.2" rpy="3.141592653589793 0 0"/></joint>
</robot>"""


def test_quaternion_round_trip():
  rng = np.random.default_rng(0)
  for _ in range(50):
    q = rng.standard_normal(4)
    q /= np.linalg.norm(q)
    q = q if q[0] >= 0 else -q
    assert np.allclose(R_to_quat_wxyz(quat_wxyz_to_R(q)), q, atol=1e-9)


def test_rpy_is_fixed_axis_xyz():
  r, p, y = 0.3, -0.2, 1.1
  expect = axis_angle_R([0, 0, 1], y) @ axis_angle_R([0, 1, 0], p) @ axis_angle_R([1, 0, 0], r)
  assert np.allclose(rpy_R(r, p, y), expect)


def test_urdf_fk_chain():
  fk = UrdfFK(URDF)
  assert fk.movable == ["lift", "j1"]
  T = fk.fk("c", {"lift": -0.2, "j1": math.pi / 2})
  # j1 rotates +90 deg about y: the -0.2 z offset of the mount turns into -0.2 x
  assert np.allclose(T[:3, 3], [0.1 - 0.2, -0.1, 0.8], atol=1e-12)
  assert np.allclose(T @ T_inv(T), np.eye(4))
  assert np.allclose(T_of([1, 2, 3], np.eye(3))[:3, 3], [1, 2, 3])


LIVE = Path.home() / ".cache/ai_worker/vr_preview/robot.urdf"


@pytest.mark.skipif(not LIVE.exists(), reason="live robot URDF not cached")
def test_live_urdf_right_hand_mount():
  """The A v2 adapter puts right_hand_C_MC 0.1181 m below arm_r_link7 (the runner's patch)."""
  fk = UrdfFK(str(LIVE))
  q = {f"arm_r_joint{i}": 0.3 * i for i in range(1, 8)}
  T7, Th = fk.fk("arm_r_link7", q), fk.fk("right_hand_C_MC", q)
  rel = T_inv(T7) @ Th
  assert np.allclose(rel[:3, 3], [0, 0, -0.1181], atol=1e-4)
  assert np.allclose(fk.fk("arm_base_link", {})[:3, 3], [-0.0199, 0, 1.4316], atol=1e-4)
