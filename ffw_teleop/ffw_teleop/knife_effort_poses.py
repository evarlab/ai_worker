"""Move the right arm through grasp-library poses (slowly, cart clearance checked) and record
/joint_states for knife_effort_calibration.py fit. Run with nothing in front of the robot.

  /usr/bin/python3 -m ffw_teleop.knife_effort_poses -o arm_effort.npz [--poses 10]
"""
import argparse
import os
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ffw_teleop.knife_effort_calibration import ARM, Collector
from ffw_teleop.knife_kinematics import UrdfFK, path_clearance


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("-o", "--output", default="arm_effort.npz")
  ap.add_argument("--poses", type=int, default=10)
  ap.add_argument("--hold", type=float, default=2.0)
  ap.add_argument("--speed", type=float, default=0.1)
  ap.add_argument("--min-clearance", type=float, default=0.10)
  ap.add_argument("--library", default=os.path.expanduser(
    "~/ffw_sharpa_sim/src/ffw_sharpa_rl/knife_grasp_library.npz"))
  ap.add_argument("--urdf", default=os.path.expanduser("~/.cache/ai_worker/vr_preview/robot.urdf"))
  args = ap.parse_args()
  lib = np.load(args.library)["arm_q"]
  # spread: farthest-point sampling over the library, starting from the median pose
  med = np.median(lib, 0)
  idx = [int(np.argmin(np.abs(lib - med).sum(1)))]
  while len(idx) < args.poses:
    d = np.min(np.stack([np.abs(lib - lib[i]).sum(1) for i in idx]), 0)
    idx.append(int(np.argmax(d)))
  poses = [lib[i] for i in idx[:6]]
  # more gravity variation: blends towards the teleop reference pose and joint 2 / 4 offsets
  import json
  ref_file = os.path.join(os.path.dirname(__file__), "..", "config", "teleop_start_pose.json")
  ref = json.load(open(ref_file))["arm_positions"]
  q_ref = np.array([ref[j] for j in ARM])
  start = lib[idx[0]]
  for s_ in (0.66, 0.33, 0.0):
    poses.append(start + s_ * (q_ref - start))
  for j, dq in ((1, 0.25), (1, -0.25), (3, 0.3), (3, -0.3)):
    p = start.copy()
    p[j] += dq
    poses.append(p)
  poses.append(start)  # end at the start pose
  rclpy.init()
  node = Node("knife_effort_poses")
  fk = UrdfFK(args.urdf)
  col = Collector()
  last = {}
  recording = [False]

  def on_js(m):
    last["q"] = dict(zip(m.name, m.position))
    if recording[0]:
      col.add(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.name, m.position, m.velocity, m.effort)

  node.create_subscription(JointState, "/joint_states", on_js, 50)
  client = ActionClient(node, FollowJointTrajectory, "/arm_r_controller/follow_joint_trajectory")
  assert client.wait_for_server(timeout_sec=5), "arm_r_controller action not available"
  while "q" not in last:
    rclpy.spin_once(node, timeout_sec=0.1)
  try:
    for n, pose in enumerate(poses):
      k = n
      q0 = last["q"]
      target = dict(zip(ARM, pose))
      d, where = path_clearance(fk, q0, dict(q0, **target))
      if d < args.min_clearance:
        print(f"pose {n} skipped: cart clearance {d:.3f} at {where}")
        continue
      dmax = max(abs(q0[j] - target[j]) for j in ARM)
      T = max(3.0, dmax / args.speed)
      ns = int(T * 1e9)
      goal = FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
        positions=[float(v) for v in pose], velocities=[0.0] * 7,
        time_from_start=Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000))]))
      f = client.send_goal_async(goal)
      rclpy.spin_until_future_complete(node, f)
      h = f.result()
      if not h.accepted:
        print("goal rejected; stopping")
        break
      r = h.get_result_async()
      rclpy.spin_until_future_complete(node, r, timeout_sec=T + 10)
      t_end = time.time() + 0.7
      while time.time() < t_end:  # settle
        rclpy.spin_once(node, timeout_sec=0.05)
      recording[0] = True
      t_end = time.time() + args.hold
      while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.02)
      recording[0] = False
      print(f"pose {n + 1}/{len(poses)}: moved {dmax:.2f} rad in {T:.1f} s, clearance {d:.2f} m", flush=True)
  finally:
    col.save(args.output)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
  main()
