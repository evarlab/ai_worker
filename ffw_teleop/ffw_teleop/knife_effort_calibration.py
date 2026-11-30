"""Arm effort -> joint torque calibration for the knife policy's arm torque observation.

The policy was trained with the MuJoCo position-servo force [Nm] of arm_r_joint1..7; the real
/joint_states effort comes from the Dynamixel driver in its own unit. This tool fits, per joint,
  tau_gravity(q) ~= scale * effort + offset
on quasi-static samples, tau_gravity from the training MJCF patched to the live URDF (the same
model as knife_policy_runner.py). It only listens: nothing is commanded.

  # 1) collect (system Python, rclpy): hold or teleoperate the right arm through 10+ different
  #    poses, pausing ~1 s in each (no knife, no contact)
  /usr/bin/python3 -m ffw_teleop.knife_effort_calibration record --seconds 120 -o arm_effort.npz
  #    or from a recorded rosbag (record_rosbag.sh session directory)
  /usr/bin/python3 -m ffw_teleop.knife_effort_calibration bag SESSION_DIR -o arm_effort.npz
  # 2) fit (mjlab venv) and write ~/.config/ai_worker/knife_policy.json {"arm_effort": ...}
  $VENV -m ffw_teleop.knife_effort_calibration fit arm_effort.npz [--write]
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ARM = [f"arm_r_joint{i}" for i in range(1, 8)]
FINGERS = ["right_thumb_CMC_FE", "right_thumb_CMC_AA", "right_thumb_MCP_FE", "right_thumb_MCP_AA",
           "right_thumb_IP", "right_index_MCP_FE", "right_index_MCP_AA", "right_index_PIP", "right_index_DIP",
           "right_middle_MCP_FE", "right_middle_MCP_AA", "right_middle_PIP", "right_middle_DIP",
           "right_ring_MCP_FE", "right_ring_MCP_AA", "right_ring_PIP", "right_ring_DIP", "right_pinky_CMC",
           "right_pinky_MCP_FE", "right_pinky_MCP_AA", "right_pinky_PIP", "right_pinky_DIP"]
NAMES = ARM + FINGERS + ["lift_joint"]


class Collector:
  def __init__(self):
    self.t, self.q, self.dq, self.eff = [], [], [], []

  def add(self, t, names, pos, vel, eff):
    idx = {n: i for i, n in enumerate(names)}
    if not all(n in idx for n in ARM):
      return
    get = lambda arr, n: float(arr[idx[n]]) if n in idx and idx[n] < len(arr) else np.nan
    self.t.append(t)
    self.q.append([get(pos, n) for n in NAMES])
    self.dq.append([get(vel, n) for n in NAMES])
    self.eff.append([get(eff, n) for n in NAMES])

  def save(self, path):
    np.savez_compressed(path, t=np.array(self.t), q=np.array(self.q), dq=np.array(self.dq),
                        eff=np.array(self.eff), names=np.array(NAMES))
    print(f"saved {len(self.t)} samples to {path}")


def record(args):
  import rclpy
  from rclpy.node import Node
  from sensor_msgs.msg import JointState
  rclpy.init()
  node = Node("knife_effort_recorder")
  col = Collector()
  node.create_subscription(JointState, "/joint_states", lambda m: col.add(
    m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.name, m.position, m.velocity, m.effort), 50)
  end = time.monotonic() + args.seconds
  print(f"listening to /joint_states for {args.seconds:.0f} s (nothing is commanded)")
  try:
    while time.monotonic() < end and rclpy.ok():
      rclpy.spin_once(node, timeout_sec=0.1)
  except KeyboardInterrupt:
    pass
  col.save(args.output)
  node.destroy_node()
  rclpy.try_shutdown()


def from_bag(args):
  import rosbag2_py
  from rclpy.serialization import deserialize_message
  from sensor_msgs.msg import JointState
  reader = rosbag2_py.SequentialReader()
  reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id=""),
              rosbag2_py.ConverterOptions("", ""))
  reader.set_filter(rosbag2_py.StorageFilter(topics=["/joint_states"]))
  col = Collector()
  while reader.has_next():
    _, data, t = reader.read_next()
    m = deserialize_message(data, JointState)
    col.add(t * 1e-9, m.name, m.position, m.velocity, m.effort)
  col.save(args.output)


def fit(args):
  sys.path.insert(0, str(Path(args.sim_repo).expanduser() / "src"))
  import mujoco
  from ffw_teleop.knife_policy_runner import BASE_Z, patched_model  # noqa: F401
  z = np.load(args.data)
  names = [str(n) for n in z["names"]]
  q, dq, eff = z["q"], z["dq"], z["eff"]
  ia = [names.index(n) for n in ARM]
  static = np.all(np.abs(dq[:, ia]) < args.max_speed, axis=1) & np.all(np.isfinite(eff[:, ia]), axis=1)
  print(f"{len(q)} samples, {static.sum()} quasi-static (|dq| < {args.max_speed} rad/s)")
  if static.sum() < 50:
    raise SystemExit("too few static samples: pause in each pose")
  m = patched_model(Path(args.export).expanduser() / "scene.mjb")
  d = mujoco.MjData(m)
  adr = {n: m.jnt_qposadr[m.joint("hand/" + n).id] for n in names}
  vadr = [m.jnt_dofadr[m.joint("hand/" + n).id] for n in ARM]
  tau_g = []
  for row in q[static]:
    d.qpos[:] = m.qpos0
    for n, v in zip(names, row):
      if np.isfinite(v):
        d.qpos[adr[n]] = v
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    bias = np.zeros(m.nv)
    mujoco.mj_rne(m, d, 0, bias)
    tau_g.append(bias[vadr])
  tau_g = np.array(tau_g)
  e = eff[static][:, ia]
  # distinct poses: how much each joint actually varied
  scale, offset, report = np.zeros(7), np.zeros(7), []
  for j, n in enumerate(ARM):
    A = np.stack([e[:, j], np.ones(len(e))], 1)
    (s, b), *_ = np.linalg.lstsq(A, tau_g[:, j], rcond=None)
    pred = A @ [s, b]
    ss = np.sum((tau_g[:, j] - tau_g[:, j].mean()) ** 2)
    r2 = 1 - np.sum((tau_g[:, j] - pred) ** 2) / ss if ss > 1e-9 else float("nan")
    scale[j], offset[j] = s, b
    report.append((n, s, b, r2, np.ptp(tau_g[:, j]), np.sqrt(np.mean((tau_g[:, j] - pred) ** 2))))
  print(f"{'joint':14s} {'scale':>9s} {'offset':>8s} {'R2':>6s} {'tau_g range':>11s} {'rmse Nm':>8s}")
  for n, s, b, r2, rng, rmse in report:
    flag = "  <- weak: move this joint more" if not (r2 > 0.8) or rng < 2.0 else ""
    print(f"{n:14s} {s:9.4f} {b:8.3f} {r2:6.2f} {rng:11.2f} {rmse:8.3f}{flag}")
  if args.write:
    path = Path(args.calibration).expanduser()
    cal = json.loads(path.read_text()) if path.exists() else {}
    cal["arm_effort"] = {"joints": ARM, "scale": scale.tolist(), "offset": offset.tolist(),
                         "r2": [r[3] for r in report], "source": str(args.data),
                         "date": time.strftime("%Y-%m-%d %H:%M")}
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(cal, indent=2))
    print(f"wrote {path}")


def main():
  ap = argparse.ArgumentParser()
  sub = ap.add_subparsers(dest="cmd", required=True)
  r = sub.add_parser("record")
  r.add_argument("--seconds", type=float, default=120)
  r.add_argument("-o", "--output", default="arm_effort.npz")
  b = sub.add_parser("bag")
  b.add_argument("bag")
  b.add_argument("-o", "--output", default="arm_effort.npz")
  f = sub.add_parser("fit")
  f.add_argument("data")
  f.add_argument("--sim-repo", default=str(Path.home() / "ffw_sharpa_sim"))
  f.add_argument("--export", default=str(Path.home() / "ffw_sharpa_sim/deploy/knife_slice_student"))
  f.add_argument("--max-speed", type=float, default=0.02)
  f.add_argument("--calibration", default=str(Path.home() / ".config/ai_worker/knife_policy.json"))
  f.add_argument("--write", action="store_true")
  args = ap.parse_args()
  {"record": record, "bag": from_bag, "fit": fit}[args.cmd](args)


if __name__ == "__main__":
  main()
