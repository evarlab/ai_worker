"""Run the exported knife policy in CPU MuJoCo (sim2sim world of ffw_sharpa_sim) in real time and
stream every policy step over UDP for the ROS/RViz bridge (knife_rviz_bridge.py).

Runs in the mjlab venv (mujoco + torch, Python 3.13 -- no rclpy there):

  ~/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python -m ffw_teleop.knife_sim_stream \
      --export ~/ffw_sharpa_sim/deploy/knife_slice_student [--rate 0.5] [--food carrot] [--thick 15]

Nothing here talks to the robot. The scene geometry (knife blade mesh etc.) is written once to
--scene-json; the per-step frames go to 127.0.0.1:--port as JSON.
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path

import numpy as np


def _import_sim(sim_repo: Path):
  sys.path.insert(0, str(sim_repo / "src"))
  sys.path.insert(0, str(sim_repo / "scripts"))
  import mujoco  # noqa: F401
  import sim2sim_knife as S
  from ffw_sharpa_deploy.knife_controller import Kinematics, KnifeController, quat_wxyz
  return S, Kinematics, KnifeController, quat_wxyz


def scene_geometry(m, knife_body):
  """Knife geoms in the knife body frame (primitives + the blade mesh as triangles)."""
  import mujoco
  out = []
  for g in range(m.ngeom):
    if m.geom_bodyid[g] != knife_body or m.geom_group[g] > 1:
      continue
    item = {"name": m.geom(g).name, "type": int(m.geom_type[g]), "size": m.geom_size[g].tolist(),
            "pos": m.geom_pos[g].tolist(), "quat": m.geom_quat[g].tolist(), "rgba": m.geom_rgba[g].tolist()}
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
      mid = m.geom_dataid[g]
      va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
      fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
      item["vert"] = m.mesh_vert[va:va + vn].round(5).tolist()
      item["face"] = m.mesh_face[fa:fa + fn].tolist()
    out.append(item)
  return out


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--sim-repo", default=str(Path.home() / "ffw_sharpa_sim"))
  ap.add_argument("--export", default=str(Path.home() / "ffw_sharpa_sim/deploy/knife_slice_student"))
  ap.add_argument("--port", type=int, default=47611)
  ap.add_argument("--scene-json", default=str(Path.home() / ".cache/ai_worker/knife_sim/scene.json"))
  ap.add_argument("--rate", type=float, default=1.0, help="playback speed (0.5 = half speed)")
  ap.add_argument("--episodes", type=int, default=0, help="0 = forever")
  ap.add_argument("--food", default=None)
  ap.add_argument("--thick", type=float, default=None, help="slice command [mm] (default random 5-30)")
  ap.add_argument("--noise", type=int, default=1)
  ap.add_argument("--ik-delay", type=int, default=3)
  ap.add_argument("--finger-strength", type=float, default=0.6)
  ap.add_argument("--depth", default="estimate", choices=["estimate", "kerf"])
  ap.add_argument("--pause", type=float, default=1.5, help="seconds to hold the final frame")
  ap.add_argument("--seed", type=int, default=0)
  ap.add_argument("--handle-scale", type=float, default=1.0, help="handle_rand exports: 0 = nominal handle")
  args = ap.parse_args()

  S, Kinematics, KnifeController, quat_wxyz = _import_sim(Path(args.sim_repo).expanduser())
  import mujoco
  from scipy.spatial.transform import Rotation as R

  w = S.World(args.export, args, args.seed)
  kin = Kinematics(w.m, w.meta["arm_joints"], w.meta["hand_body"], prefix="hand/")
  ctrl = KnifeController(args.export, kin, rng=np.random.default_rng(args.seed + 1),
                         sensor_noise=bool(args.noise), sensor_delay=bool(args.noise),
                         ik_delay_steps=args.ik_delay, depth_source=args.depth)
  m, d, meta = w.m, w.d, w.meta
  P = w.P
  robot_joints = [(m.joint(j).name[len(P):], m.jnt_qposadr[j]) for j in range(m.njnt)
                  if m.joint(j).name.startswith(P) and m.jnt_type[j] in (2, 3)]
  scene = {"knife": scene_geometry(m, w.knife_b), "hand_body": meta["hand_body"],
           "edge": meta["knife"]["edge"], "export": str(args.export), "kind": meta["kind"]}
  sp = Path(args.scene_json)
  sp.parent.mkdir(parents=True, exist_ok=True)
  sp.write_text(json.dumps(scene))
  sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  addr = ("127.0.0.1", args.port)
  dt, dec = meta["dt_physics"], meta["decimation"]
  period = dt * dec / max(args.rate, 1e-3)
  T = int(meta["episode_length_s"] / (dt * dec))
  print(f"policy {meta['kind']} ({args.export}); streaming to udp://{addr[0]}:{addr[1]}, scene {sp}", flush=True)

  def pose(p, Rm):
    return {"p": np.asarray(p).tolist(), "q": quat_wxyz(Rm).tolist()}

  def send(ep, k, status, extra):
    hp, hR = w.hand_pose()
    kp, kR = w.knife_pose()
    frame = {
      "type": "frame", "episode": ep, "step": k, "t": round(w.t, 3), "status": status,
      "joints": {n: float(d.qpos[a]) for n, a in robot_joints},
      "hand_mj": pose(hp, hR), "knife": pose(kp, kR),
      "food": {"c": w.food_c.tolist(), "h": w.food_h.tolist(), "yaw": w.food_yaw, "round": bool(w.round),
               "rgb": np.clip(w.mat["rgb"], 0, 1).tolist(), "name": w.food_name},
      "board_z": float(w.food_c[2] - w.food_h[2]),
      "cut": {"fraction": w.cut_fraction().tolist(), "kerf_y": w.kerf_y, "in_food": bool(w.in_food),
              "slice_s": w.slice_s},
      "thick_cmd_mm": w.thick_cmd * 1000, **extra,
    }
    sock.sendto(json.dumps(frame).encode(), addr)

  ep = 0
  while args.episodes <= 0 or ep < args.episodes:
    ep += 1
    w.reset(only=args.food, thick=args.thick)
    meas = w.measure()
    ctrl.reset(meas, w.H_p, w.H_q, w.posture, w.food_c, w.food_h, w.food_yaw, w.thick_cmd, w.slice_s,
               finger_limits=(w.f_lo, w.f_hi))
    mass = m.body_mass[w.knife_b]
    res, thick_at, board = "running", None, 0.0
    hold = meta["cut"].get("hold_time", 0.0)
    lag = meta["wrist"].get("cmd_delay_s")  # robot-side arm latency the export was trained with
    nlag = 0 if not lag else int(round(w.rng.uniform(*lag) / dt))
    qbuf = [d.ctrl[w.arm_a].copy()] * nlag
    t_next = time.monotonic()
    for k in range(T):
      meas = w.measure()
      meas["priv"] = w.privileged(board)
      if meta["kind"] == "student":
        meas["food_cam"] = (w.food_c + w.food_bias + 0.003 * w.rng.standard_normal(3),
                            w.food_h + 0.003 * w.rng.uniform(-1, 1, 3))
      a, _ = ctrl.policy_step(meas)
      hand_target = None
      for s in range(dec):
        if s:
          mujoco.mj_forward(m, d)
          meas = w.measure()
        q_arm_t, q_f_t = ctrl.fast_tick(meas)
        hand_target = ctrl.hbuf[-1]
        if nlag:
          qbuf.append(q_arm_t)
          q_arm_t = qbuf.pop(0)
        d.ctrl[w.arm_a] = q_arm_t
        if w.t <= hold and getattr(w, "grip_q0", None) is not None:  # grasp phase (handle v3)
          kk = min(1.0, w.t / (0.6 * hold))
          d.ctrl[w.f_a] = w.grip_q0 + kk * (w.grip_q1 - w.grip_q0)
        if w.t <= hold:
          qa_ = m.jnt_qposadr[w.knife_j]
          d.qpos[qa_:qa_ + 3], d.qpos[qa_ + 3:qa_ + 7] = w.kp0, w.kq0
          d.qvel[m.jnt_dofadr[w.knife_j]:m.jnt_dofadr[w.knife_j] + 6] = 0
        d.ctrl[w.f_a] = q_f_t
        F, Tq = w.cut_force()
        wgt = 0.0 if w.t <= hold else max(0.0, 1 - (w.t - hold) / 0.2)
        d.xfrc_applied[w.knife_b, :3] = F + wgt * mass * np.array([0, 0, 9.81])
        d.xfrc_applied[w.knife_b, 3:] = Tq
        mujoco.mj_step(m, d)
        w.t += dt
      mujoco.mj_forward(m, d)
      board = float(np.linalg.norm(w.sens(w.s_board)))
      if not w.ref_set and w.t > hold + 0.1:
        w.ref_p, w.ref_R = w._knife_in_hand_raw()
        w.ref_set = True
      if w.in_food:
        thick_at = w.thickness()
      if w.cut_fraction().min() > 0.97:
        res = "through"
      elif w.ref_set:
        dp, dr = w.knife_in_hand()
        if np.linalg.norm(dr) > 0.5 or np.linalg.norm(dp) > 0.04:
          res = "lost"
      extra = {"action": np.round(a, 3).tolist(), "hand_target": pose(*hand_target),
               "board_force": board, "cut_force": float(np.linalg.norm(w.force)),
               "depth_est": float(ctrl.depth_max), "z_cmd": float(ctrl.z_cmd),
               "thick_mm": (thick_at * 1000 if thick_at is not None else None)}
      send(ep, k, res, extra)
      t_next += period
      time.sleep(max(0.0, t_next - time.monotonic()))
      if res != "running":
        break
    if res == "running":
      res = "timeout"
    err = f"{(thick_at - w.thick_cmd) * 1000:+.1f} mm" if thick_at is not None else "n/a"
    print(f"ep {ep}: {w.food_name:9s} cmd {w.thick_cmd * 1000:4.1f} mm -> {res:8s} t={w.t:4.2f} s "
          f"slice err {err}", flush=True)
    for _ in range(int(args.pause / 0.1)):
      send(ep, k, res, extra)
      time.sleep(0.1)


if __name__ == "__main__":
  main()
