"""Loopback test of knife_policy_runner.py: the sim2sim MuJoCo world plays the robot.

It talks to a running runner (started with --no-patch, since this plant uses the training
kinematics) through the same UDP protocol as the ROS node: measurements at --rate Hz (joint
pos / vel / effort, fingertip tactile in the fingertip frame, a biased food estimate in
base_link), targets applied as position commands after --latency-ms. Runs faster than real time
(the runner uses the packet clock).

  python -m ffw_teleop.knife_policy_runner --no-patch --viz-port 0 &
  python -m ffw_teleop.knife_runner_loopback --episodes 20 [--no-tactile] [--rate 100]
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
from pathlib import Path

import numpy as np


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--sim-repo", default=str(Path.home() / "ffw_sharpa_sim"))
  ap.add_argument("--export", default=str(Path.home() / "ffw_sharpa_sim/deploy/knife_slice_student"))
  ap.add_argument("--port", type=int, default=47620)
  ap.add_argument("--episodes", type=int, default=10)
  ap.add_argument("--rate", type=float, default=100.0, help="measurement / command rate [Hz]")
  ap.add_argument("--latency-ms", type=float, default=10.0, help="arm command latency [ms]")
  ap.add_argument("--finger-latency-ms", type=float, default=10.0,
                  help="finger command latency [ms] (the Sharpa hand has no arm-like lag; training: none)")
  ap.add_argument("--arm-lag-tau", type=float, default=0.0,
                  help="first-order lag of the arm targets [s] (real robot: ~0.3 s + 0.1 s latency ~ 0.4 s)")
  ap.add_argument("--no-tactile", action="store_true")
  ap.add_argument("--no-skin", action="store_true", help="fingertip tactile only, phalanx / palm skin zero")
  ap.add_argument("--zero-effort", action="store_true", help="send zero arm effort")
  ap.add_argument("--food", default=None)
  ap.add_argument("--thick", type=float, default=None)
  ap.add_argument("--finger-strength", type=float, default=0.6)
  ap.add_argument("--seed", type=int, default=0)
  ap.add_argument("--handle-scale", type=float, default=1.0,
                  help="handle_rand exports: spread of the random handles (0 = nominal = the mock knife)")
  ap.add_argument("--true-entry", action="store_true",
                  help="give the runner the grasp-library entry the sim started from (exact in-hand pose)")
  args = ap.parse_args()
  sim_repo = Path(args.sim_repo).expanduser()
  sys.path.insert(0, str(sim_repo / "src"))
  sys.path.insert(0, str(sim_repo / "scripts"))
  import mujoco
  import sim2sim_knife as S

  w = S.World(args.export, args, args.seed)
  m, d, meta = w.m, w.d, w.meta
  P = w.P
  names = [*meta["arm_joints"], *meta["finger_joints"], "lift_joint", "head_joint1", "head_joint2"]
  jid = {n: m.joint(P + n).id for n in names}
  act_of = {int(m.actuator_trnid[i, 0]): i for i in range(m.nu)}
  sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  sock.settimeout(2.0)
  addr = ("127.0.0.1", args.port)
  dt = meta["dt_physics"]
  sub = max(1, int(round(1.0 / (args.rate * dt))))
  lat = int(round(args.latency_ms / 1000 / dt))
  flat = int(round(args.finger_latency_ms / 1000 / dt))
  results = []
  clock = 0.0

  def packet(t):
    joints = {}
    for n, j in jid.items():
      a = act_of.get(j)
      eff = float(d.actuator_force[a]) if a is not None else 0.0
      if args.zero_effort and n.startswith("arm_"):
        eff = 0.0
      joints[n] = [float(d.qpos[m.jnt_qposadr[j]]), float(d.qvel[m.jnt_dofadr[j]]), eff]
    fc = w.food_c + w.food_bias + 0.003 * w.rng.standard_normal(3)
    fh = w.food_h + 0.003 * w.rng.uniform(-1, 1, 3)
    food = {"c": (fc - np.array([0, 0, 0.15])).tolist(), "h": fh.tolist(), "yaw": w.food_yaw}
    tac = None
    if not args.no_tactile:
      f_loc, p_loc = [], []
      for i, b in enumerate(w.tip_b):
        Rb, pb = d.xmat[b].reshape(3, 3), d.xpos[b]
        f_loc.append((Rb.T @ w.sens(w.s_tip_f[i])).tolist())
        p_loc.append((Rb.T @ (w.sens(w.s_tip_p[i]) - pb)).tolist())
      tac = {"tip_force": f_loc, "tip_pos": p_loc,
             "skin": [0.0 if args.no_skin else float(np.linalg.norm(w.sens(s))) for s in w.s_skin]}
    msg = {"type": "meas", "t": t, "joints": joints, "food": food, "tactile": tac}
    if w.dcam is not None and depth_due[0]:  # depth student: noisy sim frames, as training (every 2 policy steps)
      import base64
      mujoco.mj_forward(m, d)
      w.dcam.render(d)
      msg["depth"] = {g: {"shape": list(z.shape), "mm": base64.b64encode(
        np.clip(z * 1000.0, 0, 65535).astype(np.uint16).tobytes()).decode()}
        for g, z in w.dcam.observe(noise=True).items()}
      depth_due[0] = False
    return msg

  depth_due = [True]

  def rpc(msg):
    sock.sendto(json.dumps(msg).encode(), addr)
    while True:
      r = json.loads(sock.recvfrom(65535)[0].decode())
      if r.get("type") == ("reply" if msg["type"] == "cmd" else "targets"):
        return r

  for ep in range(args.episodes):
    w.reset(only=args.food, thick=args.thick)
    if w.dcam is not None:
      depth_due[0] = True
    mass = m.body_mass[w.knife_b]
    rpc(packet(clock))
    rep = rpc({"type": "cmd", "cmd": "prepare"})
    start = {"type": "cmd", "cmd": "start", "thick_mm": w.thick_cmd * 1000}
    if args.true_entry:
      q_arm = np.array([d.qpos[m.jnt_qposadr[jid[n]]] for n in meta["arm_joints"]])
      start["entry"] = int(np.argmin(np.abs(w.lib["arm_q"] - q_arm).sum(1)))
    st = rpc(start)
    if not st["ok"]:
      print("start failed:", st)
      return
    pending, fpending = [], []  # (apply_tick, arm, fingers): arm and finger latencies differ
    arm_goal = d.ctrl[w.arm_a].copy()
    arm_filt = arm_goal.copy()
    res, thick_at, k_tick = "timeout", None, 0
    n_ticks = int(meta["episode_length_s"] / dt)
    status = ""
    while k_tick < n_ticks:
      if k_tick % 20 == 0:  # 40 ms of sim time
        depth_due[0] = True
      if k_tick % sub == 0:
        out = rpc(packet(clock))
        status = out.get("status", "")
        if "arm" in out:
          pending.append((k_tick + lat, out["arm"], None))
          fpending.append((k_tick + flat, None, out["fingers"]))
        elif not out.get("running"):
          res = status
          break
      while pending and pending[0][0] <= k_tick:
        arm_goal = np.array(pending.pop(0)[1])
      while fpending and fpending[0][0] <= k_tick:
        d.ctrl[w.f_a] = fpending.pop(0)[2]
      if args.arm_lag_tau > 0:
        arm_filt += min(1.0, dt / args.arm_lag_tau) * (arm_goal - arm_filt)
      else:
        arm_filt = arm_goal
      d.ctrl[w.arm_a] = arm_filt
      hold = meta["cut"].get("hold_time", 0.0)
      if w.t <= hold:  # grasp phase (handle v3): knife pinned at its start pose while the fingers close
        qa_ = m.jnt_qposadr[w.knife_j]
        d.qpos[qa_:qa_ + 3], d.qpos[qa_ + 3:qa_ + 7] = w.kp0, w.kq0
        d.qvel[m.jnt_dofadr[w.knife_j]:m.jnt_dofadr[w.knife_j] + 6] = 0
      F, Tq = w.cut_force()
      wgt = 0.0 if w.t <= hold else max(0.0, 1 - (w.t - hold) / 0.2)
      d.xfrc_applied[w.knife_b, :3] = F + wgt * mass * np.array([0, 0, 9.81])
      d.xfrc_applied[w.knife_b, 3:] = Tq
      mujoco.mj_step(m, d)
      w.t += dt
      clock += dt
      k_tick += 1
      if k_tick % 10 == 0:
        mujoco.mj_forward(m, d)
        if not w.ref_set and w.t > meta["cut"].get("hold_time", 0.0) + 0.1:
          w.ref_p, w.ref_R = w._knife_in_hand_raw()
          w.ref_set = True
        if w.in_food:
          thick_at = w.thickness()
        if w.cut_fraction().min() > 0.97:
          res = "through"
          break
        if w.ref_set:
          dp, dr = w.knife_in_hand()
          if np.linalg.norm(dr) > 0.5 or np.linalg.norm(dp) > 0.04:
            res = "lost"
            break
    rpc({"type": "cmd", "cmd": "stop"})
    err = (thick_at - w.thick_cmd) * 1000 if thick_at is not None else float("nan")
    results.append({"food": w.food_name, "res": res, "err": err, "t": w.t,
                    "xy_err": rep.get("food_xy_err_mm"), "warn": rep.get("warnings")})
    print(f"ep {ep + 1:3d} {w.food_name:9s} cmd {w.thick_cmd * 1000:4.1f} mm -> {res:30s} t={w.t:4.2f} "
          f"err {err:+5.1f} mm  (entry {rep.get('entry')}, food xy {rep.get('food_xy_err_mm', 0):.0f} mm)",
          flush=True)
    clock += 1.0
  ok = [r for r in results if r["res"] == "through"]
  e = np.abs([r["err"] for r in ok]) if ok else np.array([np.nan])
  print(f"\n{len(results)} episodes: through {100 * len(ok) / len(results):.0f}%  "
        f"lost {100 * np.mean([r['res'] == 'lost' for r in results]):.0f}%  "
        f"|err| mean {np.nanmean(e):.2f} mm p90 {np.nanquantile(e, 0.9):.2f} mm  "
        f"(rate {args.rate:g} Hz, latency {args.latency_ms:g} ms, arm lag {args.arm_lag_tau:g} s, tactile {not args.no_tactile}, "
        f"skin {not (args.no_tactile or args.no_skin)})")


if __name__ == "__main__":
  main()
