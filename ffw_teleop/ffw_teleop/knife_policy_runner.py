"""Real-robot runner of the knife-cutting student policy (mjlab venv: mujoco + torch).

The ROS node (knife_policy_ros.py, system Python) sends the measured joints / tactile / food
estimate over UDP; this process builds the policy observation exactly like training
(ffw_sharpa_sim/src/ffw_sharpa_deploy/knife_controller.py), runs the policy at 50 Hz and the
primitive + IK at the measurement rate, and answers with arm / finger joint position targets.
It never talks to the robot itself: whether the targets are sent is decided by the ROS node
(shadow mode by default).

Kinematics: the training MJCF with the right-arm chain patched to the live URDF
(arm_base_link x -0.0199 instead of +0.0055, hand C_MC 0.1181 m below arm_r_link7 instead of
0.145: the A v2 adapter). After the patch MJCF world == URDF base_link + (0, 0, 0.15) for every
body of the right arm and hand, which is checked at start-up.

Protocol (JSON over UDP, one datagram each):
  ROS -> runner  {"type": "meas", "t": mono_s, "joints": {name: [pos, vel, effort]},
                  "food": {"c": [x,y,z] base_link, "h": [hx,hy,hz], "yaw": rad, "age": s} | null,
                  "tactile": {...} | null}
                 {"type": "cmd", "cmd": "prepare" | "start" | "stop", ...args}
  runner -> ROS  {"type": "targets", "running": bool, "arm": [7], "fingers": [22], "status": str,
                  "safety": str | null, "episode": int}
                 {"type": "reply", "cmd": ..., "ok": bool, "message": str, ...}
  runner -> RViz bridge (port --viz-port): the frame format of knife_sim_stream.py.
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

from ffw_teleop.knife_kinematics import R_to_quat_wxyz, UrdfFK, quat_wxyz_to_R

BASE_Z = 0.15  # MJCF world -> base_link
t_wall_now = time.monotonic
# finger_joints indices of the closing (flexion) joints: thumb MCP_FE / IP, MCP_FE / PIP / DIP of the others
FLEX = [2, 4, 5, 7, 8, 9, 11, 12, 13, 15, 16, 18, 20, 21]
ARM_BASE_X_URDF = -0.0199
HAND_MOUNT_Z_URDF = -(0.072 + 0.0171 + 0.029)


def patched_model(scene_mjb: Path, patch=True):
  import mujoco
  m = mujoco.MjModel.from_binary_path(str(scene_mjb))
  if not patch:
    return m
  m.body_pos[m.body("hand/arm_base_link").id][0] = ARM_BASE_X_URDF
  for side in ("right", "left"):
    m.body_pos[m.body(f"hand/{side}_hand_C_MC").id] = (0.0, 0.0, HAND_MOUNT_Z_URDF)
  return m


class Runner:
  def __init__(self, args):
    sim_repo = Path(args.sim_repo).expanduser()
    sys.path.insert(0, str(sim_repo / "src"))
    import mujoco
    import torch
    torch.set_num_threads(1)  # latency: one small GRU per step
    from ffw_sharpa_deploy.knife_controller import Kinematics, KnifeController
    self.mujoco = mujoco
    self.args = args
    export = Path(args.export).expanduser()
    self.meta = json.loads((export / "meta.json").read_text())
    if self.meta["kind"] != "student":
      raise SystemExit(f"{export} is a {self.meta['kind']} policy; only a student runs on the robot")
    self.depth_groups = list(self.meta["depth"]["groups"]) if "depth" in self.meta else []
    # fixed-trajectory baseline (--fixed-action): the controller's primitive with constant parameters
    self.fixed = np.array([float(v) for v in args.fixed_action.split(",")]) if args.fixed_action else None
    if self.fixed is not None:
      self.depth_groups = []  # the baseline reads no images
      print(f"FIXED-TRAJECTORY BASELINE: primitive parameters {self.fixed.tolist()} (no policy)", flush=True)
    self.depth = {}  # group -> (float32 metres [H, W], monotonic time received)
    self.m = patched_model(export / "scene.mjb", patch=not args.no_patch)
    self.kin = Kinematics(self.m, self.meta["arm_joints"], self.meta["hand_body"], prefix="hand/")
    self.ctrl = KnifeController(str(export), self.kin, sensor_noise=False, sensor_delay=True,
                                ik_delay_steps=0, depth_source="estimate")
    if self.fixed is not None and (len(self.fixed) != self.ctrl.na_cut or np.any((self.fixed < 0) | (self.fixed > 1))):
      raise SystemExit(f"--fixed-action needs {self.ctrl.na_cut} values in [0, 1]")
    if args.edge_offset:
      # the real knife's edge relative to its handle differs from the training knife (2026-12-09: handle bottom
      # to edge 2.6 cm instead of 3.4 cm -> +0.008): edge points, the rocking pivot (tip) and the blade height
      # used by the descent limit, the depth estimate and the board check
      self.ctrl.edge = self.ctrl.edge.copy()
      self.ctrl.edge[:, 2] += args.edge_offset
      self.ctrl.tip_local = np.asarray(self.ctrl.tip_local, float).copy()
      self.ctrl.tip_local[2] += args.edge_offset
      self.ctrl.blade_h -= 2 * args.edge_offset
      print(f"knife edge offset {args.edge_offset * 1000:+.1f} mm (edge z {self.ctrl.edge[0, 2]:.4f} m in the knife frame)",
            flush=True)
    # grasp library of the export (e.g. knife_grasp_library_tall.npz: blade 8-15 cm above the board)
    lib_name = self.meta.get("lib_file", "knife_grasp_library.npz")
    lib_path = export / lib_name if (export / lib_name).exists() else sim_repo / "src/ffw_sharpa_rl" / lib_name
    self.lib = dict(np.load(lib_path))
    print(f"grasp library: {lib_path}", flush=True)
    import hashlib  # identifies the library so that a plan (entry index) survives a runner restart
    self.lib_id = f"{lib_name}:{hashlib.sha1(np.ascontiguousarray(self.lib['knife_pos']).tobytes()).hexdigest()[:12]}"
    rd = np.load(export / "robot_default.npz")
    self.default = {str(n): float(v) for n, v in zip(rd["names"], rd["q"])}
    m = self.m
    self.qadr = {m.joint(j).name[5:]: int(m.jnt_qposadr[j]) for j in range(m.njnt)
                 if m.joint(j).name.startswith("hand/") and m.jnt_type[j] in (2, 3)}
    self.qpos0 = m.qpos0.copy()
    for n, v in self.default.items():
      if n in self.qadr:
        self.qpos0[self.qadr[n]] = v
    self.arm_names = self.meta["arm_joints"]
    self.f_names = self.meta["finger_joints"]
    self.f_lo = np.array([m.jnt_range[m.joint("hand/" + n).id, 0] for n in self.f_names])
    self.f_hi = np.array([m.jnt_range[m.joint("hand/" + n).id, 1] for n in self.f_names])
    self.tip_b = [m.body("hand/" + n).id for n in self.meta["tip_bodies"]]
    self.d = self.kin.d
    self.urdf = UrdfFK(str(Path(args.urdf).expanduser())) if args.urdf and Path(args.urdf).expanduser().exists() else None
    self.tactile_ok = False
    self.effort_cal = None
    cal_path = Path(args.calibration).expanduser() if args.calibration else None
    if cal_path and cal_path.exists() and not args.no_patch:
      ae = json.loads(cal_path.read_text()).get("arm_effort")
      if ae:
        self.effort_cal = (np.array(ae["scale"], float), np.array(ae["offset"], float))
        print(f"arm effort calibration from {cal_path}: scale {np.round(self.effort_cal[0], 3)}", flush=True)
    if self.effort_cal is None and args.arm_effort_scale <= 0 and not self.meta.get("real_obs"):
      print("WARNING: arm torque observation = model gravity torque (no effort calibration); "
            "loopback: thickness error x2", flush=True)
    if not args.no_patch:
      self.check_against_urdf()
    # original (unpatched) model: the library poses relative to the arm base, for the setup check
    self.lib_rel = self._library_relative(export / "scene.mjb")
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.bind(("127.0.0.1", args.port))
    self.sock.settimeout(0.005)
    self.viz = ("127.0.0.1", args.viz_port) if args.viz_port > 0 else None
    self.peer = None
    self.meas_raw = None
    self.food = None
    self.running = False
    self.episode = 0
    self.k = None
    self.planned = False
    self.q_cmd = None
    self.t_last_tick = None
    self.t_last_policy = None
    self.t_start = None
    self.status = "idle"
    self.safety = None
    self.targets = None
    self.log = None
    self.log_dir = Path(args.log_dir).expanduser()
    self.log_dir.mkdir(parents=True, exist_ok=True)
    if args.scene_json:  # knife geometry for the RViz bridge
      from ffw_teleop.knife_sim_stream import scene_geometry
      sp = Path(args.scene_json).expanduser()
      sp.parent.mkdir(parents=True, exist_ok=True)
      sp.write_text(json.dumps({"knife": scene_geometry(self.m, self.m.body("knife/knife").id),
                                "hand_body": self.meta["hand_body"], "export": str(export), "kind": "student"}))

  # ------------------------------------------------------------ kinematics
  def qpos_full(self, joints):
    q = self.qpos0.copy()
    for n, a in self.qadr.items():
      if n in joints and joints[n][0] is not None and math.isfinite(joints[n][0]):
        q[a] = joints[n][0]
    return q

  def check_against_urdf(self):
    if self.urdf is None:
      print("WARNING: no URDF given; skipping the kinematics check", flush=True)
      return
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(20):
      jq = {n: rng.uniform(-1, 1) for n in self.arm_names}
      jq.update({n: rng.uniform(0, 1) for n in self.f_names})
      jq["lift_joint"] = rng.uniform(-0.3, 0)
      self.kin.set_q(self.qpos_full({k: (v, 0, 0) for k, v in jq.items()}))
      for body in [self.meta["hand_body"], *self.meta["tip_bodies"]]:
        p_mj = self.d.xpos[self.m.body("hand/" + body).id] - np.array([0, 0, BASE_Z])
        p_u = self.urdf.fk(body, jq)[:3, 3]
        worst = max(worst, float(np.linalg.norm(p_mj - p_u)))
    print(f"kinematics check (patched MJCF vs live URDF, hand + fingertips): max {worst * 1000:.2f} mm",
          flush=True)
    if worst > 0.002:
      raise SystemExit("the patched MJCF does not match the URDF; check the hand adapter / model")

  def _library_relative(self, scene_mjb):
    """Library knife / food / hand positions relative to arm_base_link of the training model."""
    m = self.mujoco.MjModel.from_binary_path(str(scene_mjb))
    d = self.mujoco.MjData(m)
    d.qpos[m.jnt_qposadr[m.joint("hand/lift_joint").id]] = self.default.get("lift_joint", -0.15)
    self.mujoco.mj_kinematics(m, d)
    base = d.xpos[m.body("hand/arm_base_link").id].copy()
    table_h = self.board_world(slice(None))
    return {"base": base, "knife": self.lib["knife_pos"] - base,
            "food_xy": self.lib["food_xy"] - base[:2], "board_z": table_h - base[2]}

  def measure(self, raw):
    j = raw["joints"]
    get = lambda names, i: np.array([float(j[n][i]) if n in j and j[n][i] is not None else 0.0 for n in names])
    qf = self.qpos_full(j)
    self.kin.set_q(qf)
    m, d = self.m, self.d
    hb = self.kin.bid
    hp, hR = d.xpos[hb].copy(), d.xmat[hb].reshape(3, 3).copy()
    q_arm, dq_arm = get(self.arm_names, 0), get(self.arm_names, 1)
    jp, jr = self.kin.jac()
    if self.effort_cal is not None:  # per-joint fit (knife_effort_calibration.py)
      tau_arm = get(self.arm_names, 2) * self.effort_cal[0] + self.effort_cal[1]
    elif self.args.arm_effort_scale > 0:
      tau_arm = get(self.arm_names, 2) * self.args.arm_effort_scale
    else:  # gravity torque of the model (what the position servos mostly output in training)
      bias = np.zeros(m.nv)
      self.mujoco.mj_rne(m, d, 0, bias)
      tau_arm = bias[self.kin.vadr]
    meas = {
      "q_arm": q_arm, "dq_arm": dq_arm, "tau_arm": tau_arm,
      "q_f": get(self.f_names, 0), "dq_f": get(self.f_names, 1),
      "tau_f": get(self.f_names, 2) * self.args.finger_effort_scale,
      "tip_frame_p": np.stack([d.xpos[b] for b in self.tip_b]),
      "tip_frame_R": np.stack([d.xmat[b].reshape(3, 3) for b in self.tip_b]),
      "hand_p": hp, "hand_R": hR, "hand_v": jp @ dq_arm, "hand_w": jr @ dq_arm,
      "qpos_full": qf,
    }
    tac = raw.get("tactile")
    if tac:  # fingertip force / contact point in the fingertip frame -> world (controller transforms back)
      Rb, pb = meas["tip_frame_R"], meas["tip_frame_p"]
      f_loc, p_loc = np.array(tac["tip_force"]), np.array(tac["tip_pos"])
      meas["tip_force"] = np.einsum("kij,kj->ki", Rb, f_loc)
      meas["tip_pos"] = pb + np.einsum("kij,kj->ki", Rb, p_loc)
      meas["skin"] = np.array(tac["skin"], float)
      self.tactile_ok = True
    else:
      meas["tip_force"] = np.zeros((5, 3))
      meas["tip_pos"] = meas["tip_frame_p"].copy()
      meas["skin"] = np.zeros(11)
      self.tactile_ok = False
    return meas

  def food_world(self, food):
    c = np.array(food["c"], float) + np.array([0, 0, BASE_Z])
    return c, np.array(food["h"], float), float(food["yaw"])

  # ------------------------------------------------- plan (before the table)
  def _lib_H(self, k):
    from ffw_sharpa_deploy.knife_controller import R_of
    Rk, Rh = R_of(self.lib["knife_quat"][k]), R_of(self.lib["hand_quat"][k])
    return Rk.T @ (self.lib["hand_pos"][k] - self.lib["knife_pos"][k]), Rk.T @ Rh

  def board_world(self, k):
    """Board top of library entry k in the training MJCF world: the export's table_height, or (old
    exports, EDGE_CLEAR library) 7 cm below the start blade edge."""
    if "table_height" in self.meta:
      return np.full(np.shape(self.lib["knife_pos"][k, 2]), float(self.meta["table_height"])) \
        if not isinstance(k, (int, np.integer)) else float(self.meta["table_height"])
    return self.lib["knife_pos"][k, 2] - 0.07 - self.meta["knife"]["blade_h"] / 2

  def grip_target(self, k):
    """Finger targets of the grasp: the settled library grasp for hold_grip='lib' exports (handle v3,
    the grip the policy saw after hold_time), otherwise the closed synergy."""
    if self.meta["cut"].get("hold_grip") == "lib" and k is not None:
      # The library grasp is where the simulated fingers came to rest ON the handle: commanded as is,
      # a position-controlled real hand barely touches it (fingertip forces ~0 N) and the knife rolled
      # under its own weight (2026-12-09). Flex the closing joints a little further for a light squeeze.
      q = np.asarray(self.lib["finger_q"][k], float).copy()
      q[FLEX] += self.args.grip_extra
      return [float(v) for v in np.clip(q, self.f_lo, self.f_hi)]
    return list(self.meta["synergy_closed"])

  def _lib_food_in_knife(self, k):
    """Training placement relative to the start knife pose: board-top point under the food centre
    (knife frame) and the food yaw minus the knife yaw."""
    from ffw_sharpa_deploy.knife_controller import R_of
    Rk = R_of(self.lib["knife_quat"][k])
    board = self.board_world(k)
    p = np.array([*self.lib["food_xy"][k], board])
    kyaw = math.atan2(Rk[1, 0], Rk[0, 0])
    return Rk.T @ (p - self.lib["knife_pos"][k]), float(self.lib["food_yaw"][k] - kyaw)

  def _knife_from_hand(self, hp, hR, k):
    Hp, HR = self._lib_H(k)
    kR = hR @ HR.T
    return hp - kR @ Hp, kR

  def plan(self, meas, entry=None, board_top_floor=0.70):
    """Choose the start pose before the table is there; say where the table / board / food go."""
    lib = self.lib
    k = int(entry) if entry is not None else int(np.argmin(
      np.abs(lib["arm_q"] - np.median(lib["arm_q"], 0)).sum(1)))
    qf = meas["qpos_full"].copy()
    qf[self.kin.qadr] = lib["arm_q"][k]
    self.kin.set_q(qf)
    hp, hR = self.kin.hand_pose()
    kp, kR = self._knife_from_hand(hp, hR, k)
    rel, dyaw = self._lib_food_in_knife(k)
    board_pt = kp + kR @ rel  # MJCF world at the current lift
    board_need = board_pt[2] - BASE_Z  # base_link
    # The live URDF's base_link is on the floor (wheel radius 0.087 m, wheel centre at +0.0865 m),
    # so the board top in base_link equals its height above the floor. (Training: board 0.85 m in
    # the MJCF world = 0.70 m above base_link, i.e. a 70 cm table at lift -0.15.)
    board_real = board_top_floor
    lift_now = float(qf[self.qadr["lift_joint"]])
    lift_target = lift_now + (board_real - board_need)
    kyaw = math.atan2(kR[1, 0], kR[0, 0])
    food_xy = (board_pt[:2]).tolist()  # x, y do not change with the lift
    self.k, self.planned = k, True
    rep = {
      "entry": k, "arm_q": lib["arm_q"][k].tolist(),
      "lift_now": lift_now, "lift_target": round(lift_target, 3),
      "board_top_floor": board_top_floor,
      "food_center_xy_base_link": [round(v, 3) for v in food_xy],
      "food_yaw_deg": round(math.degrees(kyaw + dyaw), 1),  # food frame yaw (the "yaw" of the estimate)
      "food_long_axis_deg": round(math.degrees(kyaw + dyaw) + 90.0, 1),  # long axis = food frame y
      "knife_yaw_deg": round(math.degrees(kyaw), 1),
      "fingers_closed": self.grip_target(k), "fingers_pre": self.meta["synergy_pre"],
      "edge_clearance_m": round(float(kp[2] + (self.ctrl.edge @ kR.T)[:, 2].min() - board_pt[2]), 3),
      "steps": ["move_to_start (no table yet)", f"set the lift to {lift_target:.3f}",
                "place table / board / food: food centre at food_center_xy_base_link, long axis at "
                "food_long_axis_deg (across the blade)", "publish the food estimate, then prepare"],
    }
    rep["warnings"] = [] if -0.5 <= lift_target <= 0.0 else [f"lift target {lift_target:.3f} outside [-0.5, 0]"]
    self.kin.set_q(meas["qpos_full"])
    return rep

  def check_placement(self, meas, food):
    """After the table is placed: food estimate vs the training placement, relative to the knife
    pose that the measured hand and the planned grasp give."""
    k = self.k
    kp, kR = self._knife_from_hand(meas["hand_p"], meas["hand_R"], k)
    rel_lib, dyaw_lib = self._lib_food_in_knife(k)
    fc, fh, fyaw = self.food_world(food)
    board = fc - np.array([0, 0, fh[2]])
    rel = kR.T @ (board - kp)
    kyaw = math.atan2(kR[1, 0], kR[0, 0])
    dyaw = math.degrees(np.angle(np.exp(1j * ((fyaw - kyaw) - dyaw_lib))))
    # the food axis may point either way along its yaw
    if abs(dyaw) > 90:
      dyaw -= math.copysign(180, dyaw)
    err = (rel - rel_lib) * 1000
    q_err = float(np.max(np.abs(meas["q_arm"] - self.lib["arm_q"][k])))
    rep = {"entry": k, "food_err_knife_frame_mm": err.round(1).tolist(), "food_yaw_err_deg": round(dyaw, 1),
           "board_height_err_mm": round(float(err[2]), 1), "food_size_mm": (2 * fh * 1000).round(1).tolist(),
           "arm_from_start_pose_rad": round(q_err, 3),
           "arm_q": self.lib["arm_q"][k].tolist(),
           "fingers_closed": self.grip_target(k), "fingers_pre": self.meta["synergy_pre"]}
    w = []
    # training spread: food 5-9 cm from the blade root along the blade, +-2.5 cm placement, yaw +-6 deg
    if np.linalg.norm(err[:2]) > 25:
      w.append(f"food {np.linalg.norm(err[:2]):.0f} mm from the planned spot (knife frame x {err[0]:+.0f}, y {err[1]:+.0f})")
    if abs(err[2]) > 15:
      w.append(f"board {err[2]:+.0f} mm vs plan: move the lift by {err[2] / 1000:+.3f} m")
    if abs(dyaw) > 10:
      w.append(f"food yaw {dyaw:+.0f} deg off (long axis must be across the blade)")
    if q_err > 0.05:
      w.append(f"arm is {q_err:.2f} rad from the start pose: move_to_start first")
    if not (0.03 <= 2 * fh[0] <= 0.08 and 2 * fh[2] <= 0.06):
      w.append("food size outside training (width 3-8 cm, height <= 6 cm)")
    rep["warnings"] = w
    return rep

  # --------------------------------------------------------------- setup
  def choose_entry(self, meas, food):
    """Library entry whose food placement (relative to the arm base) is closest to the estimate."""
    base = self.d.xpos[self.m.body("hand/arm_base_link").id].copy()
    fc, fh, fyaw = self.food_world(food)
    rel_xy = fc[:2] - base[:2]
    board_rel = fc[2] - fh[2] - base[2]
    dyaw = np.angle(np.exp(1j * (self.lib["food_yaw"] - fyaw)))
    cost = np.linalg.norm(self.lib_rel["food_xy"] - rel_xy, axis=1) + 0.05 * np.abs(dyaw)
    k = int(np.argmin(cost))
    report = {
      "entry": k,
      "food_xy_err_mm": float(np.linalg.norm(self.lib_rel["food_xy"][k] - rel_xy) * 1000),
      "food_yaw_err_deg": float(np.degrees(dyaw[k])),
      "board_height_err_mm": float((board_rel - self.lib_rel["board_z"][k]) * 1000),
      "food_size_mm": (2 * fh * 1000).round(1).tolist(),
      "arm_q": self.lib["arm_q"][k].tolist(),
      "fingers_closed": self.grip_target(k),
      "fingers_pre": self.meta["synergy_pre"],
    }
    warn = []
    if report["food_xy_err_mm"] > 25:
      warn.append(f"food is {report['food_xy_err_mm']:.0f} mm from the nearest training placement")
    if abs(report["board_height_err_mm"]) > 20:
      dz = report["board_height_err_mm"] / 1000
      warn.append(f"board {report['board_height_err_mm']:+.0f} mm vs training: move the lift by {-dz:+.3f} m")
    if not (0.03 <= 2 * fh[0] <= 0.08 and 2 * fh[2] <= 0.06):
      warn.append("food size outside training (width 3-8 cm, height <= 6 cm)")
    report["warnings"] = warn
    return k, report

  def start(self, meas, food, thick_mm, k=None):
    if food is None and not self.depth_groups:
      return False, "no food estimate"
    missing = [g for g in self.depth_groups if g not in self.depth or time.monotonic() - self.depth[g][1] > 0.5]
    if missing:
      return False, f"no recent depth images for {missing} (knife_depth_bridge running? cameras up?)"
    if food is None:  # depth students do not read the food estimate; it only places the plan / checks
      food = {"c": (self.ctrl.food_c - np.array([0, 0, BASE_Z])).tolist() if hasattr(self.ctrl, "food_c")
              else [0.57, -0.25, 0.74], "h": [0.02, 0.06, 0.02], "yaw": 0.9}
    if k is None:
      k, _ = self.choose_entry(meas, food)
    self.k = k
    lib = self.lib
    from ffw_sharpa_deploy.knife_controller import R_of, quat_wxyz
    Rk, Rh = R_of(lib["knife_quat"][k]), R_of(lib["hand_quat"][k])
    H_p = Rk.T @ (lib["hand_pos"][k] - lib["knife_pos"][k])
    H_q = quat_wxyz(Rk.T @ Rh)
    fc, fh, fyaw = self.food_world(food)
    # slice side: sign(food axis . knife y), knife pose from the hand (FK) and the grasp H
    k0R = meas["hand_R"] @ R_of(H_q).T
    fy = np.array([-math.sin(fyaw), math.cos(fyaw), 0.0])
    slice_s = 1.0 if fy @ k0R[:, 1] >= 0 else -1.0
    thick = float(np.clip(thick_mm / 1000, *self.meta["cut"]["thick_range"]))
    self.ctrl.reset(meas, H_p, H_q, meas["q_arm"].copy(), fc, fh, fyaw, thick, slice_s,
                    finger_limits=(self.f_lo, self.f_hi))
    self.H_p, self.H_q = H_p, H_q
    if self.fixed is not None:  # baseline: constant primitive parameters from the start, no smoothing
      n = len(self.fixed)
      self.ctrl.par[:n] = self.fixed
      self.ctrl.raw_cut[:n] = 2 * self.fixed - 1
    self.thick_used = thick
    self.food_used = food
    self.running, self.safety = True, None
    qf = meas["qpos_full"]
    self.head_q0 = [float(qf[self.qadr[n]]) for n in ("head_joint1", "head_joint2") if n in self.qadr]
    self.q_cmd = None
    self.n_speed_clip = 0
    self.episode += 1
    self.t_start = self.t_last_tick = self.t_last_policy = None
    self.status = "running"
    self.log = {"t": [], "obs": [], "action": [], "q_arm": [], "q_arm_target": [], "q_f": [],
                "q_f_target": [], "hand_p": [], "hand_target_p": [], "depth_est": [], "z_cmd": [],
                "e_xy": [], "e_z": [], "disp": [], "drop": [], "edge_over_board": []}
    # depth students: the 80x60 frames the policy saw at each policy step (uint16 mm, 0 = invalid) and their age
    for g in self.depth_groups:
      self.log[f"img_{g}"] = []
      self.log[f"img_{g}_age"] = []
    if self.depth_groups:
      self.log["img_t"] = []
    return True, f"episode {self.episode}: entry {k}, thickness {thick * 1000:.1f} mm, slice side {slice_s:+.0f}"

  def stop(self, why):
    if self.running:
      self.running = False
      self.status = why
      self.save_log()

  def save_log(self):
    if not self.log or not self.log["t"]:
      return
    path = self.log_dir / f"episode_{time.strftime('%Y%m%d-%H%M%S')}_{self.episode:03d}.npz"
    np.savez_compressed(path, **{k: np.array(v) for k, v in self.log.items()},
                        status=self.status, meta=json.dumps({"entry": self.k, "export": self.args.export,
                                                             "speed_clipped_ticks": getattr(self, "n_speed_clip", 0),
                                                             "tactile": self.tactile_ok,
                                                             "depth_groups": self.depth_groups,
                                                             "head_q_start": getattr(self, "head_q0", None),
                                                             "edge_offset": self.args.edge_offset,
                                                             "condition": self.args.condition,
                                                             "fixed_action": None if self.fixed is None
                                                             else self.fixed.tolist(),
                                                             "thick": getattr(self, "thick_used", None),
                                                             "food": getattr(self, "food_used", None),
                                                             "episode_length": self.args.episode_length
                                                             or self.meta["episode_length_s"]}))
    print(f"saved {path}", flush=True)

  # ----------------------------------------------------------------- tick
  def tick(self, raw):
    if raw.get("depth"):
      import base64
      for g, v in raw["depth"].items():
        z = np.frombuffer(base64.b64decode(v["mm"]), np.uint16).reshape(v["shape"]).astype(np.float32) / 1000.0
        self.depth[g] = (z, t_wall_now())
    meas = self.measure(raw)
    t = float(raw["t"])
    out = {"type": "targets", "running": self.running, "episode": self.episode, "status": self.status,
           "safety": self.safety, "tactile": self.tactile_ok}
    hand_target = None
    if self.running:
      if self.t_start is None:
        self.t_start = t
      dt = float(np.clip(t - self.t_last_tick, 1e-3, 0.03)) if self.t_last_tick is not None else 0.01
      self.t_last_tick = t
      period = self.meta["dt_physics"] * self.meta["decimation"]
      if self.t_last_policy is None or t - self.t_last_policy >= period - 1e-3:
        self.t_last_policy = t if self.t_last_policy is None else self.t_last_policy + period
        if t - self.t_last_policy > period:  # fell behind: resync
          self.t_last_policy = t
        if raw.get("food"):
          fc, fh, _ = self.food_world(raw["food"])
          meas["food_cam"] = (fc, fh)
        else:
          meas["food_cam"] = (self.ctrl.food_c, self.ctrl.food_h)
        if self.depth_groups:
          stale = [g for g in self.depth_groups if t_wall_now() - self.depth[g][1] > self.args.depth_timeout]
          if stale:
            self.stop(f"stopped: depth images stale ({stale})")
            out.update(running=False, status=self.status, safety="depth stale")
            self.send_viz(raw, meas, None)
            return out
          meas["depth"] = {g: self.depth[g][0] for g in self.depth_groups}
          now_w = t_wall_now()
          self.log["img_t"].append(t - self.t_start)
          for g in self.depth_groups:
            self.log[f"img_{g}"].append(np.clip(self.depth[g][0] * 1000.0, 0, 65535).astype(np.uint16))
            self.log[f"img_{g}_age"].append(now_w - self.depth[g][1])
        if self.fixed is not None:  # fixed-trajectory baseline: no policy, straight press
          self.ctrl.goal = np.zeros(6)
          if self.args.fixed_grip == "closed":  # the policy's finger synergy fully closed, no residual
            raw = np.zeros(23)
            raw[0] = 1.0
            self.ctrl.q_f_target = self.ctrl._finger_target(raw)
          else:
            self.ctrl.q_f_target = np.asarray(self.grip_target(self.k), float)
          self.log["action"].append(np.concatenate([self.fixed, np.zeros(6)]))
        else:
          a, obs = self.ctrl.policy_step(meas)
          self.log["obs"].append(obs)
          self.log["action"].append(a)
      self.ctrl.dt = dt
      # IK linearisation point: the last command, not the measurement. In training the position
      # servo tracks within milliseconds (command ~= measurement); the real arm lags ~0.4 s (JTC +
      # Dynamixel profile), so stepping from the measurement caps the motion at max_dq per tick.
      # Exports trained with the arm latency (meta wrist.cmd_delay_s) do this inside the controller
      # (cmd_mode: it keeps q_cmd and shows the policy q_cmd - q_arm as "arm_cmd").
      cmd_mode = getattr(self.ctrl, "cmd_mode", False)
      if cmd_mode:
        if np.max(np.abs(self.ctrl.q_cmd - meas["q_arm"])) > self.args.max_cmd_lead:
          self.ctrl.q_cmd = meas["q_arm"].copy()
        self.q_cmd = self.ctrl.q_cmd.copy()
      elif self.q_cmd is None or np.max(np.abs(self.q_cmd - meas["q_arm"])) > self.args.max_cmd_lead:
        self.q_cmd = meas["q_arm"].copy()
      meas_ik = dict(meas, q_arm=self.q_cmd) if (self.args.ik_from_command and not cmd_mode) else meas
      q_prev = self.q_cmd.copy()
      q_arm_t, q_f_t = self.ctrl.fast_tick(meas_ik)
      t_ep = t - self.t_start
      if t_ep <= self.meta["cut"].get("hold_time", 0.0):
        q_f_t = np.asarray(self.grip_target(self.k))  # grasp phase: training ignored the finger actions
      # joint speed limit on the command (the real wrist reached 2.4 rad/s with a lagging arm)
      lim = self.args.max_joint_speed * dt
      step_raw = q_arm_t - q_prev
      q_arm_t = q_prev + np.clip(step_raw, -lim, lim)
      self.n_speed_clip += int(np.any(np.abs(step_raw) > lim))
      self.q_cmd = q_arm_t.copy()
      if cmd_mode:  # the policy's arm_cmd observation must see what is actually sent
        self.ctrl.q_cmd = q_arm_t.copy()
      hand_target = self.ctrl.hbuf[-1]
      self.safety = self.check(meas, q_arm_t, hand_target, t - self.t_start)
      lg = self.log
      lg["t"].append(t - self.t_start)
      lg["q_arm"].append(meas["q_arm"])
      lg["q_arm_target"].append(q_arm_t)
      lg["q_f"].append(meas["q_f"])
      lg["q_f_target"].append(q_f_t)
      lg["hand_p"].append(meas["hand_p"])
      lg["hand_target_p"].append(hand_target[0])
      lg["depth_est"].append(self.ctrl.depth_max)
      lg["z_cmd"].append(self.ctrl.z_cmd)
      mt = self.last_metrics
      lg["e_xy"].append(mt["e_xy"]); lg["e_z"].append(mt["e_z"]); lg["disp"].append(mt["disp"])
      lg["drop"].append(mt["drop"]); lg["edge_over_board"].append(mt["edge_over_board"])
      if self.safety:
        self.stop(f"stopped: {self.safety}")
      elif t - self.t_start > (self.args.episode_length or self.meta["episode_length_s"]):
        self.stop("timeout")
      else:
        out["arm"] = q_arm_t.tolist()
        out["fingers"] = q_f_t.tolist()
      out.update(running=self.running, status=self.status, safety=self.safety)
    self.send_viz(raw, meas, hand_target)
    return out

  def metrics(self, meas, hand_target):
    """Safety quantities (also logged): target error, knife displacement in the start knife frame,
    knife edge height over the estimated board."""
    e = hand_target[0] - meas["hand_p"]
    kR = meas["hand_R"] @ self.ctrl.ref_R
    kp = meas["hand_p"] + meas["hand_R"] @ self.ctrl.ref_p
    disp = self.ctrl.k0_R.T @ (kp - self.ctrl.k0_p)  # x along the blade, y lateral, z knife up
    edge_z = float((kp[None] + self.ctrl.edge @ kR.T)[:, 2].min())
    board = float(self.ctrl.food_c[2] - self.ctrl.food_h[2])
    return {"e_xy": float(np.linalg.norm(e[:2])), "e_z": float(e[2]), "disp": disp,
            "drop": float(self.ctrl.k0_p[2] - kp[2]), "edge_over_board": edge_z - board}

  def check(self, meas, q_arm_t, hand_target, t):
    """Stop conditions. Margins were set from the distribution of these quantities in nominal
    loopback runs (knife_runner_loopback.py): the target leads the hand by design (descent lead
    2 cm, the 3.5 cm lateral shift takes ~0.3 s), so the target error bounds are coarse and the
    knife is also kept inside the box of everything the primitive + wrist residual can command."""
    a, c, w = self.args, self.meta["cut"], self.meta["wrist"]
    mt = self.metrics(meas, hand_target)
    self.last_metrics = mt
    if not np.all(np.isfinite(q_arm_t)):
      return "non-finite target"
    if t > a.grace and mt["e_xy"] > a.max_hand_error:
      return f"horizontal hand error {mt['e_xy'] * 100:.1f} cm"
    if t > a.grace and (mt["e_z"] < -(c["lead_max"] + a.max_hand_error_z) or mt["e_z"] > a.max_hand_error):
      return f"vertical hand error {mt['e_z'] * 100:+.1f} cm"
    lever = c["rock_max"] * 0.2  # rocking about the tip moves the knife body by up to ~3 cm
    box = np.array([c["stroke_max"] + w["pos_scale"] + lever, c["lat_max"] + w["pos_scale"],
                    0.0]) + a.box_margin
    dx, dy = abs(mt["disp"][0]), abs(mt["disp"][1])
    if dx > box[0] or dy > box[1]:
      return f"knife left the cutting box (along {dx * 100:.1f} cm, lateral {dy * 100:.1f} cm)"
    if mt["drop"] < -(w["pos_scale"] + lever + a.box_margin):
      return f"knife rose {-mt['drop'] * 100:.1f} cm above its start"
    if mt["edge_over_board"] < -a.max_board_penetration:
      return f"knife edge {-1000 * mt['edge_over_board']:.0f} mm below the estimated board"
    vmax = float(np.max(np.abs(meas["dq_arm"])))
    if vmax > a.max_measured_speed:
      return f"measured arm joint speed {vmax:.2f} rad/s (joint {int(np.argmax(np.abs(meas['dq_arm']))) + 1})"
    step = float(np.max(np.abs(q_arm_t - meas["q_arm"])))
    if step > a.max_joint_step:
      return f"arm target {step:.2f} rad from the measured joints"
    lo, hi = self.kin.lo + 0.05, self.kin.hi - 0.05
    if np.any(q_arm_t < lo) or np.any(q_arm_t > hi):
      return "arm target within 0.05 rad of a joint limit"
    return None

  def send_viz(self, raw, meas, hand_target):
    if self.viz is None:
      return
    pose = lambda p, Rm: {"p": np.asarray(p).tolist(), "q": R_to_quat_wxyz(Rm).tolist()}
    frame = {"type": "frame", "episode": self.episode, "t": 0.0 if self.t_start is None else raw["t"] - self.t_start,
             "status": self.status + ("" if self.tactile_ok else " (no tactile)"),
             "joints": {n: float(v[0]) for n, v in raw["joints"].items() if v[0] is not None},
             "hand_mj": pose(meas["hand_p"], meas["hand_R"])}
    if self.k is not None and hasattr(self, "H_q"):
      Hr = quat_wxyz_to_R(self.H_q)
      kR = meas["hand_R"] @ Hr.T
      frame["knife"] = pose(meas["hand_p"] - kR @ self.H_p, kR)
    food = raw.get("food") or self.food
    if food:
      fc, fh, fyaw = self.food_world(food)
      frame["food"] = {"c": fc.tolist(), "h": fh.tolist(), "yaw": fyaw, "round": False,
                       "rgb": [0.9, 0.5, 0.1], "name": "estimate"}
      frame["board_z"] = float(fc[2] - fh[2])
    if hand_target is not None:
      frame["hand_target"] = pose(*hand_target)
      frame["thick_cmd_mm"] = self.ctrl.thick_cmd * 1000
      frame["depth_est"] = float(self.ctrl.depth_max)
    self.sock.sendto(json.dumps(frame).encode(), self.viz)

  # ----------------------------------------------------------------- loop
  def reply(self, msg):
    if self.peer:
      self.sock.sendto(json.dumps(msg).encode(), self.peer)

  def handle_cmd(self, msg):
    cmd = msg.get("cmd")
    if self.meas_raw is None:
      return self.reply({"type": "reply", "cmd": cmd, "ok": False, "message": "no measurements yet"})
    meas = self.measure(self.meas_raw)
    food = msg.get("food") or self.meas_raw.get("food") or self.food
    if cmd == "plan":
      rep = self.plan(meas, msg.get("entry"), float(msg.get("board_top_floor", 0.70)))
      rep["lib_id"] = self.lib_id
      return self.reply({"type": "reply", "cmd": cmd, "ok": True, "message": json.dumps(rep), **rep})
    if cmd == "prepare":
      if food is None:
        return self.reply({"type": "reply", "cmd": cmd, "ok": False, "message": "no food estimate"})
      if msg.get("entry") is not None and not self.planned:  # restarted runner (e.g. other condition)
        if msg.get("lib_id") != self.lib_id:
          return self.reply({"type": "reply", "cmd": cmd, "ok": False, "message":
                             f"the plan used grasp library {msg.get('lib_id')}, this export {self.lib_id}: "
                             "call plan again (the start pose / lift change)"})
        self.k, self.planned = int(msg["entry"]), True
      if self.planned:
        rep = self.check_placement(meas, food)
      else:  # no plan (loopback): pick the entry from the food estimate
        k, rep = self.choose_entry(meas, food)
        self.k = k
      return self.reply({"type": "reply", "cmd": cmd, "ok": True, "message": json.dumps(rep), **rep})
    if cmd == "start":
      ok, text = self.start(meas, food, float(msg.get("thick_mm", 15.0)), msg.get("entry", self.k))
      return self.reply({"type": "reply", "cmd": cmd, "ok": ok, "message": text})
    if cmd == "stop":
      self.stop("stopped by operator")
      return self.reply({"type": "reply", "cmd": cmd, "ok": True, "message": self.status})
    return self.reply({"type": "reply", "cmd": cmd, "ok": False, "message": f"unknown command {cmd}"})

  def loop(self):
    print(f"knife policy runner: udp 127.0.0.1:{self.args.port}  export {self.args.export}", flush=True)
    last_rx = time.monotonic()
    while True:
      try:
        data, peer = self.sock.recvfrom(65535)
      except socket.timeout:
        if self.running and time.monotonic() - last_rx > self.args.watchdog:
          self.stop("stopped: measurements timed out")
          print(self.status, flush=True)
          if self.peer:  # tell the ROS node at once so that it holds the arm
            self.sock.sendto(json.dumps({"type": "targets", "running": False, "episode": self.episode,
                                         "status": self.status, "safety": "measurements timed out",
                                         "tactile": self.tactile_ok}).encode(), self.peer)
        continue
      self.peer = peer
      msg = json.loads(data.decode())
      if msg.get("type") == "meas":  # skip stale measurements queued while busy
        self.sock.setblocking(False)
        try:
          while True:
            d2, p2 = self.sock.recvfrom(65535)
            m2 = json.loads(d2.decode())
            if m2.get("type") == "meas":
              msg, peer = m2, p2
            else:
              self.handle_cmd(m2)
        except BlockingIOError:
          pass
        finally:
          self.sock.settimeout(0.005)
          self.dropped = getattr(self, "dropped", 0)
      if msg.get("type") == "meas":
        last_rx = time.monotonic()
        self.meas_raw = msg
        if msg.get("food"):
          self.food = msg["food"]
        out = self.tick(msg)
        self.sock.sendto(json.dumps(out).encode(), peer)
      elif msg.get("type") == "cmd":
        self.handle_cmd(msg)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--sim-repo", default=str(Path.home() / "ffw_sharpa_sim"))
  ap.add_argument("--export", default=str(Path.home() / "ffw_sharpa_sim/deploy/knife_slice_student"))
  ap.add_argument("--urdf", default=str(Path.home() / ".cache/ai_worker/vr_preview/robot.urdf"))
  ap.add_argument("--port", type=int, default=47620)
  ap.add_argument("--viz-port", type=int, default=47611)
  ap.add_argument("--scene-json", default=str(Path.home() / ".cache/ai_worker/knife_sim/scene.json"))
  ap.add_argument("--log-dir", default=str(Path.home() / ".local/state/ai_worker/knife_policy"))
  ap.add_argument("--arm-effort-scale", type=float, default=0.0,
                  help="joint_states effort -> Nm for the arm; 0 (until calibrated) = model gravity torque")
  ap.add_argument("--finger-effort-scale", type=float, default=1.0, help="Sharpa effort (SDK torque) -> Nm")
  ap.add_argument("--max-hand-error", type=float, default=0.09, help="horizontal / upward target error [m]")
  ap.add_argument("--max-hand-error-z", type=float, default=0.07, help="downward error beyond the descent lead [m]")
  ap.add_argument("--box-margin", type=float, default=0.02, help="margin of the cutting box [m]")
  ap.add_argument("--max-joint-step", type=float, default=0.50,
                  help="arm target vs measured [rad]; the real arm lags ~0.4 s behind the command")
  ap.add_argument("--episode-length", type=float, default=0.0,
                  help="episode length [s] (0 = the export's, 8 s; longer helps from the tall start height)")
  ap.add_argument("--edge-offset", type=float, default=0.0,
                  help="real knife edge higher (+) than the training knife's, in the knife frame [m]")
  ap.add_argument("--grip-extra", type=float, default=0.15,
                  help="hold_grip=lib exports: extra flexion of the closing finger joints over the library grasp [rad]")
  ap.add_argument("--max-joint-speed", type=float, default=2.5, help="arm command speed limit [rad/s]")
  ap.add_argument("--max-measured-speed", type=float, default=1.8, help="stop above this measured arm joint speed [rad/s]")
  ap.add_argument("--ik-from-command", type=int, default=1, help="1: IK steps from the last command")
  ap.add_argument("--max-cmd-lead", type=float, default=0.55, help="reset the IK base to the measurement beyond this [rad]")
  ap.add_argument("--max-board-penetration", type=float, default=0.04,
                  help="estimated knife edge below the estimated board top [m]; nominal loopback runs reach "
                       "3.6 cm (in-hand rotation / slip and the food z estimate), the commanded descent itself "
                       "is capped 3 mm below the board by the primitive")
  ap.add_argument("--grace", type=float, default=0.3)
  ap.add_argument("--watchdog", type=float, default=0.2)
  ap.add_argument("--depth-timeout", type=float, default=0.5, help="stop when a depth image is older [s]")
  ap.add_argument("--condition", default="", help="comparison label stored in each episode log")
  ap.add_argument("--fixed-action", default="",
                  help="baseline without the policy: constant primitive parameters in [0, 1] "
                       "'speed,stroke,rock,lateral' (e.g. 0.5,0,0,0.5: straight press at ~2.8 cm/s, "
                       "centred, no stroke / rocking); wrist residual 0, fingers per --fixed-grip")
  ap.add_argument("--fixed-grip", default="closed", choices=["closed", "lib"],
                  help="baseline fingers after the grasp phase: closed synergy or the library grip (+--grip-extra)")
  ap.add_argument("--calibration", default=str(Path.home() / ".config/ai_worker/knife_policy.json"))
  ap.add_argument("--no-patch", action="store_true", help="training kinematics (loopback test against the sim)")
  args = ap.parse_args()
  Runner(args).loop()


if __name__ == "__main__":
  main()
