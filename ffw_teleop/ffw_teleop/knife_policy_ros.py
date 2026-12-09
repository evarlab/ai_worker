"""ROS 2 node of the knife-cutting policy on the real robot (system Python, rclpy).

  /joint_states, food estimate, tactile  --UDP-->  knife_policy_runner (mjlab venv)
  arm / finger joint targets             <--UDP--
  -> /arm_r_controller/joint_trajectory, /hand_r_controller/joint_trajectory   (only when enabled)

Shadow mode by default: the policy runs on the live measurements and its targets are shown in
RViz (knife_rviz_bridge) and logged, but nothing is sent. Commands go out only after
~/enable_commands true, and every motion service refuses otherwise.

Services (std_srvs):
  ~/plan            Trigger  before the table: choose the start pose, report the lift target and
                             where the table / board / food go (parameter board_top_floor, m)
  ~/move_to_start   Trigger  slow arm move to the planned start pose (<= 0.1 rad/s, >= 5 s)
  ~/prepare         Trigger  after placing: food estimate vs the plan (knife frame), warnings
  ~/open_hand       Trigger  fingers to the open synergy (to hand over the knife)
  ~/grasp           Trigger  fingers to the closed knife grasp (2 s)
  ~/start           Trigger  start an episode (parameter thick_mm)
  ~/stop            Trigger  stop the episode, hold the arm where it is and keep the grasp
  ~/enable_commands SetBool  allow sending targets to the controllers
Topics in: /knife_policy/food (std_msgs/String JSON {"c": [x,y,z] base_link m, "h": [half x, half
  y (along the food), half z], "yaw": rad of the food frame, whose y axis is the long axis}), or the parameters food_c / food_h / food_yaw;
  /knife_policy/tactile (std_msgs/String JSON {"tip_force": [5][3] N fingertip frame, "tip_pos":
  [5][3] m fingertip frame, "skin": [11] N}) -- not published by the hand driver yet.
Topic out: ~/status (std_msgs/String JSON, 5 Hz).
"""
from __future__ import annotations

import json
import math
import os
import socket
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = [f"arm_r_joint{i}" for i in range(1, 8)]
FINGERS = ["right_thumb_CMC_FE", "right_thumb_CMC_AA", "right_thumb_MCP_FE", "right_thumb_MCP_AA",
           "right_thumb_IP", "right_index_MCP_FE", "right_index_MCP_AA", "right_index_PIP", "right_index_DIP",
           "right_middle_MCP_FE", "right_middle_MCP_AA", "right_middle_PIP", "right_middle_DIP",
           "right_ring_MCP_FE", "right_ring_MCP_AA", "right_ring_PIP", "right_ring_DIP", "right_pinky_CMC",
           "right_pinky_MCP_FE", "right_pinky_MCP_AA", "right_pinky_PIP", "right_pinky_DIP"]
OTHER = ["lift_joint", "head_joint1", "head_joint2"]
SENT = frozenset(ARM + FINGERS + OTHER)


def _dur(s):
  ns = int(max(s, 0.0) * 1e9)
  return Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class KnifePolicyRos(Node):
  def __init__(self):
    super().__init__("knife_policy")
    p = self.declare_parameter
    p("runner_port", 47620)
    p("rate", 100.0)  # = /joint_states on the robot (controller_manager 100 Hz)
    p("trajectory_time", 0.05)
    p("finger_trajectory_time", 0.05)
    p("thick_mm", 15.0)
    p("feedback_timeout", 0.1)
    p("food_c", [0.0])
    p("food_h", [0.0])
    p("food_yaw", 0.0)
    p("max_start_speed", 0.1)
    p("min_start_time", 5.0)
    p("tactile_topic", "/sharpa/right_hand/tactile")
    p("calibration_file", "~/.config/ai_worker/knife_policy.json")
    p("tactile_max_age", 0.2)
    p("runner_reply_timeout", 0.10)
    p("allow_placement_warnings", False)  # e.g. a deliberate air swing with a raised virtual board
    self.feedback_timeout = float(self.get_parameter("feedback_timeout").value)
    self.reply_timeout = float(self.get_parameter("runner_reply_timeout").value)
    p("board_top_floor", 0.70)
    p("urdf", "~/.cache/ai_worker/vr_preview/robot.urdf")
    p("min_cart_clearance", 0.10)
    p("max_lift_speed", 0.015)
    self.gp = lambda n: self.get_parameter(n).value
    self.commands_enabled = False
    self.lock = threading.Lock()
    self.js = {}  # name -> (pos, vel, eff, monotonic)
    self.food_msg = None
    self.tactile = None
    self.last_targets = None
    self.last_fingers = None
    self.running = False
    self.last_targets_time = time.monotonic()
    self.held = False
    self.aborted_episode = None
    self.report = None
    self.prepare_report = None
    self.replies = {}
    self.reply_event = threading.Condition()
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.bind(("127.0.0.1", 0))
    self.sock.settimeout(0.2)
    self.runner = ("127.0.0.1", int(self.gp("runner_port")))
    self.arm_pub = self.create_publisher(JointTrajectory, "/arm_r_controller/joint_trajectory", 1)
    self.hand_pub = self.create_publisher(JointTrajectory, "/hand_r_controller/joint_trajectory", 1)
    self.status_pub = self.create_publisher(String, "~/status", 1)
    # best effort: on the reliable profile the PC saw 0.33 s delivery stalls every ~30 s
    # (robot stamps were a steady 10 ms); best effort over 60 s: max gap 30 ms
    from rclpy.qos import qos_profile_sensor_data as _sensor_qos
    self.create_subscription(JointState, "/joint_states", self.on_js, _sensor_qos)
    self.create_subscription(String, "/knife_policy/food", self.on_food, 1)
    self.create_subscription(String, "/knife_policy/tactile", self.on_tactile, 5)
    self.calib = self.load_calibration()
    from ffw_teleop.knife_kinematics import UrdfFK
    self.fk = UrdfFK(os.path.expanduser(self.gp("urdf")))
    from rclpy.action import ActionClient
    from control_msgs.action import FollowJointTrajectory
    self.FJT = FollowJointTrajectory
    self.lift_client = ActionClient(self, FollowJointTrajectory, "/lift_controller/follow_joint_trajectory")
    from rclpy.qos import qos_profile_sensor_data
    self.create_subscription(Float32MultiArray, self.gp("tactile_topic"), self.on_hand_tactile,
                             qos_profile_sensor_data)
    # depth-image students: 80 x 60 frames from knife_depth_bridge, forwarded when a new one arrives
    from sensor_msgs.msg import Image
    self.depth_new = {}
    for key, group in (("head", "depth_head"), ("wrist", "depth_wrist")):
      self.create_subscription(Image, f"/knife_policy/depth/{key}",
                               lambda m, g=group: self.on_depth(g, m), qos_profile_sensor_data)
    loop = MutuallyExclusiveCallbackGroup()
    srv = ReentrantCallbackGroup()
    # Light on the GIL: measurements are sent from the /joint_states callback (no fast timer), the
    # runner's answers are read by a plain thread blocking on the socket (a 2 ms polling timer kept
    # this node at 100 % CPU and delayed the measurements by up to 0.3 s).
    self.create_timer(0.05, self.watchdog, callback_group=loop)
    self.send_period = 1.0 / float(self.gp("rate")) - 0.002
    self.last_send = 0.0
    self.food_cache, self.food_cache_t = None, 0.0
    threading.Thread(target=self.receive_loop, daemon=True).start()
    self.create_timer(0.2, self.publish_status, callback_group=srv)
    for name, cb in [("set_lift", self.srv_set_lift), ("plan", self.srv_plan), ("prepare", self.srv_prepare), ("move_to_start", self.srv_move_to_start),
                     ("open_hand", self.srv_open), ("grasp", self.srv_grasp), ("start", self.srv_start),
                     ("stop", self.srv_stop)]:
      self.create_service(Trigger, f"~/{name}", cb, callback_group=srv)
    self.create_service(SetBool, "~/enable_commands", self.srv_enable, callback_group=srv)
    self.create_service(Trigger, "~/tare_tactile", self.srv_tare, callback_group=srv)
    self.tare_offset = None  # per finger F6 force offset (no contact)
    import collections
    self.tare_buf = collections.deque()  # (time, raw fingertip forces) of the last second
    self.tare_file = os.path.expanduser("~/.local/state/ai_worker/knife_policy/tactile_tare.json")
    try:  # survives node restarts while the hand holds the knife
      with open(self.tare_file) as f:
        saved = json.load(f)
      self.tare_offset = saved["offset"]
      self.get_logger().info(f"tactile tare from {self.tare_file} ({saved.get('date')})")
    except (FileNotFoundError, KeyError, ValueError):
      pass
    self.status = {"note": "shadow mode: no commands are sent"}
    self.get_logger().info("knife policy node up (shadow mode). Runner at udp %s:%d" % self.runner)

  # ------------------------------------------------------------- inputs
  def on_js(self, msg):
    now = time.monotonic()
    with self.lock:
      for i, n in enumerate(msg.name):
        pos = msg.position[i] if i < len(msg.position) else None
        vel = msg.velocity[i] if i < len(msg.velocity) else 0.0
        eff = msg.effort[i] if i < len(msg.effort) else 0.0
        self.js[n] = (pos, vel, eff, now)
    if now - self.last_send >= self.send_period:
      self.last_send = now
      self.send_meas()

  def on_food(self, msg):
    try:
      self.food_msg = json.loads(msg.data)
    except ValueError as e:
      self.get_logger().error(f"bad food estimate: {e}")

  def on_tactile(self, msg):
    try:
      self.tactile = (json.loads(msg.data), time.monotonic())
    except ValueError as e:
      self.get_logger().error(f"bad tactile message: {e}")

  def load_calibration(self):
    path = os.path.expanduser(self.gp("calibration_file"))
    try:
      with open(path) as f:
        calib = json.load(f)
      self.get_logger().info(f"calibration: {path}")
    except FileNotFoundError:
      calib = {}
      self.get_logger().warn(f"no calibration file {path}: tactile uses identity frames, no contact point")
    return calib

  def on_hand_tactile(self, msg):
    """Driver message (5 x [F6, contact point, age]) -> runner tactile in the training fingertip frame.

    tactile.force_R (3x3 per finger or one for all): sensor force -> MJCF fingertip body frame,
    tactile.force_scale: -> N, tactile.contact_R / contact_scale / contact_offset: contact point ->
    m in that frame (contact is zeroed until tactile.contact_calibrated is true)."""
    d = list(msg.data)
    if len(d) < 50:
      return
    tc = self.calib.get("tactile", {})
    eye = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    def per(key, default):
      v = tc.get(key, default)
      return v if isinstance(v, list) and len(v) == 5 and isinstance(v[0], list) and isinstance(v[0][0], list) \
        else [v] * 5
    fR, cR = per("force_R", eye), per("contact_R", eye)
    fs, cs = float(tc.get("force_scale", 1.0)), float(tc.get("contact_scale", 0.001))
    co = tc.get("contact_offset", [[0.0, 0.0, 0.0]] * 5)
    use_contact = bool(tc.get("contact_calibrated", False))
    mv = lambda M, v: [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]
    now_t = time.monotonic()
    self.tare_buf.append((now_t, [d[10 * k:10 * k + 3] for k in range(5)]))
    while self.tare_buf and now_t - self.tare_buf[0][0] > 1.0:
      self.tare_buf.popleft()
    off = self.tare_offset or [[0.0, 0.0, 0.0]] * 5
    forces, points, ages = [], [], []
    for k in range(5):
      row = list(d[10 * k:10 * k + 10])
      row[0:3] = [row[i] - off[k][i] for i in range(3)]
      ages.append(row[9])
      forces.append([fs * x for x in mv(fR[k], row[0:3])])
      if use_contact:
        p = mv(cR[k], row[6:9])
        points.append([cs * p[i] + co[k][i] for i in range(3)])
      else:
        points.append([0.0, 0.0, 0.0])
    if any(a < 0 or a > float(self.gp("tactile_max_age")) or not math.isfinite(a) for a in ages):
      self.status["tactile_hw"] = f"stale (ages {[round(a, 2) for a in ages]})"
      return
    self.status["tactile_hw"] = "ok" + ("" if tc else " (uncalibrated)") + \
      ("" if self.tare_offset else " (not tared)")
    self.tactile = ({"tip_force": forces, "tip_pos": points, "skin": [0.0] * 11}, time.monotonic())

  def on_depth(self, group, m):
    import base64
    import numpy as np
    z = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
    mm = np.clip(np.nan_to_num(z) * 1000.0, 0, 65535).astype(np.uint16)
    with self.lock:
      self.depth_new[group] = {"shape": [int(m.height), int(m.width)],
                               "mm": base64.b64encode(mm.tobytes()).decode()}

  def food(self):
    if self.food_msg:
      return self.food_msg
    c, h = list(self.gp("food_c")), list(self.gp("food_h"))
    if len(c) == 3 and len(h) == 3:
      return {"c": c, "h": h, "yaw": float(self.gp("food_yaw"))}
    return None

  def fresh(self, names):
    now = time.monotonic()
    tmo = self.feedback_timeout
    with self.lock:
      missing = [n for n in names if n not in self.js or now - self.js[n][3] > tmo or self.js[n][0] is None]
    return missing

  # --------------------------------------------------------------- loop
  def watchdog(self):
    # runner silent while an episode runs: hold now (the arm otherwise keeps moving to the last
    # command, which leads the measurement by up to ~0.3 rad because the arm lags ~0.4 s)
    if self.running and not self.held and \
        time.monotonic() - self.last_targets_time > self.reply_timeout:
      self.get_logger().error("no answer from the runner: holding the arm, episode aborted")
      self.hold()
      self.held = True
      self.aborted_episode = self.status.get("episode")
      self.running = False
      self.send({"type": "cmd", "cmd": "stop"})
    if self.running and self.fresh(ARM + FINGERS):  # /joint_states stopped: on_js does not run
      self.send({"type": "cmd", "cmd": "stop"})
      self.hold()

  def send_meas(self):
    missing = self.fresh(ARM + FINGERS)
    if missing:
      self.status["feedback"] = f"missing / stale: {missing[:4]}{'...' if len(missing) > 4 else ''}"
      if self.running:
        self.send({"type": "cmd", "cmd": "stop"})
        self.hold()
      return
    self.status["feedback"] = "ok"
    with self.lock:
      joints = {n: [v[0], v[1], v[2]] for n, v in self.js.items() if n in SENT}
    tac = None
    if self.tactile and time.monotonic() - self.tactile[1] < 0.1:
      tac = self.tactile[0]
    now = time.monotonic()
    if now - self.food_cache_t > 0.5:  # parameters are slow to read
      self.food_cache, self.food_cache_t = self.food(), now
    with self.lock:
      depth, self.depth_new = (self.depth_new or None), {}
    self.send({"type": "meas", "t": now, "joints": joints, "food": self.food_cache, "tactile": tac,
               "depth": depth})

  def send(self, msg):
    self.sock.sendto(json.dumps(msg).encode(), self.runner)

  def receive_loop(self):
    while rclpy.ok():
      try:
        data, _ = self.sock.recvfrom(65535)
      except (socket.timeout, OSError):
        continue
      msg = json.loads(data.decode())
      if msg.get("type") == "targets":
        self.on_targets(msg)
      elif msg.get("type") == "reply":
        with self.reply_event:
          self.replies[msg["cmd"]] = msg
          self.reply_event.notify_all()

  def on_targets(self, msg):
    if self.aborted_episode is not None and msg.get("episode") == self.aborted_episode:
      return  # stale answers of an episode this node already stopped
    was = self.running
    self.running = bool(msg.get("running"))
    self.last_targets_time = time.monotonic()
    if self.running and "arm" in msg:
      self.held = False
    self.status.update(episode=msg.get("episode"), running=self.running, policy=msg.get("status"),
                       safety=msg.get("safety"), tactile=msg.get("tactile"))
    if "arm" in msg:
      self.last_targets = msg["arm"]
      self.last_fingers = msg["fingers"]
      if self.commands_enabled:
        self.publish_arm(msg["arm"], float(self.gp("trajectory_time")))
        self.publish_hand(msg["fingers"], float(self.gp("finger_trajectory_time")))
    if was and not self.running:
      self.get_logger().warn(f"episode ended: {msg.get('status')}")
      self.hold()
      self.held = True

  def publish_arm(self, q, t):
    self.arm_pub.publish(JointTrajectory(joint_names=ARM, points=[
      JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=_dur(t))]))

  def publish_hand(self, q, t):
    self.hand_pub.publish(JointTrajectory(joint_names=FINGERS, points=[
      JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=_dur(t))]))

  def hold(self):
    """Arm: hold the measured pose. Fingers: keep the last grasp target (never drop the knife)."""
    if not self.commands_enabled:
      return
    with self.lock:
      q = [self.js[n][0] for n in ARM if n in self.js]
    if len(q) == 7:
      self.publish_arm(q, 0.2)
    if self.last_fingers is not None:
      self.publish_hand(self.last_fingers, 0.2)

  def publish_status(self):
    st = dict(self.status, commands_enabled=self.commands_enabled, food=self.food(),
              entry=(self.report or {}).get("entry"), warnings=(self.report or {}).get("warnings"))
    self.status_pub.publish(String(data=json.dumps(st)))

  # ----------------------------------------------------------- services
  def call_runner(self, cmd, timeout=2.0, **kw):
    with self.reply_event:
      self.replies.pop(cmd, None)
    self.send({"type": "cmd", "cmd": cmd, **kw})
    end = time.monotonic() + timeout
    with self.reply_event:
      while cmd not in self.replies:
        left = end - time.monotonic()
        if left <= 0:
          return {"ok": False, "message": "runner did not answer (is knife_policy_runner running?)"}
        self.reply_event.wait(left)
      return self.replies.pop(cmd)

  def srv_tare(self, req, res):
    """Fingertip force zero offsets: average of the LAST second, which must have had NOTHING touching
    the fingertips (open the hand, wait 1 s, then call). No sleeping: single-threaded executor."""
    buf = [b for _, b in list(self.tare_buf)]
    if len(buf) < 10:
      res.success, res.message = False, f"only {len(buf)} tactile messages in 1 s"
      return res
    n = len(buf)
    self.tare_offset = [[sum(b[k][i] for b in buf) / n for i in range(3)] for k in range(5)]
    os.makedirs(os.path.dirname(self.tare_file), exist_ok=True)
    with open(self.tare_file, "w") as f:
      json.dump({"offset": self.tare_offset, "date": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
    res.success = True
    res.message = "tactile offsets [N]: " + json.dumps([[round(v, 3) for v in o] for o in self.tare_offset])
    return res

  def srv_enable(self, req, res):
    if req.data and self.fresh(ARM + FINGERS):
      res.success, res.message = False, "joint feedback missing; not enabling"
      return res
    self.commands_enabled = bool(req.data)
    self.status["note"] = "COMMANDS ENABLED" if req.data else "shadow mode: no commands are sent"
    self.get_logger().warn(self.status["note"])
    if not req.data and self.running:
      self.call_runner("stop")
    res.success, res.message = True, self.status["note"]
    return res

  def srv_plan(self, req, res):
    r = self.call_runner("plan", board_top_floor=float(self.gp("board_top_floor")))
    if r.get("ok"):
      self.report = r
    res.success, res.message = bool(r.get("ok")), r.get("message", "")
    return res

  def srv_prepare(self, req, res):
    plan = self.report if (self.report or {}).get("lib_id") else None
    # the plan's entry goes along, so a runner restarted with another export (comparison runs) keeps it
    r = self.call_runner("prepare", **({"entry": plan["entry"], "lib_id": plan["lib_id"]} if plan else {}))
    if r.get("ok"):
      self.prepare_report = r  # keep self.report (the plan: arm_q, lift_target)
      if not self.report:
        self.report = r
    res.success, res.message = bool(r.get("ok")), r.get("message", "")
    return res

  def _need_enabled(self, res):
    if not self.commands_enabled:
      res.success, res.message = False, "commands disabled (shadow mode): call ~/enable_commands true first"
      return True
    if self.running:
      res.success, res.message = False, "an episode is running"
      return True
    return False

  def joints_now(self):
    with self.lock:
      return {n: v[0] for n, v in self.js.items() if v[0] is not None}

  def clear_path(self, q_from, q_to):
    from ffw_teleop.knife_kinematics import path_clearance
    d, where = path_clearance(self.fk, q_from, q_to)
    ok = d >= float(self.gp("min_cart_clearance"))
    return ok, f"cart clearance {d * 100:.1f} cm at {where[0]} (path {where[1]:.2f})"

  def srv_set_lift(self, req, res):
    """Move the lift to the planned lift_target (<= max_lift_speed), only if both arms stay clear."""
    if self._need_enabled(res):
      return res
    if not self.report or "lift_target" not in self.report:
      res.success, res.message = False, "call ~/plan first"
      return res
    q0 = self.joints_now()
    target = float(self.report["lift_target"])
    if not -0.5 <= target <= 0.0:
      res.success, res.message = False, f"lift target {target} out of range"
      return res
    q1 = dict(q0, lift_joint=target)
    ok, text = self.clear_path(q0, q1)
    if not ok:
      res.success, res.message = False, "NOT moving the lift: " + text
      return res
    t = max(5.0, abs(target - q0["lift_joint"]) / float(self.gp("max_lift_speed")))
    if not self.lift_client.wait_for_server(timeout_sec=2.0):
      res.success, res.message = False, "lift action server not available"
      return res
    goal = self.FJT.Goal(trajectory=JointTrajectory(joint_names=["lift_joint"], points=[
      JointTrajectoryPoint(positions=[target], velocities=[0.0], time_from_start=_dur(t))]))
    self.lift_client.send_goal_async(goal)
    res.success, res.message = True, f"lift {q0['lift_joint']:.3f} -> {target:.3f} over {t:.1f} s; {text}"
    return res

  def srv_move_to_start(self, req, res):
    if self._need_enabled(res):
      return res
    if not self.report:
      res.success, res.message = False, "call ~/plan first"
      return res
    with self.lock:
      q0 = [self.js[n][0] for n in ARM]
    q1 = self.report["arm_q"]
    jn = self.joints_now()
    ok, text = self.clear_path(jn, dict(jn, **dict(zip(ARM, q1))))
    if not ok:
      res.success, res.message = False, "NOT moving the arm: " + text
      return res
    dmax = max(abs(a - b) for a, b in zip(q0, q1))
    t = max(float(self.gp("min_start_time")), dmax / float(self.gp("max_start_speed")))
    self.publish_arm(q1, t)
    res.success, res.message = True, f"moving the arm to entry {self.report['entry']} over {t:.1f} s; {text}"
    return res

  def _fingers(self, key, res, t=2.0):
    if self._need_enabled(res):
      return res
    q = (self.report or {}).get(key)
    if q is None:
      res.success, res.message = False, "call ~/prepare first"
      return res
    self.last_fingers = q
    self.publish_hand(q, t)
    res.success, res.message = True, f"fingers -> {key} over {t:.1f} s"
    return res

  def srv_open(self, req, res):
    return self._fingers("fingers_pre", res)

  def srv_grasp(self, req, res):
    return self._fingers("fingers_closed", res)

  def srv_start(self, req, res):
    if self.running:
      res.success, res.message = False, "already running"
      return res
    pr = self.prepare_report
    if pr is not None and pr.get("warnings") and bool(self.gp("allow_placement_warnings")):
      self.get_logger().warn("starting despite placement warnings: " + "; ".join(pr["warnings"]))
    elif pr is None or pr.get("warnings"):
      res.success = False
      res.message = ("call ~/prepare first" if pr is None else
                     "placement check has warnings, not starting: " + "; ".join(pr["warnings"]))
      return res
    r = self.call_runner("start", thick_mm=float(self.gp("thick_mm")))
    res.success, res.message = bool(r.get("ok")), r.get("message", "")
    if res.success and not self.commands_enabled:
      res.message += " (shadow mode: targets are not sent)"
    return res

  def srv_stop(self, req, res):
    r = self.call_runner("stop")
    self.hold()
    res.success, res.message = True, r.get("message", "stopped")
    return res


def main():
  rclpy.init()
  node = KnifePolicyRos()
  # Single-threaded: the multi-threaded executor rebuilt its wait set on every 100 Hz message and
  # used a full core. Nothing here blocks for long (runner answers come from a socket thread).
  from rclpy.executors import SingleThreadedExecutor
  ex = SingleThreadedExecutor()
  ex.add_node(node)
  try:
    ex.spin()
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
  main()
