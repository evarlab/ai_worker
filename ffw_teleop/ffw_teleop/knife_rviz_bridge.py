"""ROS 2 side of the knife policy visualisation: UDP frames (knife_sim_stream.py, or the real-robot
policy runner's shadow output) -> /joint_states, a TF base_link -> knife_world and RViz markers.

System Python (rclpy). Publishes nothing that drives hardware; run it in an isolated domain.

The policy works in the training MJCF, whose kinematics differ from the live URDF (torso +25.4 mm
in x, the hand 26.9 mm further from arm_r_link7, base_link 0.15 m above the MJCF world). The scene
is therefore anchored at the hand: at the start of every episode
  T(base_link <- knife_world) = T_urdf(base_link <- hand)(q) * inv(T_mj(world <- hand))
and the knife is drawn in the hand frame, so it sits in the RViz hand exactly as in the simulator.
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from ffw_teleop.knife_kinematics import R_to_quat_wxyz, T_inv, T_of, UrdfFK, axis_angle_R, quat_wxyz_to_R

WORLD = "knife_world"


def _T(pose):
  return T_of(np.array(pose["p"]), quat_wxyz_to_R(pose["q"]))


def _set_pose(msg_pose, T):
  q = R_to_quat_wxyz(T[:3, :3])
  msg_pose.position.x, msg_pose.position.y, msg_pose.position.z = (float(v) for v in T[:3, 3])
  msg_pose.orientation.w, msg_pose.orientation.x, msg_pose.orientation.y, msg_pose.orientation.z = (
    float(v) for v in q)


def _color(r, g, b, a=1.0):
  return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class KnifeRvizBridge(Node):
  def __init__(self, args):
    super().__init__("knife_rviz_bridge")
    self.args = args
    self.fk = UrdfFK(args.urdf)
    self.hand_link = "right_hand_C_MC"
    self.js_pub = None if args.no_joint_states else self.create_publisher(JointState, args.joint_states_topic, 10)
    self.last_markers = 0.0
    self.mk_pub = self.create_publisher(MarkerArray, "/knife_policy/markers", 10)
    self.tf_static = StaticTransformBroadcaster(self)
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.bind(("127.0.0.1", args.port))
    self.sock.setblocking(False)
    self.scene = None
    self.scene_path = Path(args.scene_json).expanduser()
    self.scene_mtime = None
    self.episode = None
    self.T_base_world = None
    self.last_rx = 0.0
    self.create_timer(0.01, self.poll)
    self.get_logger().info(f"listening on udp 127.0.0.1:{args.port}; URDF {args.urdf}")

  # ---------------------------------------------------------------- scene
  def load_scene(self):
    try:
      mt = self.scene_path.stat().st_mtime
    except FileNotFoundError:
      return
    if mt != self.scene_mtime:
      self.scene = json.loads(self.scene_path.read_text())
      self.scene_mtime = mt
      self.get_logger().info(f"scene loaded ({self.scene.get('kind')}: {self.scene.get('export')})")

  # ---------------------------------------------------------------- loop
  def poll(self):
    frame = None
    while True:
      try:
        data, _ = self.sock.recvfrom(65535)
      except BlockingIOError:
        break
      frame = json.loads(data.decode())
    if frame is None:
      return
    self.last_rx = time.monotonic()
    self.load_scene()
    self.on_frame(frame)

  def on_frame(self, f):
    now = self.get_clock().now().to_msg()
    q = {n: 0.0 for n in self.fk.movable}
    q.update(f["joints"])
    js = JointState()
    js.header.stamp = now
    js.name = list(q.keys())
    js.position = [float(v) for v in q.values()]
    if self.js_pub is not None:
      self.js_pub.publish(js)

    T_hand_mj = _T(f["hand_mj"])
    if f.get("episode") != self.episode or self.T_base_world is None or self.args.anchor_every_frame:
      self.episode = f.get("episode")
      T_base_hand = self.fk.fk(self.hand_link, q)
      self.T_base_world = T_base_hand @ T_inv(T_hand_mj)
      tf = TransformStamped()
      tf.header.stamp = now
      tf.header.frame_id = "base_link"
      tf.child_frame_id = WORLD
      tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (
        float(v) for v in self.T_base_world[:3, 3])
      qw = R_to_quat_wxyz(self.T_base_world[:3, :3])
      tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = (
        float(v) for v in qw)
      self.tf_static.sendTransform(tf)
    if time.monotonic() - self.last_markers >= 1.0 / self.args.marker_rate:
      self.last_markers = time.monotonic()
      self.mk_pub.publish(self.markers(f, now, T_hand_mj))

  # ------------------------------------------------------------- markers
  def _marker(self, ns, mid, mtype, frame, now):
    m = Marker()
    m.header.frame_id = frame
    m.header.stamp = now
    m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
    m.pose.orientation.w = 1.0
    m.frame_locked = True
    return m

  def markers(self, f, now, T_hand_mj):
    out = MarkerArray()
    # knife, in the hand frame (relative pose from the simulator)
    if self.scene and "knife" in f:
      T_hk = T_inv(T_hand_mj) @ _T(f["knife"])
      for i, g in enumerate(self.scene["knife"]):
        Tg = T_hk @ T_of(np.array(g["pos"]), quat_wxyz_to_R(g["quat"]))
        if "vert" in g:
          m = self._marker("knife", i, Marker.TRIANGLE_LIST, self.hand_link, now)
          v = np.array(g["vert"])
          for face in g["face"]:
            for idx in face:
              m.points.append(Point(x=float(v[idx][0]), y=float(v[idx][1]), z=float(v[idx][2])))
          m.scale.x = m.scale.y = m.scale.z = 1.0
        elif g["type"] == 6:  # box
          m = self._marker("knife", i, Marker.CUBE, self.hand_link, now)
          m.scale.x, m.scale.y, m.scale.z = (2 * s for s in g["size"])
        elif g["type"] == 5:  # cylinder
          m = self._marker("knife", i, Marker.CYLINDER, self.hand_link, now)
          m.scale.x = m.scale.y = 2 * g["size"][0]
          m.scale.z = 2 * g["size"][1]
        else:
          continue
        _set_pose(m.pose, Tg)
        m.color = _color(*g["rgba"])
        out.markers.append(m)
    if "food" not in f:
      return out
    # cutting board / table top
    fd = f["food"]
    bz = f["board_z"]
    m = self._marker("scene", 0, Marker.CUBE, WORLD, now)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = 0.62, 0.0, bz - 0.02
    m.scale.x, m.scale.y, m.scale.z = 0.6, 1.0, 0.04
    m.color = _color(0.86, 0.84, 0.78, 1.0)
    out.markers.append(m)
    # food (box or round), with the kerf drawn as dark columns
    c, h, yaw = np.array(fd["c"]), np.array(fd["h"]), fd["yaw"]
    Rf = axis_angle_R([0, 0, 1], yaw)
    if fd["round"]:
      m = self._marker("scene", 1, Marker.CYLINDER, WORLD, now)
      m.scale.x = m.scale.y = 2 * h[2]
      m.scale.z = 2 * h[1]
      _set_pose(m.pose, T_of(c, Rf @ axis_angle_R([1, 0, 0], np.pi / 2)))
    else:
      m = self._marker("scene", 1, Marker.CUBE, WORLD, now)
      m.scale.x, m.scale.y, m.scale.z = 2 * h[0], 2 * h[1], 2 * h[2]
      _set_pose(m.pose, T_of(c, Rf))
    m.color = _color(*fd["rgb"], 0.95)
    out.markers.append(m)
    cut = f.get("cut", {})
    frac = np.array(cut.get("fraction", []))
    if frac.size and cut.get("in_food"):
      nb = frac.size
      for i, fr in enumerate(frac):
        if fr <= 0.01:
          continue
        x = (-1 + (2 * i + 1) / nb) * h[0]
        colh = 2 * h[2] * (np.sqrt(max(0.0, 1 - (x / h[0]) ** 2)) if fd["round"] else 1.0)
        dz = fr * colh
        top = c[2] - h[2] + colh if not fd["round"] else c[2] + colh / 2
        p_local = np.array([x, cut.get("kerf_y", 0.0), 0.0])
        p = c + Rf @ p_local
        p[2] = top - dz / 2
        m = self._marker("kerf", i, Marker.CUBE, WORLD, now)
        m.scale.x, m.scale.y, m.scale.z = 2 * h[0] / nb, 0.002, dz
        _set_pose(m.pose, T_of(p, Rf))
        m.color = _color(0.1, 0.02, 0.0, 1.0)
        out.markers.append(m)
    else:
      d = self._marker("kerf", 0, Marker.CUBE, WORLD, now)
      d.action = Marker.DELETEALL
      out.markers.insert(0, d)
    # hand target of the IK (MJCF hand pose) as a small axis triad
    if "hand_target" in f:
      Tt = _T(f["hand_target"])
      for k, col in enumerate([(1, 0, 0), (0, 1, 0), (0, 0, 1)]):
        m = self._marker("hand_target", k, Marker.ARROW, WORLD, now)
        p0 = Tt[:3, 3]
        p1 = p0 + 0.05 * Tt[:3, k]
        m.points = [Point(x=float(p0[0]), y=float(p0[1]), z=float(p0[2])),
                    Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2]))]
        m.scale.x, m.scale.y, m.scale.z = 0.004, 0.008, 0.01
        m.color = _color(*col, 0.6)
        out.markers.append(m)
    # status text (one marker per line; RViz centres multi-line text badly)
    th = f.get("thick_mm")
    lines = [f"ep {f.get('episode')} {fd.get('name', '')}: {f.get('status')}  t={f.get('t', 0):.2f}s",
             f"cmd {f.get('thick_cmd_mm', 0):.1f} mm" + (f" / slice {th:.1f} mm" if th is not None else ""),
             f"cut {100 * float(frac.mean()) if frac.size else 0:.0f}%  F {f.get('cut_force', 0):.1f} N  "
             f"board {f.get('board_force', 0):.1f} N"]
    for i, line in enumerate(lines):
      m = self._marker("status", i, Marker.TEXT_VIEW_FACING, WORLD, now)
      m.pose.position.x, m.pose.position.y = c[0], c[1]
      m.pose.position.z = c[2] + 0.22 - 0.022 * i
      m.scale.z = 0.016
      m.text = line.replace("  ", " ").replace(" ", "_")  # RViz2 spreads words apart at spaces
      m.color = _color(1, 1, 1, 1)
      out.markers.append(m)
    return out


def main(argv=None):
  ap = argparse.ArgumentParser()
  ap.add_argument("--urdf", default=str(Path.home() / ".cache/ai_worker/vr_preview/robot.urdf"))
  ap.add_argument("--port", type=int, default=47611)
  ap.add_argument("--scene-json", default=str(Path.home() / ".cache/ai_worker/knife_sim/scene.json"))
  ap.add_argument("--joint-states-topic", default="/joint_states")
  ap.add_argument("--anchor-every-frame", action="store_true")
  ap.add_argument("--no-joint-states", action="store_true",
                  help="real robot: the robot publishes /joint_states itself; only draw markers")
  ap.add_argument("--marker-rate", type=float, default=20.0)
  args, ros_args = ap.parse_known_args(argv if argv is not None else sys.argv[1:])
  rclpy.init(args=[sys.argv[0], *ros_args])
  node = KnifeRvizBridge(args)
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
  main()
