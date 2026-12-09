"""Depth images for the depth-image knife student, from the robot's cameras (system Python, rclpy).

The policy was trained on 80 x 60 planar depth images (metres, invalid = 0) rendered from virtual cameras
fixed to head_link2 (ZED Mini) and arm_r_link7 (RealSense D405) of the training model, with their own
field of view (meta["depth"]["compiled"] / ["cameras"]). The real cameras have other intrinsics,
resolutions and mounts, so every real depth frame is turned into 3-D points (camera_info + TF), and
the points are re-rendered (z-buffer) from the virtual camera of the training model. Mount differences
of a few cm and the different field of view are absorbed this way; what the real camera cannot see
stays 0 (training had dropout and holes too).

  /zed/zed_node/depth/depth_registered (32FC1, m)                -> /knife_policy/depth/head  (32FC1 80x60)
  /camera_right/camera_right/depth/image_rect_raw (16UC1, mm)    -> /knife_policy/depth/wrist (32FC1 80x60)

The training model's head_link2 / arm_r_link7 frames match the live URDF's (4 mm / 0 mm), so the virtual
cameras are placed on the URDF links through TF. The real optical frames are not connected to the robot's
TF tree on this robot (the ZED depth header has no frame, the RealSense tree starts at camera_right_link), so
they are composed here: TF base_link <- head_link2 / arm_r_link7, the fixed mounts of the live URDF
(head_link2 -> zed_left_camera_optical_frame, arm_r_link7 -> camera_right_link), and for the RealSense its
own camera_right_link -> camera_right_depth_optical_frame (TF from the driver, the standard optical rotation
when absent). The head must be at the training angles
(head_joint1 0.68, head_joint2 -0.15) for the head image to look like training.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time

import numpy as np

from ffw_teleop.knife_kinematics import R_to_quat_wxyz, T_of, quat_wxyz_to_R


def virtual_camera_rays(fovy_deg, width, height):
  """Pixel layout of the training camera (MuJoCo: looks along -z, x right, y up, row 0 = top)."""
  return math.tan(math.radians(fovy_deg) / 2), width, height


def reproject(depth, K, T_base_optical, T_base_vcam, fovy_deg, width=80, height=60, rng=(0.1, 3.0),
              step=None, max_points=40000):
  """Real depth image -> planar depth of the virtual training camera.

  depth: [h, w] metres (invalid 0 / nan), K: 3x3 intrinsics of that image (OpenCV optical frame:
  x right, y down, z forward), T_base_optical: 4x4 pose of the optical frame, T_base_vcam: 4x4 pose of
  the virtual MuJoCo camera (looks along -z). Returns [height, width] float32, 0 = no point."""
  h, w = depth.shape
  if step is None:
    step = max(1, int(math.ceil(math.sqrt(h * w / max_points))))
  vs, us = np.mgrid[0:h:step, 0:w:step]
  z = depth[::step, ::step]
  ok = np.isfinite(z) & (z > 0)
  z, us, vs = z[ok], us[ok].astype(np.float64), vs[ok].astype(np.float64)
  fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
  p = np.stack([(us - cx) / fx * z, (vs - cy) / fy * z, z], 1)
  T = np.linalg.inv(T_base_vcam) @ T_base_optical  # optical -> virtual camera
  pc = p @ T[:3, :3].T + T[:3, 3]
  d = -pc[:, 2]  # planar depth along the virtual optical axis
  front = d > 1e-3
  pc, d = pc[front], d[front]
  th = math.tan(math.radians(fovy_deg) / 2)
  xn, yn = pc[:, 0] / d, pc[:, 1] / d
  u = np.floor((xn / (th * width / height) + 1) / 2 * width).astype(int)
  v = np.floor((1 - yn / th) / 2 * height).astype(int)
  inside = (u >= 0) & (u < width) & (v >= 0) & (v < height) & (d > rng[0]) & (d < rng[1])
  out = np.full(height * width, np.inf)
  np.minimum.at(out, v[inside] * width + u[inside], d[inside])
  out = out.reshape(height, width)
  return np.where(np.isfinite(out), out, 0.0).astype(np.float32)


def vcam_offset(meta, group):
  """Pose of the virtual camera in its parent body (MuJoCo camera frame) and its field of view."""
  cc = meta["depth"]["compiled"][group]
  return cc["parent_body"].split("/")[-1], T_of(np.array(cc["pos"]), quat_wxyz_to_R(cc["quat_wxyz"])), \
    float(cc["fovy_deg"]), tuple(meta["depth"]["cameras"][group]["range"])


def image_to_array(msg):
  """sensor_msgs/Image (32FC1 m or 16UC1 mm) -> float metres, without cv_bridge."""
  if msg.encoding in ("32FC1",):
    a = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
    return a.astype(np.float64)
  if msg.encoding in ("16UC1", "mono16"):
    a = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
    return a.astype(np.float64) / 1000.0
  raise ValueError(f"unsupported depth encoding {msg.encoding}")


def main():
  import rclpy
  from rclpy.node import Node
  from rclpy.qos import qos_profile_sensor_data
  from rclpy.time import Time
  from sensor_msgs.msg import CameraInfo, Image
  from tf2_ros import Buffer, TransformListener

  class DepthBridge(Node):
    def __init__(self):
      super().__init__("knife_depth_bridge")
      p = self.declare_parameter
      p("export", os.path.expanduser("~/knife_policies/knife_tall_lag_handle3_depth_student"))
      p("base_frame", "base_link")
      p("head_depth", "/zed/zed_node/depth/depth_registered")
      p("head_info", "/zed/zed_node/depth/camera_info")
      p("wrist_depth", "/camera_right/camera_right/depth/image_rect_raw")
      p("wrist_info", "/camera_right/camera_right/depth/camera_info")
      p("max_rate", 15.0)
      p("urdf", os.path.expanduser("~/.cache/ai_worker/vr_preview/robot.urdf"))
      gp = lambda n: self.get_parameter(n).value
      self.meta = json.load(open(os.path.join(gp("export"), "meta.json")))
      from ffw_teleop.knife_kinematics import T_inv, UrdfFK
      fk = UrdfFK(gp("urdf"))
      fixed = lambda a, b: T_inv(fk.fk(a, {})) @ fk.fk(b, {})  # mount between two links (fixed joints)
      # (link in the robot TF tree, fixed mount to the frame the driver's optical frame hangs from, driver frame)
      self.real_mount = {"head": ("head_link2", fixed("head_link2", "zed_left_camera_optical_frame"), None),
                         "wrist": ("arm_r_link7", fixed("arm_r_link7", "camera_right_link"),
                                   ("camera_right_link", "camera_right_depth_optical_frame"))}
      # standard optical rotation (x right, y down, z forward) of a camera link (x forward, y left, z up)
      self.optical = T_of(np.zeros(3), quat_wxyz_to_R([0.5, -0.5, 0.5, -0.5]))
      self.base = gp("base_frame")
      self.tf = Buffer()
      self.tfl = TransformListener(self.tf, self)
      self.cams = {}
      for key, group in (("head", "depth_head"), ("wrist", "depth_wrist")):
        parent, T_off, fovy, rng = vcam_offset(self.meta, group)
        C, H, W = self.meta["depth"]["image_shapes"][self.meta["depth"]["groups"].index(group)]
        self.cams[key] = dict(group=group, parent=parent, T_off=T_off, fovy=fovy, rng=rng, H=H, W=W, K=None,
                              last=0.0, n=0, pub=self.create_publisher(Image, f"/knife_policy/depth/{key}", 2))
        self.create_subscription(CameraInfo, gp(f"{key}_info"), lambda m, k=key: self.on_info(k, m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, gp(f"{key}_depth"), lambda m, k=key: self.on_depth(k, m),
                                 qos_profile_sensor_data)
      self.period = 1.0 / float(gp("max_rate"))
      self.create_timer(5.0, self.report)
      self.get_logger().info(f"depth bridge for {gp('export')}: virtual cameras on "
                             f"{[c['parent'] for c in self.cams.values()]}")

    def on_info(self, key, m):
      self.cams[key]["K"] = np.array(m.k, float).reshape(3, 3)

    def lookup(self, frame, stamp):
      try:
        t = self.tf.lookup_transform(self.base, frame, stamp)
      except Exception:  # noqa: BLE001  (fall back to the latest transform)
        t = self.tf.lookup_transform(self.base, frame, Time())
      q = t.transform.rotation
      p = t.transform.translation
      return T_of(np.array([p.x, p.y, p.z]), quat_wxyz_to_R([q.w, q.x, q.y, q.z]))

    def on_depth(self, key, m):
      c = self.cams[key]
      now = time.monotonic()
      if c["K"] is None or now - c["last"] < self.period:
        return
      c["last"] = now
      try:
        stamp = Time.from_msg(m.header.stamp)
        link, mount, drv = self.real_mount[key]
        T_link = self.lookup(link, stamp) if link == c["parent"] else None
        T_opt = (T_link if T_link is not None else self.lookup(link, stamp)) @ mount
        if drv is not None:
          try:
            t = self.tf.lookup_transform(drv[0], drv[1], Time()).transform
            T_opt = T_opt @ T_of(np.array([t.translation.x, t.translation.y, t.translation.z]),
                                 quat_wxyz_to_R([t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z]))
          except Exception:  # noqa: BLE001
            T_opt = T_opt @ self.optical
        T_v = (T_link if T_link is not None else self.lookup(c["parent"], stamp)) @ c["T_off"]
        img = reproject(image_to_array(m), c["K"], T_opt, T_v, c["fovy"], c["W"], c["H"], c["rng"])
      except Exception as e:  # noqa: BLE001
        self.get_logger().warn(f"{key}: {e}", throttle_duration_sec=5.0)
        return
      out = Image()
      out.header = m.header
      out.header.frame_id = c["parent"]
      out.height, out.width, out.encoding, out.is_bigendian = c["H"], c["W"], "32FC1", 0
      out.step = 4 * c["W"]
      out.data = img.astype(np.float32).tobytes()
      c["pub"].publish(out)
      c["n"] += 1
      c["valid"] = float(np.mean(img > 0))

    def report(self):
      self.get_logger().info(" | ".join(f"{k}: {c['n']} frames, valid {100 * c.get('valid', 0):.0f}%"
                                        for k, c in self.cams.items()))

  rclpy.init(args=sys.argv)
  node = DepthBridge()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
  main()
