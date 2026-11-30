"""Numpy-only helpers shared by the knife policy tools: quaternions and URDF forward kinematics.

Works with the system Python (ROS Jazzy) and the mjlab venv alike (no scipy dependency).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np


def quat_wxyz_to_R(q):
  w, x, y, z = (float(v) for v in q)
  n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
  w, x, y, z = w / n, x / n, y / n, z / n
  return np.array([
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ])


def R_to_quat_wxyz(Rm):
  Rm = np.asarray(Rm, float)
  t = np.trace(Rm)
  if t > 0:
    s = math.sqrt(t + 1.0) * 2
    q = [0.25 * s, (Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s, (Rm[1, 0] - Rm[0, 1]) / s]
  elif Rm[0, 0] > Rm[1, 1] and Rm[0, 0] > Rm[2, 2]:
    s = math.sqrt(1.0 + Rm[0, 0] - Rm[1, 1] - Rm[2, 2]) * 2
    q = [(Rm[2, 1] - Rm[1, 2]) / s, 0.25 * s, (Rm[0, 1] + Rm[1, 0]) / s, (Rm[0, 2] + Rm[2, 0]) / s]
  elif Rm[1, 1] > Rm[2, 2]:
    s = math.sqrt(1.0 + Rm[1, 1] - Rm[0, 0] - Rm[2, 2]) * 2
    q = [(Rm[0, 2] - Rm[2, 0]) / s, (Rm[0, 1] + Rm[1, 0]) / s, 0.25 * s, (Rm[1, 2] + Rm[2, 1]) / s]
  else:
    s = math.sqrt(1.0 + Rm[2, 2] - Rm[0, 0] - Rm[1, 1]) * 2
    q = [(Rm[1, 0] - Rm[0, 1]) / s, (Rm[0, 2] + Rm[2, 0]) / s, (Rm[1, 2] + Rm[2, 1]) / s, 0.25 * s]
  q = np.array(q)
  return q if q[0] >= 0 else -q


def axis_angle_R(axis, angle):
  a = np.asarray(axis, float)
  n = np.linalg.norm(a)
  if n < 1e-12 or abs(angle) < 1e-15:
    return np.eye(3)
  a = a / n
  K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
  return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def rpy_R(r, p, y):
  return axis_angle_R([0, 0, 1], y) @ axis_angle_R([0, 1, 0], p) @ axis_angle_R([1, 0, 0], r)


def T_of(p, Rm):
  T = np.eye(4)
  T[:3, :3] = Rm
  T[:3, 3] = p
  return T


def T_inv(T):
  Ti = np.eye(4)
  Ti[:3, :3] = T[:3, :3].T
  Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
  return Ti


class UrdfFK:
  """Forward kinematics of a URDF (fixed / revolute / continuous / prismatic joints)."""

  def __init__(self, path_or_xml: str):
    text = path_or_xml if path_or_xml.lstrip().startswith("<") else open(path_or_xml).read()
    root = ET.fromstring(text)
    self.by_child = {}
    self.movable = []
    for j in root.findall("joint"):
      o = j.find("origin")
      xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
      rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
      ax = j.find("axis")
      axis = [float(v) for v in ax.get("xyz").split()] if ax is not None else [1.0, 0.0, 0.0]
      d = {"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
           "child": j.find("child").get("link"), "T": T_of(np.array(xyz), rpy_R(*rpy)),
           "axis": np.array(axis)}
      self.by_child[d["child"]] = d
      if d["type"] in ("revolute", "continuous", "prismatic"):
        self.movable.append(d["name"])

  def fk(self, link: str, q: dict, root: str = "base_link"):
    chain = []
    while link != root:
      d = self.by_child[link]
      chain.append(d)
      link = d["parent"]
    T = np.eye(4)
    for d in reversed(chain):
      M = np.eye(4)
      v = float(q.get(d["name"], 0.0))
      if d["type"] in ("revolute", "continuous"):
        M[:3, :3] = axis_angle_R(d["axis"], v)
      elif d["type"] == "prismatic":
        M[:3, 3] = d["axis"] * v
      T = T @ d["T"] @ M
    return T


# Cart (base_link and the parts fixed to it) as a box in base_link, from the live URDF meshes.
CART_BOX = ((-0.41, -0.31, 0.0), (0.23, 0.31, 0.68))


def box_distance(p, box=CART_BOX):
  lo, hi = np.array(box[0]), np.array(box[1])
  d = np.maximum(lo - p, 0) + np.maximum(p - hi, 0)
  if np.any(d > 0):
    return float(np.linalg.norm(d))
  return -float(np.min(np.minimum(p - lo, hi - p)))  # inside: negative depth


def arm_links(fk):
  return [c for c in fk.by_child if (c.startswith(("arm_l_", "arm_r_", "left_", "right_")))
          and "wheel" not in c]


def path_clearance(fk, q_from, q_to, steps=20, box=CART_BOX):
  """Smallest distance of any arm / hand link origin to the cart box along a joint-space line."""
  links = arm_links(fk)
  worst, where = float("inf"), None
  keys = set(q_from) | set(q_to)
  for s in np.linspace(0.0, 1.0, steps + 1):
    q = {k: q_from.get(k, q_to.get(k, 0.0)) + s * (q_to.get(k, q_from.get(k, 0.0)) - q_from.get(k, q_to.get(k, 0.0)))
         for k in keys}
    for link in links:
      d = box_distance(fk.fk(link, q)[:3, 3], box)
      if d < worst:
        worst, where = d, (link, round(float(s), 2))
  return worst, where
