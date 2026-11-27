"""
kin2ros_generator.tf_generator
===============================
Algorithm 6 (tau): T = tau(U). In a running system, /tf is actually
published at runtime by robot_state_publisher from the URDF -- there is no
separate "TF file" to hand-author. What Kin2ROS generates here is the
*expected* frame graph (one edge per joint in U), which serves two purposes:
  (1) it is the concrete artifact T referenced by the pipeline, and
  (2) it is the reference used by validate.py to check Proposition 2
      (structural consistency) against whatever /tf actually publishes
      once the package is launched.
"""
from __future__ import annotations
import xml.etree.ElementTree as ET


def derive_tf_tree(urdf_xml: str) -> dict:
    """tau(U): returns {"frames": [...], "edges": [(parent, child, joint_type), ...]}."""
    root = ET.fromstring(urdf_xml)
    frames = {link.get("name") for link in root.findall("link")}
    edges = []
    for joint in root.findall("joint"):
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        jtype = joint.get("type")
        edges.append((parent, child, jtype))
    return {"frames": sorted(frames), "edges": edges}
