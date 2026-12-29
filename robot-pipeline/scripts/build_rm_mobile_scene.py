# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Product and Trade Secret source code contains trade secrets of Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""Rebuild the mobile model from pinned chassis CAD and the shared RM65 FK model."""

import copy
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "assets"
DEST = ROOT / "robots/rm_mobile/mjcf/robot"
CAD = Path("resources/src/rm_Lifting_robot_65B_jaw_description")
ARM_MESHES = Path("resources/src/rm_description/meshes/rm_65_arm")


def quat(rpy):
    r, p, y = [float(v) / 2 for v in rpy.split()]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    values = (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )
    return " ".join(str(v) for v in values)


def add_gripper(root, asset, flange, links, joints):
    """Keep the CAD link frames and convert URDF mimic to solver constraints."""
    equality = ET.SubElement(root, "equality")

    def add(joint, parent):
        name = joint.find("child").get("link")
        origin = joint.find("origin")
        node = ET.SubElement(parent, "body", name=name, pos=origin.get("xyz"), quat=quat(origin.get("rpy")))
        inertial = links[name].find("inertial")
        inertia = inertial.find("inertia")
        ET.SubElement(
            node,
            "inertial",
            pos=inertial.find("origin").get("xyz"),
            mass=inertial.find("mass").get("value"),
            fullinertia=" ".join(inertia.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")),
        )
        ET.SubElement(asset, "mesh", name=name, file=str(CAD / "meshes" / f"{name}.STL"))
        if name in ("4C2_Link5", "4C2_Link6"):
            # Center of the inner serrated plane's bounds, not the hinge origin.
            data = (DEST / CAD / "meshes" / f"{name}.STL").read_bytes()
            count = struct.unpack_from("<I", data, 80)[0]
            vertices = [struct.unpack_from("<3f", data, 96 + 50 * i + 12 * j) for i in range(count) for j in range(3)]
            inner_x = (max if name == "4C2_Link5" else min)(v[0] for v in vertices)
            plane = [v for v in vertices if abs(v[0] - inner_x) < 1e-7]
            center = [(min(v[k] for v in plane) + max(v[k] for v in plane)) / 2 for k in range(3)]
            ET.SubElement(
                node,
                "site",
                name=f"{name}_pad_center",
                pos=" ".join(map(str, center)),
                size="0.001",
                rgba="0 0 0 0",
            )
        ET.SubElement(
            node,
            "geom",
            name=f"{name}_visual",
            type="mesh",
            mesh=name,
            contype="0",
            conaffinity="0",
            mass="0",
            rgba="0.55 0.57 0.6 1",
        )
        # Independent convex hulls preserve the opening between the two fingers.
        # Distal pads need a firmer contact and tangential/torsional grip than
        # the CAD linkage; other links retain the default collision response.
        pad = name in ("4C2_Link5", "4C2_Link6")
        ET.SubElement(
            node,
            "geom",
            name=f"{name}_collision",
            type="mesh",
            mesh=name,
            contype="1",
            conaffinity="2",
            mass="0",
            rgba="0 0 0 0",
            friction="3 0.03 0.003" if pad else "1 0.01 0.001",
            **({"condim": "4", "solref": "0.005 1"} if pad else {}),
        )
        if joint.get("type") != "fixed":
            limit = joint.find("limit")
            ET.SubElement(
                node,
                "joint",
                name=joint.get("name"),
                type="hinge",
                axis=joint.find("axis").get("xyz"),
                range=f"{limit.get('lower')} {limit.get('upper')}",
                limited="true",
                damping="0.01",
            )
            mimic = joint.find("mimic")
            if mimic is not None:
                ET.SubElement(
                    equality,
                    "joint",
                    name=f"{joint.get('name')}_mimic",
                    joint1=joint.get("name"),
                    joint2=mimic.get("joint"),
                    polycoef=f"{mimic.get('offset', '0')} {mimic.get('multiplier', '1')} 0 0 0",
                    solref="0.002 1",
                )
        for child_joint in joints:
            if child_joint.find("parent").get("link") == name:
                add(child_joint, node)

    mount = copy.deepcopy(next(j for j in joints if j.get("name") == "arm_jaw_joint"))
    # The official standard RM65 mesh ends at Link6 z=0, unlike the mobile CAD
    # wrist. The 4C2 mounting face is also z=0; the CAD's 30 mm offset leaves a gap.
    mount.find("origin").set("xyz", "0 0 0")
    add(mount, flange)


def build():
    source = ET.parse(DEST / CAD / "urdf/source.urdf").getroot()
    links = {e.get("name"): e for e in source.findall("link")}
    joints = source.findall("joint")
    root = ET.Element("mujoco", model="rm_mobile")
    ET.SubElement(root, "compiler", angle="radian")
    asset = ET.SubElement(root, "asset")
    body = ET.SubElement(ET.SubElement(root, "worldbody"), "body", name="mobile_base", pos="0 0 0.12")
    for name, kind, axis in (
        ("base_x", "slide", "1 0 0"),
        ("base_y", "slide", "0 1 0"),
        ("base_yaw", "hinge", "0 0 1"),
    ):
        ET.SubElement(body, "joint", name=name, type=kind, axis=axis, damping="1")
    ET.SubElement(
        body,
        "geom",
        name="base_collision",
        type="box",
        size="0.28 0.22 0.11",
        mass="35",
        rgba="0.1 0.1 0.1 0",
        contype="1",
        conaffinity="2",
    )
    # The mounted arm looks along CAD -Y at home. Align that direction with
    # mobile_base +X so a forward approach keeps the target in front of the arm.
    cad = ET.SubElement(body, "body", name="base_link", quat=quat("0 0 1.5707963267948966"))

    def add_link(name, node):
        link = links[name]
        visual = link.find("visual")
        # arm_base_link1 is the old RM arm housing, not the lift adapter.
        # Keep its mounting frame but display only the canonical RM65 housing.
        if visual is not None and name != "arm_base_link1":
            mesh = visual.find("geometry/mesh")
            if mesh is not None:
                filename = Path(mesh.get("filename")).name
                ET.SubElement(asset, "mesh", name=name, file=str(CAD / "meshes" / filename))
                ET.SubElement(
                    node,
                    "geom",
                    type="mesh",
                    mesh=name,
                    contype="0",
                    conaffinity="0",
                    mass="0",
                    rgba="0.75 0.78 0.82 1",
                )
        for j in joints:
            if j.find("parent").get("link") != name:
                continue
            child = j.find("child").get("link")
            if child == "r_link1":
                continue
            origin = j.find("origin")
            n = ET.SubElement(node, "body", name=child, pos=origin.get("xyz"), quat=quat(origin.get("rpy")))
            if j.get("name") == "platform_joint":
                ET.SubElement(
                    n, "joint", name="lift", type="slide", axis="0 0 1", range="0 1.05", limited="true", damping="80"
                )
                ET.SubElement(n, "inertial", pos="0 0 0", mass="3", diaginertia="0.1 0.1 0.1")
            add_link(child, n)

    add_link("base_link", cad)
    mount = next(n for n in root.iter("body") if n.get("name") == "arm_base_link1")
    arm_base = ET.SubElement(mount, "body", name="arm_base", quat="0 0 0 1")
    arm = copy.deepcopy(ET.parse(ROOT / "robots/rm65/mjcf/arm/rm65.xml").getroot().find("worldbody/body"))
    arm_base.append(arm)
    for name, node in [("base_link", arm_base)] + [
        (f"link{i}", next(n for n in arm.iter("body") if n.get("name") == f"Link{i}")) for i in range(1, 7)
    ]:
        mesh_name = f"rm65_{name}"
        ET.SubElement(asset, "mesh", name=mesh_name, file=str(ARM_MESHES / f"{mesh_name}.STL"))
        ET.SubElement(
            node,
            "geom",
            name=f"{mesh_name}_visual",
            type="mesh",
            mesh=mesh_name,
            contype="0",
            conaffinity="0",
            mass="0",
            rgba="0.9 0.91 0.94 1",
        )
    for i in range(1, 7):
        n = next(n for n in arm.iter("body") if n.get("name") == f"Link{i}")
        n.find("joint").set("damping", "5")
        # Invisible primitive collisions; official meshes share the canonical joint frames.
        end = {1: "0 0 -0.16", 2: "0.24 0 0", 3: "0 -0.19 0", 4: "0 0 0.04", 5: "0 -0.12 0", 6: "0 0 0.03"}[i]
        ET.SubElement(
            n,
            "geom",
            name=f"arm_geom_{i}",
            type="capsule",
            fromto=f"0 0 0 {end}",
            size="0.035",
            mass="0",
            rgba="0.9 0.91 0.94 0",
            contype="1",
            conaffinity="2",
        )
    flange = next(n for n in arm.iter("body") if n.get("name") == "Link6")
    add_gripper(root, asset, flange, links, joints)
    # Use the same measured flange-to-optical transform as the real robot.
    # Renderer axes are optical X, -Y, -Z (an additional Rx(pi)).
    frames = json.loads((ROOT.parent / "src/config/calibration/single_rm_mobile_frames.json").read_text())
    mount = frames["cameras"]["cam_wrist"]["T_flange_cam"]
    ET.SubElement(
        flange,
        "camera",
        name="wrist_color",
        pos=" ".join(str(mount[i]) for i in (3, 7, 11)),
        xyaxes=" ".join(str(v) for v in [mount[0], mount[4], mount[8], -mount[1], -mount[5], -mount[9]]),
        fovy="60",
    )
    actuators = ET.SubElement(root, "actuator")
    for j in ("base_x", "base_y", "base_yaw"):
        ET.SubElement(actuators, "velocity", name=j, joint=j, kv="500", forcerange="-500 500", forcelimited="true")
    for i in range(1, 7):
        ET.SubElement(
            actuators,
            "position",
            name=f"joint{i}",
            joint=f"joint{i}",
            kp="800",
            kv="50",
            forcerange="-150 150",
            forcelimited="true",
        )
    ET.SubElement(
        actuators,
        "position",
        name="lift",
        joint="lift",
        kp="100000",
        kv="1600",
        forcerange="-1000 1000",
        forcelimited="true",
    )
    ET.SubElement(
        actuators,
        "position",
        name="4C2_Joint1",
        joint="4C2_Joint1",
        kp="20",
        kv="0.1",
        forcerange="-2 2",
        forcelimited="true",
        ctrlrange="0 0.82",
        ctrllimited="true",
    )
    ET.indent(root)
    ET.ElementTree(root).write(DEST / "robot.xml", encoding="unicode", xml_declaration=True)


if __name__ == "__main__":
    build()
