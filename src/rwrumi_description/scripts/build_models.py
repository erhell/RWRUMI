#!/usr/bin/env python3
"""Generates the URDFs and meshes of rwrumi_description.

Run this only when the glove CAD or the ORCA description changes; the outputs are committed.
It needs trimesh, so run it in a throwaway venv (see scripts/requirements.txt), not in the
ROS environment:

    python3 -m venv /tmp/rwrumi-tools && /tmp/rwrumi-tools/bin/pip install -r scripts/requirements.txt
    /tmp/rwrumi-tools/bin/python scripts/build_models.py \
        --glove-glb <hand_viewer>/web/model/glove.glb \
        --orca-description <clone of orcahand/orcahand_description at the commit in SOURCE.md>

Inputs
  cad/glove_v9e_model.json  links and joint axes of Glove_v9e in its CAD frame (mm), from the
                            hand_viewer pipeline (STEP -> CadQuery). Each glove joint turns its
                            child link about axis u through point p by (q - q0) * ratio, where q is
                            the orca_core angle and q0 the angle the CAD is drawn in.
  glove.glb                 the glove links tessellated in the same CAD frame, one color per part.
  orcahand_description      v2/models/urdf/orcahand_right.urdf and its meshes.

Outputs
  urdf/glove_v9e.urdf, meshes/glove/*.stl   glove, joints named like orca_core (index_mcp, ...),
                                            joint value = orca_core angle in radians.
  urdf/orca_v2_right.urdf, meshes/orca/*.stl ORCA v2 right hand with readable names and the finger
                                            abduction axes flipped so that the joint value is the
                                            orca_core angle (orca_core's abduction sign is -1).
  config/frames.yaml                        where ORCA's root sits in the glove frame when both are
                                            on the same joint axes (least-squares fit).
"""
import argparse
import json
import math
import os
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH_URI = "package://rwrumi_description/meshes"
GLOVE_FACE_LIMIT = {"palm": 30000}   # per (link, color) piece; others use DEFAULT_FACE_LIMIT
DEFAULT_FACE_LIMIT = 8000
ORCA_FACE_LIMIT = 15000
GLOVE_JOINT_MARGIN_DEG = 20.0        # glove joint limits = ORCA range +- this (only used by GUIs)
FINGER_ABD = ("index_abd", "middle_abd", "ring_abd", "pinky_abd")

# OAK-D Pro body (Camera_OAK-D_Pro_dummy) in the camera link: a 97 x 29.5 x ~23 mm box.
OAKD_EXTENTS_MM = (97.0, 29.5, 23.1)


# ---------------------------------------------------------------- math helpers

def axis_angle(u, angle):
    u = np.asarray(u, float)
    u = u / np.linalg.norm(u)
    k = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def rpy_of(r):
    """URDF rpy (R = Rz(yaw) Ry(pitch) Rx(roll)) of a rotation matrix."""
    pitch = math.atan2(-r[2, 0], math.hypot(r[2, 1], r[2, 2]))
    if abs(math.cos(pitch)) < 1e-9:
        return 0.0, pitch, math.atan2(-r[0, 1], r[1, 1])
    return math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0])


def rot_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def fmt(values, digits=6):
    return " ".join(f"{v:.{digits}f}".rstrip("0").rstrip(".") if abs(v) > 10 ** -digits else "0" for v in values)


def origin(parent, xyz, rpy=(0.0, 0.0, 0.0)):
    return ET.SubElement(parent, "origin", xyz=fmt(xyz, 7), rpy=fmt(rpy, 7))


def decimate(mesh, limit):
    if len(mesh.faces) <= limit:
        return mesh
    return mesh.simplify_quadric_decimation(face_count=limit)


def write_xml(root, path, header):
    ET.indent(root, space="  ")
    with open(path, "w") as f:
        f.write('<?xml version="1.0"?>\n')
        f.write(f"<!-- {header} -->\n")
        f.write(ET.tostring(root, encoding="unicode"))
        f.write("\n")


# ---------------------------------------------------------------- glove

def glove_joint_table(model):
    """child link -> dict(name, parent, p (mm), u, q0 (deg), ratio, mimic)."""
    table = {}
    for j in model["glove"]["joints"]:
        child = j["child"]
        entry = dict(name=j["joint"], parent=j["parent"], p=np.array(j["p"]), u=np.array(j["u"]),
                     q0=j["q0"], ratio=j["ratio"], mimic=None)
        if j["ratio"] != 1.0:   # middle/ring pinion: driven by the MCP through the gear
            entry["mimic"] = j["joint"]
            entry["name"] = child.replace("_gear", "_mcp_pinion")
        table[child] = entry
    return table


def find_oakd(camera_mesh):
    """Optical frame of the OAK-D Pro color camera in the CAD frame (mm): origin, forward, up."""
    mesh = trimesh.Trimesh(camera_mesh.vertices, camera_mesh.faces, process=True)
    mesh.merge_vertices()
    best = None
    for body in mesh.split(only_watertight=False, repair=False):
        if len(body.faces) > 50:
            continue
        box = body.bounding_box_oriented.primitive
        ext = np.asarray(box.extents)
        order = np.argsort(ext)[::-1]
        err = np.abs(ext[order] - OAKD_EXTENTS_MM).max()
        if best is None or err < best[0]:
            best = (err, box, order)
    err, box, order = best
    if err > 1.5:
        raise SystemExit(f"OAK-D box not found in the camera link (closest fit off by {err:.1f} mm)")
    axes = box.transform[:3, :3]          # columns = box axes
    centre = box.transform[:3, 3]
    thin = axes[:, order[2]]              # viewing axis (box depth)
    up = axes[:, order[1]]                # 29.5 mm side
    # The lens faces the fingers (+y in the glove CAD frame) and the camera's top faces the back
    # of the hand (+z), as in the v9 camera design (CAD/scripts/camera9.py: lens plane at max y,
    # rendered with up = +z).
    forward = thin if thin[1] > 0 else -thin
    up = up if up[2] > 0 else -up
    up = up - forward * (up @ forward)
    up /= np.linalg.norm(up)
    lens = centre + forward * ext_half(box, order[2])
    return lens, forward, up, err


def ext_half(box, index):
    return float(box.extents[index]) / 2.0


def build_glove(model, glb_path, out_urdf, mesh_dir, roms):
    scene = trimesh.load(glb_path)
    table = glove_joint_table(model)
    link_origin = {"palm": np.zeros(3), "camera": np.zeros(3)}
    for child, j in table.items():
        link_origin[child] = j["p"]

    shutil.rmtree(mesh_dir, ignore_errors=True)
    os.makedirs(mesh_dir)
    robot = ET.Element("robot", name="glove_v9e")
    materials = {}

    def material(rgb):
        name = "glove_%02x%02x%02x" % tuple(rgb)
        if name not in materials:
            m = ET.SubElement(robot, "material", name=name)
            ET.SubElement(m, "color", rgba=fmt([c / 255 for c in rgb] + [1.0], 3))
            materials[name] = m
        return name

    def link_name(n):
        return "glove_" + n if n != "camera" else "glove_camera_mount"

    ET.SubElement(robot, "link", name="umi_base")
    for name in model["glove"]["links"]:
        geom = scene.geometry[name]
        link = ET.SubElement(robot, "link", name=link_name(name))
        colors = np.asarray(geom.visual.vertex_colors)[:, :3]
        face_rgb = colors[geom.faces[:, 0]]
        for i, rgb in enumerate(np.unique(face_rgb, axis=0)):
            faces = np.flatnonzero((face_rgb == rgb).all(axis=1))
            piece = geom.submesh([faces], append=True)
            piece = trimesh.Trimesh(piece.vertices, piece.faces, process=True)
            piece.apply_translation(-link_origin[name])
            piece.apply_scale(0.001)
            piece = decimate(piece, GLOVE_FACE_LIMIT.get(name, DEFAULT_FACE_LIMIT))
            fn = f"{name}_{i}.stl"
            piece.export(os.path.join(mesh_dir, fn))
            visual = ET.SubElement(link, "visual")
            origin(visual, (0, 0, 0))
            g = ET.SubElement(visual, "geometry")
            ET.SubElement(g, "mesh", filename=f"{MESH_URI}/glove/{fn}")
            ET.SubElement(visual, "material", name=material([int(c) for c in rgb]))

    def fixed(name, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0)):
        j = ET.SubElement(robot, "joint", name=name, type="fixed")
        ET.SubElement(j, "parent", link=parent)
        ET.SubElement(j, "child", link=child)
        origin(j, xyz, rpy)

    fixed("glove_palm_fixed", "umi_base", "glove_palm")
    fixed("glove_camera_mount_fixed", "glove_palm", "glove_camera_mount")

    for child, j in table.items():
        joint = ET.SubElement(robot, "joint", name=j["name"], type="revolute")
        ET.SubElement(joint, "parent", link=link_name(j["parent"]))
        ET.SubElement(joint, "child", link=link_name(child))
        offset = axis_angle(j["u"], -math.radians(j["q0"]) * j["ratio"])
        origin(joint, (j["p"] - link_origin[j["parent"]]) / 1000.0, rpy_of(offset))
        ET.SubElement(joint, "axis", xyz=fmt(j["u"] / np.linalg.norm(j["u"]), 7))
        lo, hi = (math.radians(v) for v in roms[j["mimic"] or j["name"]])
        margin = math.radians(GLOVE_JOINT_MARGIN_DEG)
        lo, hi = sorted((j["ratio"] * (lo - margin), j["ratio"] * (hi + margin)))
        ET.SubElement(joint, "limit", lower=fmt([lo], 4), upper=fmt([hi], 4), effort="1", velocity="10")
        if j["mimic"]:
            ET.SubElement(joint, "mimic", joint=j["mimic"], multiplier=fmt([j["ratio"]], 4), offset="0")

    # camera: REP 103 body frame (x forward, z up) on the lens, plus the optical frame the driver
    # stamps its images with (z forward, x right, y down)
    lens, forward, up, err = find_oakd(scene.geometry["camera"])
    left = np.cross(up, forward)
    body = np.column_stack([forward, left, up])
    ET.SubElement(robot, "link", name="umi_camera_link")
    ET.SubElement(robot, "link", name="umi_camera_optical_frame")
    ET.SubElement(robot, "link", name="umi_camera_imu_frame")
    fixed("umi_camera_fixed", "glove_camera_mount", "umi_camera_link", lens / 1000.0, rpy_of(body))
    fixed("umi_camera_optical_fixed", "umi_camera_link", "umi_camera_optical_frame",
          rpy=(-math.pi / 2, 0.0, -math.pi / 2))
    fixed("umi_camera_imu_fixed", "umi_camera_link", "umi_camera_imu_frame")

    write_xml(robot, out_urdf, "Generated by rwrumi_description/scripts/build_models.py from Glove_v9e. Do not edit by hand.")
    tilt = math.degrees(math.asin(-forward[2]))
    print(f"glove: {len(table)} joints, {len(os.listdir(mesh_dir))} meshes; camera lens at "
          f"{np.round(lens, 1)} mm, looking {np.round(forward, 3)} ({tilt:.1f} deg toward the palm), "
          f"box fit {err:.2f} mm")


# ---------------------------------------------------------------- ORCA

def urdf_world(robot, q=None):
    """link -> 4x4 pose in the root frame (mm) of an ElementTree URDF, joints at q (rad)."""
    q = q or {}
    parent_joint = {j.find("child").get("link"): j for j in robot.findall("joint")}
    cache = {}

    def pose(link):
        if link in cache:
            return cache[link]
        if link not in parent_joint:
            cache[link] = np.eye(4)
            return cache[link]
        j = parent_joint[link]
        o = j.find("origin")
        t = np.eye(4)
        t[:3, :3] = rot_rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()])
        t[:3, 3] = np.array([float(v) for v in o.get("xyz", "0 0 0").split()]) * 1000.0
        if j.get("type") == "revolute" and j.get("name") in q:
            r = np.eye(4)
            r[:3, :3] = axis_angle([float(v) for v in j.find("axis").get("xyz").split()], q[j.get("name")])
            t = t @ r
        cache[link] = pose(j.find("parent").get("link")) @ t
        return cache[link]

    return pose


def joint_axis(robot, name):
    """(point mm, unit direction) of a joint axis in the root frame at q = 0."""
    j = [j for j in robot.findall("joint") if j.get("name") == name][0]
    o = j.find("origin")
    t = np.eye(4)
    t[:3, :3] = rot_rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()])
    t[:3, 3] = np.array([float(v) for v in o.get("xyz", "0 0 0").split()]) * 1000.0
    t = urdf_world(robot)(j.find("parent").get("link")) @ t
    a = t[:3, :3] @ np.array([float(v) for v in j.find("axis").get("xyz").split()])
    return t[:3, 3], a / np.linalg.norm(a)


def fit_orca_in_glove(orca_urdf, model):
    """Rigid transform (R, t mm) taking ORCA's root frame into the glove CAD frame: least squares
    over ORCA's joint axis points as placed in the glove model."""
    robot = ET.parse(orca_urdf).getroot()
    src, dst = [], []
    for j in model["orca"]["joints"]:
        p, _ = joint_axis(robot, "right_" + j["joint"])
        src.append(p)
        dst.append(j["p"])
    src, dst = np.array(src), np.array(dst)
    cs, cd = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((src - cs).T @ (dst - cd))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1, 1, d]) @ u.T
    t = cd - r @ cs
    residual = np.linalg.norm((r @ src.T).T + t - dst, axis=1).max()
    if residual > 0.05:
        raise SystemExit(f"ORCA does not fit the glove model ({residual:.2f} mm): wrong orcahand_description commit?")
    # sign check against orca_core: abduction axes must come out flipped
    for j in model["orca"]["joints"]:
        _, a = joint_axis(robot, "right_" + j["joint"])
        s = np.sign(np.array(j["u"]) @ (r @ a))
        want = -1 if j["joint"] in FINGER_ABD else 1
        if s != want:
            raise SystemExit(f"unexpected orca_core sign for {j['joint']}")
    return r, t, residual


def build_orca(desc, out_urdf, mesh_dir):
    src = os.path.join(desc, "v2", "models", "urdf", "orcahand_right.urdf")
    assets = os.path.join(desc, "v2", "models", "assets", "right")
    robot = ET.parse(src).getroot()
    robot.set("name", "orca_v2_right")
    rename = {}
    for link in robot.findall("link"):
        new = link.get("name").replace("right_", "orca_", 1)
        rename[link.get("name")] = new
        link.set("name", new)
        for c in link.findall("collision"):
            link.remove(c)
    shutil.rmtree(mesh_dir, ignore_errors=True)
    os.makedirs(mesh_dir)
    for mesh in robot.iter("mesh"):
        fn = mesh.get("filename").split("/")[-1]
        m = decimate(trimesh.load(os.path.join(assets, fn)), ORCA_FACE_LIMIT)
        m.export(os.path.join(mesh_dir, fn))
        mesh.set("filename", f"{MESH_URI}/orca/{fn}")
    for j in robot.findall("joint"):
        name = j.get("name")
        j.set("name", name.replace("right_", "", 1) if j.get("type") == "revolute" else name.replace("right_", "orca_", 1))
        j.find("parent").set("link", rename[j.find("parent").get("link")])
        j.find("child").set("link", rename[j.find("child").get("link")])
        if j.get("name") in FINGER_ABD:
            axis = j.find("axis")
            axis.set("xyz", fmt([-float(v) for v in axis.get("xyz").split()], 7))
            lim = j.find("limit")
            lo, hi = float(lim.get("lower")), float(lim.get("upper"))
            lim.set("lower", repr(-hi))
            lim.set("upper", repr(-lo))
    # KDL (robot_state_publisher) does not support an inertia on the root link.
    children = {j.find("child").get("link") for j in robot.findall("joint")}
    for link in robot.findall("link"):
        if link.get("name") not in children:
            for inertial in link.findall("inertial"):
                link.remove(inertial)
    write_xml(robot, out_urdf, "Generated by rwrumi_description/scripts/build_models.py from "
              "orcahand_description v2/models/urdf/orcahand_right.urdf (see SOURCE.md). Do not edit by hand.")
    print(f"orca: {len(robot.findall('joint'))} joints, {len(os.listdir(mesh_dir))} meshes")


def roms_of(model):
    return {k: tuple(v) for k, v in model["orca_roms"].items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--glove-glb", required=True)
    ap.add_argument("--orca-description", required=True)
    args = ap.parse_args()
    model = json.load(open(os.path.join(PKG, "cad", "glove_v9e_model.json")))

    build_glove(model, args.glove_glb, os.path.join(PKG, "urdf", "glove_v9e.urdf"),
                os.path.join(PKG, "meshes", "glove"), roms_of(model))
    orca_src = os.path.join(args.orca_description, "v2", "models", "urdf", "orcahand_right.urdf")
    build_orca(args.orca_description, os.path.join(PKG, "urdf", "orca_v2_right.urdf"),
               os.path.join(PKG, "meshes", "orca"))

    r, t, residual = fit_orca_in_glove(orca_src, model)
    with open(os.path.join(PKG, "config", "frames.yaml"), "w") as f:
        f.write("# Generated by scripts/build_models.py. Pose of ORCA's root link (orca_forearm) in the\n"
                "# glove frame (umi_base) when the ORCA sits on the glove's joint axes, from a least-squares\n"
                f"# fit over the 16 ORCA joint axes (max residual {residual:.4f} mm).\n")
        f.write("orca_in_glove:\n")
        f.write(f"  xyz: [{', '.join(f'{v:.6f}' for v in t / 1000.0)}]\n")
        f.write(f"  rpy: [{', '.join(f'{v:.6f}' for v in rpy_of(r))}]\n")
    print(f"orca in glove: t = {np.round(t, 2)} mm, rpy = {np.round(np.degrees(rpy_of(r)), 2)} deg, "
          f"fit residual {residual:.4f} mm")


if __name__ == "__main__":
    main()
