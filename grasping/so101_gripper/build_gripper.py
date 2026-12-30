"""Build the gripper-only URDF that the GraspGen-X wizard needs, from the robot URDF in this repo.

GraspGen-X expects a frame with +Z = approach and +X = closing direction. The SO101 `gripper_link`
does not have that, so a root link `grasp_frame` is added. Its pose in `gripper_link` is the ONLY
link between GraspGen-X output and the robot:

    T_cam_gripperlink = T_cam_grasp @ T_grasp_gripperlink

Run in the grasping container:  python /workspace/grasping/so101_gripper/build_gripper.py
"""
import argparse, copy, json, shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from trimesh.transformations import euler_from_matrix

HERE = Path(__file__).resolve().parent
TILT_DEG = 10.0      # approach axis, tilted from gripper_link -Z towards the moving jaw
CENTRE_X = 0.0069    # grasp_frame origin along the closing direction: middle of the open gap, metres
SETBACK = 0.050      # origin moved back from the wrist, metres. The model expects fingertips 120-180 mm
                     # from the origin; without this it stops short of the object (see docs/PROGRESS.md)
Q_OPEN = 0.70        # grasping pose. The joint opens to 1.745, but then the jaws do not face each other
Q_CLOSED = -0.174533 # jaw tips about 2 mm apart


def T_gripperlink_grasp(tilt_deg=TILT_DEG, centre_x=CENTRE_X, setback=SETBACK):
    a = np.radians(tilt_deg)
    x = np.array([np.cos(a), 0, np.sin(a)])       # closing: from the fixed to the moving jaw
    z = np.array([np.sin(a), 0, -np.cos(a)])      # approach: along the jaws, away from the wrist
    T = np.eye(4)
    T[:3, :3] = np.stack([x, np.cross(z, x), z], axis=1)
    T[:3, 3] = centre_x * x - setback * z
    return T


def build(urdf: Path, meshes: Path, out: Path):
    src = ET.parse(urdf).getroot()
    robot = ET.Element("robot", name="so101_gripper")
    robot.extend([copy.deepcopy(m) for m in src.findall("material")])
    ET.SubElement(robot, "link", name="grasp_frame")

    T = np.linalg.inv(T_gripperlink_grasp())      # gripper_link expressed in grasp_frame
    joint = ET.SubElement(robot, "joint", name="grasp_frame_joint", type="fixed")
    fmt = lambda v: " ".join(f"{x:.9g}" for x in v)
    ET.SubElement(joint, "origin", xyz=fmt(T[:3, 3]), rpy=fmt(euler_from_matrix(T, "sxyz")))
    ET.SubElement(joint, "parent", link="grasp_frame")
    ET.SubElement(joint, "child", link="gripper_link")

    for name in ("gripper_link", "moving_jaw_so101_v1_link"):
        robot.append(copy.deepcopy(next(l for l in src.findall("link") if l.get("name") == name)))
    jaw = copy.deepcopy(next(j for j in src.findall("joint") if j.get("name") == "gripper"))
    jaw.find("limit").set("lower", str(Q_CLOSED))
    jaw.find("limit").set("upper", str(Q_OPEN))
    robot.append(jaw)

    (out / "meshes").mkdir(parents=True, exist_ok=True)
    for mesh in robot.iter("mesh"):
        name = Path(mesh.get("filename")).name
        shutil.copy2(meshes / name, out / "meshes" / name)
        mesh.set("filename", f"meshes/{name}")
    ET.indent(robot)
    ET.ElementTree(robot).write(out / "gripper.urdf", encoding="utf-8", xml_declaration=True)
    (out / "T_grasp_gripperlink.json").write_text(json.dumps(T.tolist(), indent=1))
    print("wrote", out / "gripper.urdf")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--description", type=Path, default=Path("/workspace/so101_description"))
    p.add_argument("--out", type=Path, default=HERE / "source")
    a = p.parse_args()
    build(a.description / "urdf/so101.urdf", a.description / "meshes", a.out)
