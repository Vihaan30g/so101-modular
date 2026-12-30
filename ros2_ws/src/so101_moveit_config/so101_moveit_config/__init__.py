"""Builds the robot description used everywhere: so101_description's URDF + light collision shapes + table + camera."""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory("so101_moveit_config"))
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


def cell():
    return yaml.safe_load((SHARE / "config/cell.yaml").read_text())


def _fixed(robot, name, parent, xyz, rpy):
    j = ET.SubElement(robot, "joint", name=f"{name}_joint", type="fixed")
    ET.SubElement(j, "origin", xyz=" ".join(map(str, xyz)), rpy=" ".join(map(str, rpy)))
    ET.SubElement(j, "parent", link=parent)
    ET.SubElement(j, "child", link=name)


def _box(robot, name, size, rgba):
    link = ET.SubElement(robot, "link", name=name)
    for tag in ("visual", "collision"):
        e = ET.SubElement(link, tag)
        ET.SubElement(ET.SubElement(e, "geometry"), "box", size=" ".join(map(str, size)))
        if tag == "visual":
            ET.SubElement(ET.SubElement(e, "material", name=f"{name}_colour"), "color", rgba=rgba)
    i = ET.SubElement(link, "inertial")                       # Gazebo drops links without one
    ET.SubElement(i, "mass", value="1.0")
    ET.SubElement(i, "inertia", ixx="0.01", iyy="0.01", izz="0.01", ixy="0", ixz="0", iyz="0")


def robot_description(hardware="gazebo"):
    """hardware: 'gazebo' (simulated) or 'mock' (perfect joints, no physics). There is deliberately no real one yet."""
    if hardware not in ("gazebo", "mock"):
        raise ValueError(f"unknown hardware {hardware!r}")
    c = cell()
    urdf = Path(get_package_share_directory("so101_description")) / "urdf/so101.urdf"
    robot = ET.parse(urdf).getroot()
    robot.set("name", "so101")
    for e in list(robot):
        if e.tag == "transmission" or e.get("name") in ("gripper_frame_link", "gripper_frame_joint"):
            robot.remove(e)

    # CAD meshes stay for display; collision checks use the convex pieces from scripts/make_collision.py
    pieces = {}
    for f in sorted((SHARE / "meshes/collision").glob("*.stl")):
        pieces.setdefault(f.stem.split("__")[0], []).append(f.name)
    for link in robot.findall("link"):
        for col in link.findall("collision"):
            part = Path(col.find("geometry/mesh").get("filename")).stem
            link.remove(col)
            for f in pieces[part]:
                new = ET.SubElement(link, "collision", name=f[:-4])
                new.append(col.find("origin"))
                ET.SubElement(ET.SubElement(new, "geometry"), "mesh", filename=f"package://so101_moveit_config/meshes/collision/{f}")

    # Limits for planning come from joint_limits.yaml; these are the servo's. STS3215 stall torque is roughly 2-3 N.m.
    for j in robot.findall("joint"):
        if j.get("type") == "revolute":
            j.find("limit").set("effort", "1.0" if j.get("name") == "gripper" else "3.0")
            ET.SubElement(j, "dynamics", damping="0.05", friction="0.02")

    ET.SubElement(robot, "link", name="world")
    _fixed(robot, "base_link", "world", (0, 0, 0), (0, 0, 0))
    t, cam = c["table"], c["camera"]
    _box(robot, "table", t["size"], "0.75 0.70 0.62 1")
    _fixed(robot, "table", "world", (*t["centre"], t["top_z"] - t["size"][2] / 2), (0, 0, 0))
    _box(robot, "camera_link", cam["size"], "0.15 0.15 0.15 1")
    _fixed(robot, "camera_link", "world", cam["xyz"], cam["rpy"])
    ET.SubElement(robot, "link", name="camera_optical_frame")
    _fixed(robot, "camera_optical_frame", "camera_link", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2))
    # grasp_frame: what GraspGen-X calls the gripper frame (+Z approach, +X closing). See grasping/so101_gripper.
    T = json.loads((SHARE / "config/T_gripperlink_grasp.json").read_text())
    ET.SubElement(robot, "link", name="grasp_frame")
    _fixed(robot, "grasp_frame", "gripper_link", T["xyz"], T["rpy"])

    rc = ET.SubElement(robot, "ros2_control", name="so101", type="system")
    hw = ET.SubElement(rc, "hardware")
    ET.SubElement(hw, "plugin").text = {"gazebo": "gz_ros2_control/GazeboSimSystem", "mock": "mock_components/GenericSystem"}[hardware]
    for n in ARM + ["gripper"]:
        j = ET.SubElement(rc, "joint", name=n)
        ET.SubElement(j, "command_interface", name="position")
        s = ET.SubElement(j, "state_interface", name="position")
        ET.SubElement(s, "param", name="initial_value").text = str(c["home"][n])
        ET.SubElement(j, "state_interface", name="velocity")

    if hardware == "gazebo":
        g = ET.SubElement(robot, "gazebo")
        p = ET.SubElement(g, "plugin", filename="libgz_ros2_control-system.so", name="gz_ros2_control::GazeboSimROS2ControlPlugin")
        ET.SubElement(p, "parameters").text = str(SHARE / "config/ros2_controllers.yaml")
        for link in ("gripper_link", "moving_jaw_so101_v1_link"):          # printed plastic with rubber pads
            g = ET.SubElement(robot, "gazebo", reference=link)
            ET.SubElement(g, "mu1").text = ET.SubElement(g, "mu2").text = "1.0"
        g = ET.SubElement(robot, "gazebo", reference="camera_link")
        s = ET.SubElement(g, "sensor", name="rgbd", type="rgbd_camera")
        for k, v in (("topic", "camera"), ("update_rate", cam["rate"]), ("gz_frame_id", "camera_optical_frame"), ("always_on", 1)):
            ET.SubElement(s, k).text = str(v)
        k = ET.SubElement(s, "camera")
        ET.SubElement(k, "horizontal_fov").text = str(cam["hfov"])
        im = ET.SubElement(k, "image")
        for a, v in (("width", cam["width"]), ("height", cam["height"]), ("format", "R8G8B8")):
            ET.SubElement(im, a).text = str(v)
        cl = ET.SubElement(k, "clip"); ET.SubElement(cl, "near").text = "0.1"; ET.SubElement(cl, "far").text = "3"
    return ET.tostring(robot, encoding="unicode")


def moveit_parameters(hardware="gazebo"):
    """Everything move_group, RViz and the task node need, as one dictionary."""
    y = lambda f: yaml.safe_load((SHARE / "config" / f).read_text())
    home = "".join(f'<joint name="{n}" value="{cell()["home"][n]}"/>' for n in ARM)
    srdf = (SHARE / "srdf/so101.srdf").read_text().replace("</robot>", f'<group_state name="home" group="arm">{home}</group_state></robot>')
    return {
        "robot_description": robot_description(hardware),
        "robot_description_semantic": srdf,
        "robot_description_kinematics": y("kinematics.yaml"),
        "robot_description_planning": y("joint_limits.yaml"),
        **y("planning.yaml"), **y("moveit_controllers.yaml"),
    }
