"""Simulated work cell: Gazebo + controllers + MoveIt + task node (+ RViz).

  ros2 launch so101_sim sim.launch.py scene:=mixed gui:=true rviz:=true
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from so101_moveit_config import cell, moveit_parameters

SIM = Path(get_package_share_directory("so101_sim"))


def world_sdf(scene, speed, contacts):
    top = cell()["table"]["top_z"]
    models = ""
    for o in yaml.safe_load((SIM / "config/scenes.yaml").read_text())[scene]:
        s, m = o["size"], o["mass"]
        if o["shape"] == "box":
            geo = f"<box><size>{s[0]} {s[1]} {s[2]}</size></box>"
            ixx, iyy, izz = (m / 12 * (a * a + b * b) for a, b in ((s[1], s[2]), (s[0], s[2]), (s[0], s[1])))
        else:
            r = s[0] / 2
            geo = f"<cylinder><radius>{r}</radius><length>{s[1]}</length></cylinder>"
            ixx = iyy = m * (3 * r * r + s[1] ** 2) / 12; izz = m * r * r / 2
        rgb = " ".join(map(str, o["colour"]))
        models += f"""
    <model name="{o['name']}"><pose>{o['xy'][0]} {o['xy'][1]} {top + s[-1] / 2 + 0.001} 0 0 {o['yaw']}</pose><link name="link">
      <inertial><mass>{m}</mass><inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia></inertial>
      <collision name="c"><geometry>{geo}</geometry><surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry>{geo}</geometry><material><ambient>{rgb}</ambient><diffuse>{rgb}</diffuse></material></visual>
    </link></model>"""
    plug = lambda f, n, x="": f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{x}</plugin>'
    return f"""<sdf version="1.9"><world name="cell">
    <physics name="1ms" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>{speed}</real_time_factor>
      <dart><collision_detector>{contacts}</collision_detector></dart></physics>
    {plug("physics", "Physics")}{plug("user-commands", "UserCommands")}{plug("scene-broadcaster", "SceneBroadcaster")}
    {plug("sensors", "Sensors", "<render_engine>ogre2</render_engine>")}
    <light type="directional" name="sun"><pose>0 0 3 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.3 0.2 -0.9</direction>
      <cast_shadows>true</cast_shadows></light>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.9 1</background></scene>{models}
    </world></sdf>"""


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    on = lambda n: arg(n).lower() in ("true", "1", "yes")
    moveit = moveit_parameters("gazebo")
    sim_time = {"use_sim_time": True}
    world = Path("/tmp/so101_cell.sdf")
    world.write_text(world_sdf(arg("scene"), arg("speed"), arg("contacts")))
    gz = ["gz", "sim", "-r", "-v", "2", str(world)] + ([] if on("gui") else ["-s", "--headless-rendering"])

    spawn_robot = Node(package="ros_gz_sim", executable="create", output="log",
                       arguments=["-world", "cell", "-name", "so101", "-topic", "robot_description"])
    controllers = Node(package="controller_manager", executable="spawner", output="log",
                       arguments=["joint_state_broadcaster", "arm_controller", "gripper_controller", "--controller-manager-timeout", "60"])
    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", ":".join(str(Path(get_package_share_directory(p)).parent)
                                                                for p in ("so101_description", "so101_moveit_config"))),
        ExecuteProcess(cmd=gz, output="log", on_exit=Shutdown(reason="Gazebo stopped")),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
             parameters=[{"robot_description": moveit["robot_description"]}, sim_time]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
             parameters=[{"config_file": str(SIM / "config/bridge.yaml")}, sim_time]),
        spawn_robot,
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[controllers])),
        Node(package="moveit_ros_move_group", executable="move_group", output="log",
             parameters=[moveit, sim_time, {"capabilities": "move_group/ExecuteTaskSolutionCapability"}]),
        Node(package="so101_tasks", executable="pick_place_server", output="screen", parameters=[moveit, sim_time]),
    ] + ([Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", str(SIM / "config/task.rviz")],
               parameters=[moveit, sim_time])] if on("rviz") else [])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value="mixed", description="a name from config/scenes.yaml"),
        DeclareLaunchArgument("gui", default_value="true", description="open the Gazebo window"),
        DeclareLaunchArgument("speed", default_value="1.0", description="simulated seconds per real second"),
        DeclareLaunchArgument("contacts", default_value="ode", description="contact calculation: ode or bullet"),
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz with the MTC panel"),
        OpaqueFunction(function=setup),
    ])
