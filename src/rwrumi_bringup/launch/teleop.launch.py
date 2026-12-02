"""Glove -> ORCA teleoperation.

    ros2 launch rwrumi_bringup teleop.launch.py                     # glove + camera, digital ORCA
    ros2 launch rwrumi_bringup teleop.launch.py glove_demo:=true camera:=false   # no hardware at all
    ros2 launch rwrumi_bringup teleop.launch.py orca:=true          # + the physical ORCA driver (starts disabled)

One RViz window (viewer:=rviz, default; rviz/teleop.rviz) shows the glove and the ORCA side by side
(with the physical ORCA's measured pose see-through), the camera images and the "RWRUMI control"
panel (rwrumi_rviz). viewer:=foxglove runs the Foxglove bridge instead
(src/rwrumi_viz/config/teleop_layout.json).

The parts (glove driver, glove -> ORCA mapping, OAK-D, AprilTag localization, physical ORCA driver,
Foxglove bridge) are started and stopped by the supervisor (rwrumi_viz supervisor), from the panel's
buttons. The arguments camera / localization / orca only choose which parts start right away.
STOP ALL stops every part; closing RViz (or Ctrl+C here) stops everything and ends the launch.

The hand models (robot_state_publisher + joint_state_publisher per hand, static TFs) run with the launch.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

SIDE_BY_SIDE_X = 0.18   # m, ORCA beside the glove on the little-finger side (+x of umi_base)


def arg(name):
    return LaunchConfiguration(name)


def as_bool(context, name):
    return arg(name).perform(context).lower() in ("1", "true", "yes", "on")


def models(context):
    """robot_state_publisher (+ joint_state_publisher filling in joints without data yet) for
    the glove and the ORCA, and where the ORCA stands relative to the glove."""
    desc = get_package_share_directory("rwrumi_description")
    with open(os.path.join(desc, "config", "frames.yaml")) as f:
        orca_in_glove = yaml.safe_load(f)["orca_in_glove"]
    x, y, z = orca_in_glove["xyz"]
    roll, pitch, yaw = orca_in_glove["rpy"]
    if arg("orca_placement").perform(context) == "side":
        x += SIDE_BY_SIDE_X

    actions = []
    descriptions = {}
    for name, urdf, source in (("glove", "glove_v9e.urdf", "/umi/glove/joint_states"),
                               ("orca", "orca_v2_right.urdf", "/umi/orca/joint_command")):
        with open(os.path.join(desc, "urdf", urdf)) as f:
            description = descriptions[name] = f.read()
        ns = f"/umi/{name}/model"
        actions += [
            Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=ns,
                 name="robot_state_publisher", output="log",
                 parameters=[{"robot_description": ParameterValue(description, value_type=str)}]),
            Node(package="joint_state_publisher", executable="joint_state_publisher", namespace=ns,
                 name="joint_state_publisher", output="log",
                 parameters=[{"source_list": [source], "rate": 50}]),
        ]
    actions += [
        Node(package="tf2_ros", executable="static_transform_publisher", name="orca_placement", output="log",
             arguments=["--x", str(x), "--y", str(y), "--z", str(z), "--roll", str(roll), "--pitch", str(pitch),
                        "--yaw", str(yaw), "--frame-id", "umi_base", "--child-frame-id", "orca_forearm"]),
        # The viewers' "ORCA measured" ghost (frame prefix measured/) sits on the commanded ORCA.
        Node(package="tf2_ros", executable="static_transform_publisher", name="orca_measured_placement",
             output="log", arguments=["--frame-id", "orca_forearm", "--child-frame-id", "measured/orca_forearm"]),
    ]
    if arg("viewer").perform(context) == "rviz":
        # RViz poses models from TF only: a third model, posed by the physical hand's measured angles
        # (it stays hidden until the ORCA driver publishes them). Foxglove's layout poses its ghost
        # straight from /umi/orca/joint_states instead.
        actions.append(
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 namespace="/umi/orca/measured", name="robot_state_publisher", output="log",
                 parameters=[{"robot_description": ParameterValue(descriptions["orca"], value_type=str),
                              "frame_prefix": "measured/"}],
                 remappings=[("joint_states", "/umi/orca/joint_states")]))
    return actions


def parts_and_viewer(context):
    """The supervisor with its parts (format: rwrumi_viz/supervisor.py), and RViz."""
    def a(name):
        return arg(name).perform(context)

    demo, mock = as_bool(context, "glove_demo"), as_bool(context, "orca_mock")
    parts = [
        dict(key="glove", label="Glove v9e" + (" (demo motion)" if demo else ""),
             package="rwrumi_joint_sensors", executable="glove_node", name="glove",
             params={"demo": demo, "port": a("glove_port")}, autostart=True, diagnostics="glove",
             hint="Zeroes when it starts: hold ORCA's zero pose (fingers straight and together, thumb at "
                  "rest) for the first second. Zero glove sets the zero again."),
        dict(key="teleop", label="Glove → ORCA (same angles)", package="rwrumi_teleop",
             executable="teleop_node", name="glove_to_orca", autostart=True, diagnostics="glove_to_orca",
             hint="The glove's angles as ORCA joint commands (/umi/orca/joint_command), kept within the "
                  "ORCA's joint limits. Stopped: the ORCA holds."),
        dict(key="camera", label="Camera (OAK-D)", package="rwrumi_camera", executable="oakd_node", name="oakd",
             params={"fps": float(a("fps"))}, autostart=as_bool(context, "camera"),
             rate_topic="/umi/camera/color/camera_info", rate_type="sensor_msgs/msg/CameraInfo",
             hint="Color + depth images. Stop it to free the USB device."),
        dict(key="localization", label="AprilTag localization", package="rwrumi_pose",
             executable="tag_localizer_node", name="tag_localizer",
             params={"tag_map": a("tag_map"), "base_frame": "umi_base"},
             autostart=as_bool(context, "localization"),
             hint="Needs the camera. Publishes TF world -> umi_base from the tags in tag_map."),
        dict(key="orca", label="ORCA hand driver" + (" (orca_core mock)" if mock else ""),
             package="rwrumi_orca", executable="orca_node", name="orca",
             params={"mock": mock, "port": a("orca_port")}, autostart=as_bool(context, "orca"),
             diagnostics="orca",
             hint="Connects with the torque untouched; only Enable ORCA makes the hand move. "
                  "Needs orca_core's calibration.yaml. Stopping it turns the torque off."),
    ]
    viewer = a("viewer")
    if viewer == "foxglove":
        parts.append(
            dict(key="foxglove", label="Foxglove bridge", package="rwrumi_viz", executable="foxglove_bridge",
                 name="foxglove_bridge", autostart=True,
                 hint="ws://localhost:8765, layout src/rwrumi_viz/config/teleop_layout.json"))
    actions = [
        Node(package="rwrumi_viz", executable="supervisor", name="supervisor", output="screen",
             parameters=[{"parts": ParameterValue(yaml.safe_dump(parts, sort_keys=False, allow_unicode=True),
                                                  value_type=str)}],
             on_exit=Shutdown(reason="supervisor ended")),
    ]
    if viewer == "rviz":
        rviz_config = os.path.join(get_package_share_directory("rwrumi_bringup"), "rviz", "teleop.rviz")
        actions.append(
            Node(package="rviz2", executable="rviz2", name="rviz", output="log",
                 arguments=["-d", rviz_config, "-t", "RWRUMI teleop - RViz"],
                 on_exit=Shutdown(reason="RViz closed")))
    return actions


def generate_launch_description():
    bringup = FindPackageShare("rwrumi_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("glove_demo", default_value="false",
                              description="Synthetic glove motion instead of the real glove"),
        DeclareLaunchArgument("glove_port", default_value="", description="Glove serial port, empty to auto-detect the XIAO"),
        DeclareLaunchArgument("camera", default_value="true", description="Start the OAK-D right away"),
        DeclareLaunchArgument("fps", default_value="15.0", description="Camera fps; 30.0 on USB 3"),
        DeclareLaunchArgument("localization", default_value="false",
                              description="Start the AprilTag localization (world -> umi_base) right away"),
        DeclareLaunchArgument("tag_map", default_value=PathJoinSubstitution([bringup, "config", "tag_map.yaml"])),
        DeclareLaunchArgument("orca", default_value="false",
                              description="Start the physical ORCA driver right away (needs orca_core's "
                                          "calibration; connects disabled)"),
        DeclareLaunchArgument("orca_mock", default_value="false", description="orca_core's simulated ORCA instead"),
        DeclareLaunchArgument("orca_port", default_value="", description="ORCA serial port, empty to auto-detect"),
        DeclareLaunchArgument("orca_placement", default_value="side", choices=["side", "overlay"],
                              description="Digital ORCA beside the glove, or inside it on the shared joint axes"),
        DeclareLaunchArgument("viewer", default_value="rviz", choices=["rviz", "foxglove", "none"],
                              description="rviz: one RViz window with the control panel; foxglove: the bridge"),
        OpaqueFunction(function=models),
        OpaqueFunction(function=parts_and_viewer),
    ])
