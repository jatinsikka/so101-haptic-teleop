"""Touch leader node + CHAI3D window.

    ros2 launch touch_driver touch.launch.py                      # read-only: only zero force is ever sent
    ros2 launch touch_driver touch.launch.py enable_force:=true   # forces on, limits from touch.yaml
    ros2 launch touch_driver touch.launch.py pitch_gain:=-2.0 roll_gain:=1.6 scale:=2.5   # try a mapping

The node builds its kinematics and window meshes from the SO-101 URDF.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def node(context):
    desc = Path(get_package_share_directory("so101_description"))
    mine = Path(get_package_share_directory("touch_driver"))
    urdf = (desc / "urdf" / "so101.urdf").read_text(encoding="utf-8")

    mapping = {}  # args left empty keep touch.yaml's value
    for arg, param in (("scale", "map.scale"), ("pitch_gain", "map.pitch_gain"), ("roll_gain", "map.roll_gain")):
        v = LaunchConfiguration(arg).perform(context)
        if v:
            mapping[param] = float(v)
    if LaunchConfiguration("gripper_button").perform(context):
        mapping["gripper.button2"] = LaunchConfiguration("gripper_button").perform(context) == "true"

    return [Node(
        package="touch_driver",
        executable="touch_node",
        name="touch_driver",
        output="screen",
        parameters=[
            str(mine / "config" / "touch.yaml"),
            {"robot_description": urdf,
             "description_dir": str(desc),  # meshes for the window
             "enable_force": ParameterValue(LaunchConfiguration("enable_force"), value_type=bool),
             "max_joint_speed": ParameterValue(LaunchConfiguration("max_joint_speed"), value_type=float),
             "max_joint_accel": ParameterValue(LaunchConfiguration("max_joint_accel"), value_type=float),
             "wall.mode": LaunchConfiguration("wall_mode"),
             "study.condition": ParameterValue(LaunchConfiguration("condition"), value_type=int),
             "viewer": ParameterValue(LaunchConfiguration("viewer"), value_type=bool)},
            mapping,
        ],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("enable_force", default_value="false",
                              description="true = the Touch may push (limits from touch.yaml)"),
        DeclareLaunchArgument("max_joint_speed", default_value="2.0",
                              description="rad/s cap on the arm target (node clamps to 0.1-4.0)"),
        DeclareLaunchArgument("max_joint_accel", default_value="12.0",
                              description="rad/s^2 braking limit on the arm target, below the servos' accel"),
        DeclareLaunchArgument("wall_mode", default_value="impedance",
                              description="start mode: off, impedance or cbf ([c] in the window cycles)"),
        DeclareLaunchArgument("viewer", default_value="false",
                              description="true = no Touch: window only, drawing the SO-101 leader arm"),
        DeclareLaunchArgument("condition", default_value="0",
                              description="start in study condition 1-4 (C1-C4, F1-F4 in the window), 0 = none"),
        DeclareLaunchArgument("scale", default_value="", description="arm cm per stylus cm (empty = touch.yaml)"),
        DeclareLaunchArgument("pitch_gain", default_value="", description="stylus tilt -> gripper tilt (empty = touch.yaml)"),
        DeclareLaunchArgument("roll_gain", default_value="", description="stylus twist -> wrist roll (empty = touch.yaml)"),
        DeclareLaunchArgument("gripper_button", default_value="",
                              description="true = Touch button 2 toggles the gripper (empty = touch.yaml)"),
        OpaqueFunction(function=node),
    ])
