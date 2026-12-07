"""Touch -> real SO-101: follower driver + teleop + Touch node, one command.

    ros2 launch so101_teleop touch_teleop.launch.py                      # read-only: arm never moves
    ros2 launch so101_teleop touch_teleop.launch.py move:=true           # arm follows the Touch
    ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true
    ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true fast:=true
    ros2 launch so101_teleop touch_teleop.launch.py move:=true enable_force:=true fast:=true wall_mode:=cbf

port:=COM3 by default (the 12 V follower; check with `ros2 run so101_teleop find_ports`).
Torque limit 50% in both profiles.
  profile:=stable (default): 2.5 rad/s, servo P 24 / D 24, accel 100, elbow + wrist P 28 (calm, the old feel)
  profile:=normal: 3 rad/s, P 24 / D 16, accel 160, per-joint lift/elbow/wrist (from servo_sweep, snappier)
  profile:=fast (or fast:=true): 4 rad/s, P 28 / D 16, accel 254 (reactive, not swept)
Override per run: p_gain:=20 d_gain:=16 accel:=160 torque_limit:=600 (see so101_teleop/profiles.py).
Gripper: gripper:=hapkit (default, Hapkit handle on hapkit_port:=COM6; push it to the left stop once),
  gripper:=button (Touch button 2 toggles), gripper:=hold (gripper never moves).
  grip_feedback:=auto (default: the handle stops where the gripper closed on something, except in C1-C3) | on (= auto)
  | off. F1-F3 (C1-C3) always mean no grip feedback.
  grip_mode:=proportional (default: squeeze past contact = firmer grip, felt as a stiffer handle) | fixed.
Obstacles: obstacles:=static (hard-coded: obstacle_list:="0.17 0 0.035 0.20", x y r z_top in m, ; between)
  | camera (RealSense obstacles node) | none (default).
Stylus mapping per run: pitch_gain:=-2.0 roll_gain:=1.6 scale:=2.5 (empty = touch.yaml: -1.6, 1.4, 2.0).
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from so101_teleop.profiles import pick


def obstacle_nodes(get):
    """obstacles:=static (obstacle_list, else obstacle_file, else the repo's demo layout) | camera | none."""
    src = get("obstacles")
    if src == "static":
        flat = [float(v) for v in get("obstacle_list").replace(",", " ").replace(";", " ").split()]
        path = os.path.expanduser(get("obstacle_file"))
        if not os.path.exists(path):  # a new PC: the layout measured by touch, shipped in the repo
            path = get_package_share_directory("so101_perception") + "/config/demo_obstacles.yaml"
        params = [{"obstacles": flat}] if flat else [{"file": path}]
        return [Node(package="so101_perception", executable="static_obstacles", name="static_obstacles",
                     output="screen", parameters=params)]
    if src == "camera":
        return [Node(package="so101_perception", executable="obstacles", name="obstacles", output="screen")]
    return []


def nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    move = get("move") == "true"
    p = pick(get)
    if get("arm_speed"):  # found with the tune window or servo_sweep
        v = float(get("arm_speed"))
        p["max_joint_speed"] = get("arm_speed")
        p["speed"] = max(p["speed"], min(4000, int(v * 1.25 * 4096 / 6.2832)))  # servo's own cap stays above it
        p["teleop_speed"] = max(p["teleop_speed"], v + 1.0)
    if get("brake"):
        p["max_joint_accel"] = get("brake")
    print(f"[touch_teleop] profile {p['name']} | servo P {p['p_gain']} D {p['d_gain']} accel {p['accel']} speed {p['speed']} "
          f"torque {p['torque_limit'] / 10:.0f}% | arm {p['max_joint_speed']} rad/s, brakes at {p['max_joint_accel']} rad/s^2 "
          f"(teleop cap {p['teleop_speed']})")
    names = ["pan", "lift", "elbow", "wrist", "roll", "gripper"]
    per = [f"{names[j]} P{p['p_gains'][j]} D{p['d_gains'][j]} acc{p['accels'][j]}" for j in range(6) if p["p_gains"][j] >= 0]
    if per:
        print("[touch_teleop] per joint: " + ", ".join(per))
    touch = Path(get_package_share_directory("touch_driver")) / "launch" / "touch.launch.py"
    grip = get("gripper")  # hapkit | button | hold
    hapkit = [Node(package="so101_teleop", executable="hapkit_bridge", name="hapkit_bridge", output="screen",
                   parameters=[{"port": get("hapkit_port"), "feedback": get("grip_feedback"),
                                "grip_mode": get("grip_mode")}])] if grip == "hapkit" else []
    print(f"[touch_teleop] gripper from {grip}" + (f" ({get('hapkit_port')})" if grip == "hapkit" else ""))
    return obstacle_nodes(get) + hapkit + [
        Node(package="so101_teleop", executable="so101_driver", name="driver", namespace="follower",
             output="screen",
             parameters=[{"port": get("port"), "can_move": move, "hold_on_start": move,
                          "release_on_exit": False,   # a follower would drop: hold on Ctrl+C
                          "p_gain": p["p_gain"], "d_gain": p["d_gain"], "accel": p["accel"], "speed": p["speed"],
                          "p_gains": p["p_gains"], "d_gains": p["d_gains"], "accels": p["accels"],
                          "torque_limit": p["torque_limit"]}]),
        Node(package="so101_teleop", executable="teleop", name="teleop", output="screen",
             parameters=[{"max_speed": p["teleop_speed"], "engage_tolerance_rad": 0.3,
                          "gripper_source": "hold" if grip == "hold" else "hapkit"}]),  # /hapkit/gripper_cmd
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(touch)),
                                 launch_arguments={"enable_force": get("enable_force"),
                                                   "max_joint_speed": p["max_joint_speed"],
                                                   "max_joint_accel": p["max_joint_accel"],
                                                   "wall_mode": get("wall_mode"),
                                                   "condition": get("condition"),
                                                   "scale": get("scale"), "pitch_gain": get("pitch_gain"),
                                                   "roll_gain": get("roll_gain"),
                                                   "gripper_button": "true" if grip == "button" else "false"}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="COM3"),
        DeclareLaunchArgument("move", default_value="false", description="true = the arm may move"),
        DeclareLaunchArgument("enable_force", default_value="false"),
        DeclareLaunchArgument("condition", default_value="0", description="start in study condition 1-4 (C1-C4)"),
        DeclareLaunchArgument("obstacles", default_value="none",
                              description="static (hard-coded, no camera) | camera (RealSense) | none (run one yourself)"),
        DeclareLaunchArgument("obstacle_list", default_value="",
                              description="static obstacles, 4 numbers each in m: x y r z_top; ... (empty = obstacle_file)"),
        DeclareLaunchArgument("obstacle_file", default_value="~/so101_demo/obstacles.yaml",
                              description="static obstacles file (touch_measure or the camera snapshot); "
                                          "missing = the repo's demo layout (so101_perception/config/demo_obstacles.yaml)"),
        DeclareLaunchArgument("gripper", default_value="hapkit",
                              description="hapkit (handle, read-only) | button (Touch button 2) | hold (gripper stays)"),
        DeclareLaunchArgument("hapkit_port", default_value="COM6", description="Hapkit Arduino"),
        DeclareLaunchArgument("grip_mode", default_value="proportional",
                              description="proportional (squeeze past contact = firmer grip) | fixed (James's PoC)"),
        DeclareLaunchArgument("grip_feedback", default_value="auto",
                              description="Hapkit wall when the gripper closes on something: auto = on (off in C1-C3, always) | off"),
        DeclareLaunchArgument("scale", default_value="", description="arm cm per stylus cm (empty = touch.yaml)"),
        DeclareLaunchArgument("pitch_gain", default_value="", description="stylus tilt -> gripper tilt (empty = touch.yaml)"),
        DeclareLaunchArgument("roll_gain", default_value="", description="stylus twist -> wrist roll (empty = touch.yaml)"),
        DeclareLaunchArgument("profile", default_value="stable", description="stable | normal | fast"),
        DeclareLaunchArgument("fast", default_value="false", description="true = reactive profile (overshoots)"),
        DeclareLaunchArgument("wall_mode", default_value="impedance", description="start mode: off, impedance or cbf ([c] cycles)"),
        DeclareLaunchArgument("p_gain", default_value="", description="servo P override, 0-254"),
        DeclareLaunchArgument("d_gain", default_value="", description="servo D override, 0-254"),
        DeclareLaunchArgument("accel", default_value="", description="servo acceleration override, 0-254"),
        DeclareLaunchArgument("arm_speed", default_value="", description="override the arm's speed limit [rad/s]"),
        DeclareLaunchArgument("brake", default_value="", description="override the arm's braking limit [rad/s^2]"),
        DeclareLaunchArgument("torque_limit", default_value="", description="override, 0-1000 (= 0-100%)"),
        OpaqueFunction(function=nodes),
    ])
