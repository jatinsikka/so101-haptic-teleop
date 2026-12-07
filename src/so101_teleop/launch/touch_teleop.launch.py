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
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from so101_teleop.profiles import pick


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
    return [
        Node(package="so101_teleop", executable="so101_driver", name="driver", namespace="follower",
             output="screen",
             parameters=[{"port": get("port"), "can_move": move, "hold_on_start": move,
                          "release_on_exit": False,   # a follower would drop: hold on Ctrl+C
                          "p_gain": p["p_gain"], "d_gain": p["d_gain"], "accel": p["accel"], "speed": p["speed"],
                          "p_gains": p["p_gains"], "d_gains": p["d_gains"], "accels": p["accels"],
                          "torque_limit": p["torque_limit"]}]),
        Node(package="so101_teleop", executable="teleop", name="teleop", output="screen",
             parameters=[{"max_speed": p["teleop_speed"], "engage_tolerance_rad": 0.3,
                          "gripper_source": "hold"}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(touch)),
                                 launch_arguments={"enable_force": get("enable_force"),
                                                   "max_joint_speed": p["max_joint_speed"],
                                                   "max_joint_accel": p["max_joint_accel"],
                                                   "wall_mode": get("wall_mode"),
                                                   "condition": get("condition")}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="COM3"),
        DeclareLaunchArgument("move", default_value="false", description="true = the arm may move"),
        DeclareLaunchArgument("enable_force", default_value="false"),
        DeclareLaunchArgument("condition", default_value="0", description="start in study condition 1-4 (C1-C4)"),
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
