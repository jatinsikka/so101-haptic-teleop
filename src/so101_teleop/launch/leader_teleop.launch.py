"""SO-101 leader arm -> SO-101 follower, joint to joint, through the joint-space CBF (no forces: the leader
can't push back). Wall + camera obstacles (run so101_perception obstacles) + joint limits.

    ros2 launch so101_teleop leader_teleop.launch.py                  # read-only: the follower never moves
    ros2 launch so101_teleop leader_teleop.launch.py move:=true       # follower copies the leader
    ros2 launch so101_teleop leader_teleop.launch.py move:=true fast:=true
    ros2 launch so101_teleop leader_teleop.launch.py move:=true cbf:=false    # no safety filter (compare)

The leader (5 V, COM5) is only read: its servos are never commanded, so you move it by hand.
The follower takes over once the leader is within 0.3 rad of its pose on every joint: start with both folded.
To stop: fold the leader back to rest (the follower follows), then Ctrl+C.
Same servo profiles and overrides as touch_teleop (so101_teleop/profiles.py), except accel defaults to 254:
the leader's target is a stream of small steps, and a servo ramp brakes and restarts on every one (jerky).
smooth_hz:=8 low-passes the leader's target (2 stages, ~40 ms lag). Lower = smoother, laggier.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from so101_teleop.profiles import pick


def nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    move = get("move") == "true"
    p = pick(get)
    if not get("accel"):
        p["accel"] = 254  # no servo ramp: the smoothing below does it
    print(f"[leader_teleop] profile {p['name']} | leader {get('leader_port')} -> follower {get('port')} | servo P {p['p_gain']} "
          f"D {p['d_gain']} accel {p['accel']} | smooth {get('smooth_hz')} Hz | {p['teleop_speed']} rad/s | "
          f"CBF {get('cbf')} | "
          f"{'MOVES' if move else 'read-only'}")
    return [
        Node(package="so101_teleop", executable="so101_driver", name="driver", namespace="follower",
             output="screen",
             parameters=[{"port": get("port"), "can_move": move, "hold_on_start": move, "release_on_exit": False,
                          "p_gain": p["p_gain"], "d_gain": p["d_gain"], "accel": p["accel"], "speed": p["speed"],
                          "p_gains": p["p_gains"], "d_gains": p["d_gains"], "accels": p["accels"],
                          "torque_limit": p["torque_limit"]}]),
        Node(package="so101_teleop", executable="so101_driver", name="driver", namespace="leader_arm",
             output="screen", parameters=[{"port": get("leader_port"), "can_move": False}]),  # read only
        Node(package="so101_teleop", executable="teleop", name="teleop", output="screen",
             remappings=[("/leader/joint_states", "/leader_arm/joint_states")],
             parameters=[{"max_speed": p["teleop_speed"], "engage_tolerance_rad": 0.3,
                          "engage_source": "always", "gripper_source": "leader",
                          "smooth_hz": float(get("smooth_hz")), "cbf": get("cbf") == "true",
                          "cbf_alpha": float(get("cbf_alpha"))}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="COM3", description="follower (12 V)"),
        DeclareLaunchArgument("leader_port", default_value="COM5", description="leader arm (5 V)"),
        DeclareLaunchArgument("move", default_value="false", description="true = the follower may move"),
        DeclareLaunchArgument("profile", default_value="stable", description="stable | normal | fast"),
        DeclareLaunchArgument("fast", default_value="false", description="true = reactive profile"),
        DeclareLaunchArgument("smooth_hz", default_value="8.0", description="leader target low-pass [Hz], 0 = off"),
        DeclareLaunchArgument("cbf", default_value="true", description="joint-space CBF: wall + obstacles"),
        DeclareLaunchArgument("cbf_alpha", default_value="3.33", description="how fast it may approach a barrier [1/s]"),
        DeclareLaunchArgument("p_gain", default_value="", description="servo P override, 0-254"),
        DeclareLaunchArgument("d_gain", default_value="", description="servo D override, 0-254"),
        DeclareLaunchArgument("accel", default_value="", description="servo acceleration override, 0-254"),
        DeclareLaunchArgument("torque_limit", default_value="", description="override, 0-1000 (= 0-100%)"),
        OpaqueFunction(function=nodes),
    ])
