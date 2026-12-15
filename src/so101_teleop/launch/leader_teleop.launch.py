"""SO-101 leader arm -> SO-101 follower, joint to joint, through the joint-space CBF. Wall + obstacles + joint
limits. With leader_feedback:=true the leader pushes back where the follower is stopped (contact, or a boundary).

    ros2 launch so101_teleop leader_teleop.launch.py                  # read-only: the follower never moves
    ros2 launch so101_teleop leader_teleop.launch.py move:=true       # follower copies the leader
    ros2 launch so101_teleop leader_teleop.launch.py move:=true leader_feedback:=true  # + the leader pushes back
    ros2 launch so101_teleop leader_teleop.launch.py move:=true fast:=true
    ros2 launch so101_teleop leader_teleop.launch.py move:=true cbf:=false    # no safety filter (compare)

The leader (5 V, COM5) is only read by default: you move it by hand. leader_feedback:=true (needs move:=true)
turns its servos on joint by joint, only while the follower is stuck there: a soft spring (P leader_p_gain 8)
capped at leader_torque_limit 150 (15 %), so you can always overpower it. The rest stays limp.
Feasibility only: added after the study, not yet tested with users (the study used the Touch).
The follower takes over once the leader is within 0.3 rad of its pose on every joint: start with both folded.
To stop: fold the leader back to rest (the follower follows), then Ctrl+C.
Same servo profiles and overrides as touch_teleop (so101_teleop/profiles.py), except accel defaults to 254:
the leader's target is a stream of small steps, and a servo ramp brakes and restarts on every one (jerky).
smooth_hz:=8 low-passes the leader's target (2 stages, ~40 ms lag). Lower = smoother, laggier.
The CHAI3D window opens too (no Touch needed): ghost = the leader in your hand, solid = the real arm.
gui:=false = no window.
obstacles:=static | camera | none, obstacle_list:=... (as touch_teleop).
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
    feedback = move and get("leader_feedback") == "true"  # read-only follower: everything looks stuck
    p = pick(get)
    if not get("accel"):
        p["accel"] = 254  # no servo ramp: the smoothing below does it
        p["accels"] = [-1] * 6  # per-joint accels too (the stable profile's elbow/wrist 100 would ramp)
    print(f"[leader_teleop] profile {p['name']} | leader {get('leader_port')} -> follower {get('port')} | servo P {p['p_gain']} "
          f"D {p['d_gain']} accel {p['accel']} | smooth {get('smooth_hz')} Hz | {p['teleop_speed']} rad/s | "
          f"CBF {get('cbf')} | leader feedback {'on' if feedback else 'off'} | "
          f"{'MOVES' if move else 'read-only'}")
    leader = {"port": get("leader_port"), "can_move": False}  # read only
    if feedback:  # starts limp; torque only on stuck joints; limp again on exit
        leader.update({"can_move": True, "hold_on_start": False, "release_on_exit": True,
                       "p_gain": int(get("leader_p_gain")), "torque_limit": int(get("leader_torque_limit"))})
    gui = []
    if get("gui") == "true":  # the CHAI3D window, without the Touch: ghost = leader arm, solid = real arm
        touch = Path(get_package_share_directory("touch_driver")) / "launch" / "touch.launch.py"
        gui = [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(touch)), launch_arguments={
            "viewer": "true", "wall_mode": "cbf" if get("cbf") == "true" else "off"}.items())]
    return obstacle_nodes(get) + gui + [
        Node(package="so101_teleop", executable="so101_driver", name="driver", namespace="follower",
             output="screen",
             parameters=[{"port": get("port"), "can_move": move, "hold_on_start": move, "release_on_exit": False,
                          "p_gain": p["p_gain"], "d_gain": p["d_gain"], "accel": p["accel"], "speed": p["speed"],
                          "p_gains": p["p_gains"], "d_gains": p["d_gains"], "accels": p["accels"],
                          "torque_limit": p["torque_limit"]}]),
        Node(package="so101_teleop", executable="so101_driver", name="driver", namespace="leader_arm",
             output="screen", parameters=[leader]),
        Node(package="so101_teleop", executable="teleop", name="teleop", output="screen",
             remappings=[("/leader/joint_states", "/leader_arm/joint_states"),
                         ("/leader/joint_commands", "/leader_arm/joint_commands")],
             parameters=[{"max_speed": p["teleop_speed"], "engage_tolerance_rad": 0.3,
                          "engage_source": "always", "gripper_source": "leader",
                          "smooth_hz": float(get("smooth_hz")), "cbf": get("cbf") == "true",
                          "cbf_alpha": float(get("cbf_alpha")), "leader_feedback": feedback}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="COM3", description="follower (12 V)"),
        DeclareLaunchArgument("leader_port", default_value="COM5", description="leader arm (5 V)"),
        DeclareLaunchArgument("move", default_value="false", description="true = the follower may move"),
        DeclareLaunchArgument("profile", default_value="stable", description="stable | normal | fast"),
        DeclareLaunchArgument("fast", default_value="false", description="true = reactive profile"),
        DeclareLaunchArgument("obstacles", default_value="none",
                              description="static (hard-coded, no camera) | camera (RealSense) | none (run one yourself)"),
        DeclareLaunchArgument("obstacle_list", default_value="",
                              description="static obstacles, 4 numbers each in m: x y r z_top; ... (empty = obstacle_file)"),
        DeclareLaunchArgument("obstacle_file", default_value="~/so101_demo/obstacles.yaml",
                              description="static obstacles file (touch_measure or the camera snapshot); "
                                          "missing = the repo's demo layout (so101_perception/config/demo_obstacles.yaml)"),
        DeclareLaunchArgument("gui", default_value="true", description="CHAI3D window (no Touch needed)"),
        DeclareLaunchArgument("smooth_hz", default_value="8.0", description="leader target low-pass [Hz], 0 = off"),
        DeclareLaunchArgument("cbf", default_value="true", description="joint-space CBF: wall + obstacles"),
        DeclareLaunchArgument("cbf_alpha", default_value="3.33", description="how fast it may approach a barrier [1/s]"),
        DeclareLaunchArgument("leader_feedback", default_value="false",
                              description="true = the leader pushes back where the follower is stuck (needs move:=true)"),
        DeclareLaunchArgument("leader_p_gain", default_value="8", description="leader servo P when pushing (soft)"),
        DeclareLaunchArgument("leader_torque_limit", default_value="150",
                              description="leader push cap, 0-1000 (150 = 15 %: you can always overpower it)"),
        DeclareLaunchArgument("p_gain", default_value="", description="servo P override, 0-254"),
        DeclareLaunchArgument("d_gain", default_value="", description="servo D override, 0-254"),
        DeclareLaunchArgument("accel", default_value="", description="servo acceleration override, 0-254"),
        DeclareLaunchArgument("torque_limit", default_value="", description="override, 0-1000 (= 0-100%)"),
        OpaqueFunction(function=nodes),
    ])
