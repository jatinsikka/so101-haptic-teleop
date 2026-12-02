"""Servo profiles for the follower, shared by touch_teleop and leader_teleop.

p_gain: stiffness. Higher = less lag, more buzz.
d_gain: damping. Higher = less overshoot and buzz.
accel:  ramp on speed changes (x 100 steps/s^2). Lower = smoother starts/stops, a bit more lag.
max_joint_speed: the Touch target's speed limit (set in touch_node). teleop_speed: teleop's limit
(the only limit with the leader arm; a backstop above max_joint_speed with the Touch).
"""

PROFILES = {
    "normal": {"p_gain": 24, "d_gain": 32, "accel": 100, "speed": 2000, "torque_limit": 500,
               "teleop_speed": 3.0, "max_joint_speed": "2.0"},
    "fast":   {"p_gain": 28, "d_gain": 24, "accel": 254, "speed": 3000, "torque_limit": 500,
               "teleop_speed": 5.0, "max_joint_speed": "4.0"},
}


def pick(get):
    """The profile chosen by the launch args (fast:=true), with p_gain/d_gain/accel/torque_limit overrides."""
    p = dict(PROFILES["fast" if get("fast") == "true" else "normal"])
    for k, hi in (("p_gain", 254), ("d_gain", 254), ("accel", 254), ("torque_limit", 1000)):
        if get(k):
            p[k] = min(max(int(get(k)), 0), hi)
    return p
