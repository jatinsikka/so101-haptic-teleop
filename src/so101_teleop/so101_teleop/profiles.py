"""Servo profiles for the follower, shared by touch_teleop and leader_teleop.

p_gain: stiffness. Higher = less lag, more buzz.
d_gain: damping. Higher = less overshoot and buzz.
accel:  ramp on speed changes (x 100 steps/s^2). Lower = smoother starts/stops, a bit more lag.
max_joint_speed: the Touch target's speed limit (set in touch_node). teleop_speed: teleop's limit
(the only limit with the leader arm; a backstop above max_joint_speed with the Touch).
max_joint_accel: how hard the Touch target may brake, set from accel (80 % of what the servo can do), so a
servo is never asked to stop faster than it can. Otherwise it overshoots and swings back.
"""

# From servo_sweep (12-06): D above ~32 makes these servos buzz (1-1.5 deg, never settles), so D stays low.
# speed = the servo's own cap (steps/s, 2500 = 3.8 rad/s), kept above max_joint_speed.
# joints: per-joint (P, D, accel) on top of the shared values, from servo_sweep --per-joint (12-06).
#   lift (1): low D settles fastest under gravity; P 28+ overshoots. elbow (2) and wrist (3): P 32, less sag.
#   Combined move: 600 vs 640 cost with the shared values (~30 ms faster to still, 0.4 deg less sag).
# stable (default): the old profile's calm feel (soft servo ramp, accel 100, moderate speed) plus the clear wins
#   from the sweep: D 24 instead of 32 (32 sometimes buzzed), elbow and wrist P 28 (less sag), braking matched to
#   the servo ramp (12 rad/s^2), 2.5 rad/s instead of 2.
PROFILES = {
    "stable": {"p_gain": 24, "d_gain": 24, "accel": 100, "speed": 2100, "torque_limit": 500,
               "teleop_speed": 3.5, "max_joint_speed": "2.5",
               "joints": {2: (28, 16, 100), 3: (28, 16, 100)}},
    "normal": {"p_gain": 24, "d_gain": 16, "accel": 160, "speed": 2500, "torque_limit": 500,
               "teleop_speed": 4.0, "max_joint_speed": "3.0",
               "joints": {1: (24, 8, 254), 2: (32, 24, 160), 3: (32, 24, 254)}},
    "fast":   {"p_gain": 28, "d_gain": 16, "accel": 254, "speed": 3300, "torque_limit": 500,
               "teleop_speed": 5.0, "max_joint_speed": "4.0"},
}


def pick(get):
    """The profile chosen by the launch args (profile:=stable|normal|fast, fast:=true = fast), with p_gain/d_gain/accel/torque_limit overrides."""
    name = "fast" if get("fast") == "true" else (get("profile") or "stable")
    if name not in PROFILES:
        raise ValueError(f"profile:={name}? Use one of {', '.join(PROFILES)}")
    p = dict(PROFILES[name], name=name)
    joints = dict(p.pop("joints", {}))
    for k, hi in (("p_gain", 254), ("d_gain", 254), ("accel", 254), ("torque_limit", 1000)):
        if get(k):
            p[k] = min(max(int(get(k)), 0), hi)
            if k != "torque_limit":
                joints = {}  # an override means "this value on every servo"
    # per-joint lists for the driver, -1 = use the shared value
    p["p_gains"] = [joints[j][0] if j in joints else -1 for j in range(6)]
    p["d_gains"] = [joints[j][1] if j in joints else -1 for j in range(6)]
    p["accels"] = [joints[j][2] if j in joints else -1 for j in range(6)]
    servo_accel = p["accel"] * 100 * 2 * 3.14159 / 4096 if p["accel"] else 50.0  # rad/s^2 (0 = no servo limit)
    p["max_joint_accel"] = f"{0.8 * servo_accel:.1f}"
    return p
