"""teleop -- leader -> SO-101 follower. The leader is the Geomagic Touch (IK and forces live in touch_driver)
or the SO-101 leader arm (its joint angles, 1:1).

  - forwards the leader's target ONLY while engaged: /leader/engaged (Touch button 1), or always
    (engage_source "always", the leader arm: it takes over once you match the follower's pose)
  - won't start if the target is > engage_tolerance_rad from the real arm (no lunges)
  - rate-limits each joint goal (max_speed rad/s): a backstop, touch_node limits first
  - stops sending if the Touch goes quiet (stale_timeout_s): the follower holds
  - /leader/park (key [p] in the Touch window, button released): walks the arm to rest_pose
    at park_speed rad/s. Pressing button 1 cancels it

Subscribes  /leader/joint_states (5 joints by name), /leader/engaged (Bool), /leader/park (Empty),
            /follower/joint_states, /hapkit/gripper_cmd (Float64 rad, if gripper_source = hapkit)
Publishes   /follower/joint_commands  6 goals, JOINTS order

Parameters  rate_hz 100 | max_speed 3.0 rad/s | engage_tolerance_rad 0.3
            stale_timeout_s 0.25 | gripper_source "hold", "hapkit" or "leader" (the leader arm's handle)
            engage_source "topic" (/leader/engaged) or "always"
            smooth_hz 0 (off) | > 0: low-pass the leader's target (2 stages). For the leader arm, whose raw
            readings arrive as a staircase; the Touch's target is already smooth
            cbf false | true: joint-space CBF filter (cbf.py): wall + /perception/obstacles, joint limits.
            For the leader arm; the Touch path filters in touch_node. cbf_alpha 3.33 | wall_z 0.024 (= touch.yaml)
            obstacle_margin 0.01 | gripper_radius 0.03 | forearm_radius 0.03
            rest_pose (6 rad, folded) | park_speed 0.5 rad/s
            grip_lead_ticks 50 (gripper_source hapkit; 0 = off): the gripper goal stays this close to the
            gripper's position (+ 0.3 ticks per tick/s of speed, max 300). A stalled gripper then squeezes with
            a force set by this lead (~4 load per tick: 50 -> ~20% torque) instead of the full torque limit.
            From James's poc/gripper_teleop.py; poc/contact_wall.py relies on it to detect contact.
            /hapkit/grip_lead (Float64 ticks, hapkit_bridge) replaces it while fresh: proportional grip
            grip_speed_lead_ticks 60: cap on the speed part (James: up to 300 total). The goal is still that far
            ahead when the jaws hit, so it sets the impact squeeze: 50 + 60 ticks ~ 45% torque instead of ~100%.
            Max closing speed ~2.4 rad/s
            leader_feedback false | true (SO-101 leader arm only): the leader pushes back. A leader joint is pulled
            toward the follower while that follower joint is stuck (slower than feedback_stopped_rad_s 0.25) and
            more than feedback_deadband_rad 0.08 from the leader. Stuck = blocked by contact or held at a boundary
            by the CBF, so you feel both. Other joints stay limp. Publishes /leader/joint_commands (NaN = limp).
            Ported from so101_isaac's real_imitation/haptic_teleop.py. Not yet tested with users
"""

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64, Float64MultiArray

from so101_teleop.arm import JOINTS, LIMITS, TICKS_PER_RAD, fine_timers

GRIPPER = 5  # index of the gripper in JOINTS
REST_POSE = [0.0, -1.72, 1.55, 1.27, -1.54, 0.38]  # folded, sitting on its base (read off the real arm)


def feedback_goal(q_leader, q_follower, v_follower, deadband, stopped):
    """Leader goals for leader_feedback (6, NaN = limp). A joint is pulled toward the follower only where the
    follower is stuck and further than the deadband away. A lagging joint is still moving, so it never counts:
    no drag on fast moves. The pull grows from 0 at the deadband edge (a soft spring, the servo's P gain)."""
    gap = q_follower - q_leader
    stuck = (np.abs(v_follower) < stopped) & (np.abs(gap) > deadband)
    return np.where(stuck, q_leader + np.sign(gap) * (np.abs(gap) - deadband), np.nan)


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop")
        fine_timers()
        self.rate_hz = float(self.declare_parameter("rate_hz", 100.0).value)
        self.max_step = float(self.declare_parameter("max_speed", 3.0).value) / self.rate_hz  # rad per tick
        self.engage_tol = float(self.declare_parameter("engage_tolerance_rad", 0.3).value)
        self.stale_s = float(self.declare_parameter("stale_timeout_s", 0.25).value)
        self.gripper_source = self.declare_parameter("gripper_source", "hold").value
        self.grip_lead = float(self.declare_parameter("grip_lead_ticks", 50.0).value) / TICKS_PER_RAD
        self.grip_v = 0.0         # gripper speed [rad/s]
        self.lead_cmd = None      # (lead rad, time) from hapkit_bridge
        self.grip_speed_lead = float(self.declare_parameter("grip_speed_lead_ticks", 60.0).value) / TICKS_PER_RAD
        self.always_engaged = self.declare_parameter("engage_source", "topic").value == "always"
        fc = float(self.declare_parameter("smooth_hz", 0.0).value)
        self.smooth_a = 1.0 if fc <= 0 else (1 / self.rate_hz) / (1 / self.rate_hz + 1 / (2 * np.pi * fc))
        self.smooth = None        # [stage 1, stage 2] filtered targets
        self.rest = np.clip(np.array(self.declare_parameter("rest_pose", REST_POSE).value, dtype=float),
                            LIMITS[:, 0], LIMITS[:, 1])
        self.park_step = float(self.declare_parameter("park_speed", 0.5).value) / self.rate_hz
        self.cbf = None
        if self.declare_parameter("cbf", False).value:
            from ament_index_python.packages import get_package_share_directory
            from so101_teleop.cbf import JointCbf
            par = lambda name, default: float(self.declare_parameter(name, default).value)
            urdf = get_package_share_directory("so101_description") + "/urdf/so101.urdf"
            self.cbf = JointCbf(urdf, LIMITS, alpha=par("cbf_alpha", 10 / 3), wall_z=par("wall_z", 0.024),
                                margin=par("obstacle_margin", 0.01), gripper_radius=par("gripper_radius", 0.03),
                                forearm_radius=par("forearm_radius", 0.03), v_max=self.max_step * self.rate_hz)

        self.leader = None        # (5,) arm target from the leader
        self.leader_grip = None   # leader arm's gripper [rad], if it sends one
        self.leader_t = 0.0
        self.engaged = self.always_engaged
        self.follower = None      # (6,) real arm
        self.follower_v = np.zeros(6)
        self.hapkit_grip = None
        self.feedback = bool(self.declare_parameter("leader_feedback", False).value)
        self.fb_deadband = float(self.declare_parameter("feedback_deadband_rad", 0.08).value)  # gravity sag ~0.075
        self.fb_stopped = float(self.declare_parameter("feedback_stopped_rad_s", 0.25).value)
        self.fb_limp = False      # last feedback message was all limp (don't repeat it)
        self.goal = None          # (6,) last goal sent
        self.active = False       # True between an accepted engage and the next release
        self.parking = False      # walking to rest_pose

        self.create_subscription(JointState, "/leader/joint_states", self.on_leader, 10)
        self.create_subscription(Bool, "/leader/engaged", self.on_engaged, 10)
        self.create_subscription(JointState, "/follower/joint_states", self.on_follower, 10)
        self.create_subscription(Empty, "/leader/park", self.on_park, 10)
        if self.gripper_source == "hapkit":
            self.create_subscription(Float64, "/hapkit/gripper_cmd", self.on_hapkit, 10)
            self.create_subscription(Float64, "/hapkit/grip_lead", self.on_lead, 10)
        if self.cbf is not None:
            self.create_subscription(Float64MultiArray, "/perception/obstacles", self.on_obstacles, 10)
        self.pub = self.create_publisher(JointState, "/follower/joint_commands", 10)
        if self.feedback:
            self.pub_leader = self.create_publisher(JointState, "/leader/joint_commands", 10)
        self.add_on_set_parameters_callback(self.on_params)  # max_speed live (the tune window)
        self.create_timer(1.0 / self.rate_hz, self.loop)
        self.get_logger().info(f"teleop: max {self.max_step * self.rate_hz:.1f} rad/s per joint, "
                               f"gripper from {self.gripper_source}"
                               + (f" | CBF on (wall z {self.cbf.wall_z * 100:.1f} cm, alpha {self.cbf.alpha:.2f})"
                                  if self.cbf else "")
                               + (" | leader feedback on" if self.feedback else ""))

    # ---- callbacks: store only
    def on_leader(self, msg):
        q = dict(zip(msg.name, msg.position))
        if all(j in q for j in JOINTS[:5]):
            self.leader = np.array([q[j] for j in JOINTS[:5]])
            self.leader_grip = q.get("gripper")
            self.leader_t = time.monotonic()

    def on_engaged(self, msg):
        self.engaged = msg.data or self.always_engaged

    def on_follower(self, msg):
        q = dict(zip(msg.name, msg.position))
        if all(j in q for j in JOINTS):
            self.follower = np.array([q[j] for j in JOINTS])
            if len(msg.velocity) == len(msg.name):
                v = dict(zip(msg.name, msg.velocity))
                self.follower_v = np.array([v[j] for j in JOINTS])
                self.grip_v = v[JOINTS[GRIPPER]]

    def on_obstacles(self, msg):
        """[id, x, y, r, z_top] per obstacle. Odd values (NaN, huge) are skipped."""
        d = np.array(msg.data, dtype=float)
        rows = d[: len(d) // 5 * 5].reshape(-1, 5)[:, 1:]
        ok = (np.isfinite(rows).all(axis=1) & (rows[:, 2] > 0) & (rows[:, 2] < 0.3) & (rows[:, 3] > 0)
              & (rows[:, 3] < 0.5) & (np.hypot(rows[:, 0], rows[:, 1]) < 1.0))
        self.cbf.obstacles = rows[ok][:8]

    def on_params(self, params):
        for p in params:
            if p.name == "max_speed":
                if not isinstance(p.value, (int, float)) or not 0.1 <= p.value <= 6.0:
                    return SetParametersResult(successful=False, reason="max_speed must be 0.1-6.0 rad/s")
                self.max_step = float(p.value) / self.rate_hz
                if self.cbf is not None:
                    self.cbf.v_max = float(p.value)
        return SetParametersResult(successful=True)

    def on_hapkit(self, msg):
        self.hapkit_grip = msg.data

    def on_lead(self, msg):
        if 0.0 < msg.data <= 300.0:
            self.lead_cmd = (msg.data / TICKS_PER_RAD, time.monotonic())

    def on_park(self, _msg):
        if not self.active:  # the key only works released, but check anyway
            self.parking = True
            self.get_logger().info("parking: walking to the rest pose (button 1 cancels)")

    # ---- control law
    def loop(self):
        if self.leader is None or self.follower is None:
            return
        fresh = time.monotonic() - self.leader_t < self.stale_s
        if self.engaged and fresh and self.parking:
            self.parking = False
            self.get_logger().info("parking cancelled (button 1)")
        if not (self.engaged and fresh):
            if self.active:
                self.get_logger().info("released (or Touch quiet): follower holds")
            self.active = False
            self.send_feedback()  # leader limp
            if self.parking:
                self.park()
            return  # otherwise send nothing: the follower holds its last goal

        if not self.active:  # engage: only if the Touch's target starts where the real arm is
            err = np.abs(self.leader - self.follower[:5])
            if err.max() > self.engage_tol:
                hint = ("move the leader arm to match the follower's pose to take over" if self.always_engaged
                        else "is the Touch node hearing /follower/joint_states?")
                self.get_logger().warn(
                    f"not moving: leader is {err.max():.2f} rad from the real arm (joint "
                    f"{JOINTS[int(err.argmax())]}): {hint}", throttle_duration_sec=2.0)
                return
            self.active = True
            self.goal = self.follower.copy()
            self.smooth = [self.goal.copy(), self.goal.copy()]
            self.get_logger().info("engaged: following the leader")

        target = self.goal.copy()
        target[:5] = self.leader
        if self.gripper_source == "hapkit" and self.hapkit_grip is not None:
            target[GRIPPER] = self.hapkit_grip
        elif self.gripper_source == "leader" and self.leader_grip is not None:
            target[GRIPPER] = self.leader_grip
        target = np.clip(target, LIMITS[:, 0], LIMITS[:, 1])
        if self.smooth_a < 1.0:  # two 1st-order low-passes: smooth position AND speed
            a, s = self.smooth_a, self.smooth
            s[0] += a * (target - s[0])
            s[1] += a * (s[0] - s[1])
            target = s[1].copy()
        if self.cbf is not None:  # arm joints: the closest safe joint speeds (cbf.py); gripper: rate limit
            q_dot = np.clip((target[:5] - self.goal[:5]) * self.rate_hz, -self.max_step * self.rate_hz,
                            self.max_step * self.rate_hz)
            self.goal[:5] += self.cbf.filter(self.goal[:5], q_dot) / self.rate_hz
            self.goal[GRIPPER] += np.clip(target[GRIPPER] - self.goal[GRIPPER], -self.max_step, self.max_step)
            if self.cbf.last["active"]:
                self.get_logger().info(f"CBF holding back: {', '.join(self.cbf.last['active'])}",
                                       throttle_duration_sec=1.0)
        else:  # rate limit relative to the last goal: smooth even if the target jumps
            self.goal = self.goal + np.clip(target - self.goal, -self.max_step, self.max_step)
        if self.gripper_source == "hapkit" and self.grip_lead > 0 and self.follower is not None:
            base = self.grip_lead
            if self.lead_cmd and time.monotonic() - self.lead_cmd[1] < 0.1:
                base = self.lead_cmd[0]  # proportional: firmer the further the handle is squeezed past contact
            lead = min(300 / TICKS_PER_RAD, base + min(0.3 * abs(self.grip_v), self.grip_speed_lead))  # grip force limit
            pos = self.follower[GRIPPER]
            self.goal[GRIPPER] = np.clip(self.goal[GRIPPER], pos - lead, pos + lead)
        self.send(self.goal)
        self.send_feedback()

    def send_feedback(self):
        """leader_feedback: pull stuck joints of the leader toward the follower; limp when not engaged."""
        if not self.feedback:
            return
        if not self.active or self.leader is None or self.follower is None:
            if self.fb_limp:
                return
            cmd, self.fb_limp = np.full(6, np.nan), True
        else:
            q_leader = np.append(self.leader, np.nan if self.leader_grip is None else self.leader_grip)
            cmd = feedback_goal(q_leader, self.follower, self.follower_v, self.fb_deadband, self.fb_stopped)
            if self.gripper_source != "leader":
                cmd[GRIPPER] = np.nan  # the leader's handle isn't driving the gripper
            cmd = np.clip(cmd, LIMITS[:, 0], LIMITS[:, 1])  # NaN stays NaN
            self.fb_limp = False
        self.send(cmd, self.pub_leader)

    def park(self):
        """One step toward the rest pose, slower than teleop."""
        if self.goal is None:
            self.goal = self.follower.copy()
        self.goal = self.goal + np.clip(self.rest - self.goal, -self.park_step, self.park_step)
        self.send(self.goal)
        if np.abs(self.rest - self.goal).max() < 1e-6:
            self.parking = False
            self.get_logger().info("parked: safe to Ctrl+C")

    def send(self, goal, pub=None):
        """6 joint goals, JOINTS order, to the follower (or another arm's joint_commands)."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = goal.tolist()
        (pub or self.pub).publish(msg)


def main():
    rclpy.init()
    node = Teleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
