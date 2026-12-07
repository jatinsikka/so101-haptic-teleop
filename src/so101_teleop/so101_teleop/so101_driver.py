"""so101_driver -- one SO-101 arm as a ROS node (run in a namespace, e.g. follower).

Publishes   joint_states    JointState  JOINTS order; position rad, velocity rad/s, effort = load -1..1
            temperatures    Float64MultiArray  6 servo temperatures [C], JOINTS order, 1 Hz
Subscribes  joint_commands  JointState  6 positions rad, JOINTS order; NaN = torque off (limp)
Topics are relative, so the namespace applies (/follower/joint_states).

Parameters  port "COM3" | rate_hz 100 | can_move false (= never writes) | hold_on_start
            p_gain, d_gain, speed, accel, torque_limit (-1 = leave as is) | release_on_exit
            p_gains, d_gains, accels: 6 ints each, per joint on top of the shared values (-1 = shared)

Only the timer touches the serial port; the subscriber just stores the latest command.
p_gain, d_gain, accel can be changed live (ros2 param set, or the tune window): the timer writes them.
"""

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from so101_teleop.arm import JOINTS, MAX_TEMP_C, WARN_TEMP_C, Arm, fine_timers

HOT_HOLD_S = 5.0  # a hot reading must last this long before the stop (one-off readings don't freeze the arm)


class So101Driver(Node):
    def __init__(self):
        super().__init__("so101_driver")
        port = self.declare_parameter("port", "COM3").value
        fine_timers()
        rate_hz = float(self.declare_parameter("rate_hz", 100.0).value)
        self.temp_every = max(1, int(rate_hz))  # overheat check once a second
        self.can_move = bool(self.declare_parameter("can_move", False).value)
        hold_on_start = bool(self.declare_parameter("hold_on_start", False).value)
        gains = {k: int(self.declare_parameter(k, -1).value)
                 for k in ("p_gain", "d_gain", "speed", "accel", "torque_limit")}
        per_joint = {k: list(self.declare_parameter(k, [-1] * 6).value) for k in ("p_gains", "d_gains", "accels")}
        self.release_on_exit = bool(self.declare_parameter("release_on_exit", False).value)

        self.arm = Arm(port, can_move=self.can_move)  # can_move=False: every write is a no-op
        self.cmd = None             # latest command (6,), applied once in loop()
        self.torque_on = [False] * 6
        self.overheated = False
        self.hot_since = None       # when temps first hit MAX_TEMP_C (stop only if it stays there HOT_HOLD_S)
        self.ticks = 0
        if self.can_move:
            self.arm.configure(**{k: v for k, v in gains.items() if v >= 0})
            for j in range(6):  # then the per-joint values
                pj = {name: per_joint[k][j] for k, name in (("p_gains", "p_gain"), ("d_gains", "d_gain"),
                                                          ("accels", "accel")) if per_joint[k][j] >= 0}
                if pj:
                    self.arm.configure(**pj, joints=[j])
                    self.get_logger().info(f"{JOINTS[j]}: {pj}")
            if hold_on_start:  # goal = here, then torque on: nothing jumps
                self.arm.hold_here()
                self.torque_on = [True] * 6

        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.pub_temp = self.create_publisher(Float64MultiArray, "temperatures", 10)
        self.create_subscription(JointState, "joint_commands", self.on_command, 10)
        self.gains_pending = {}  # live gain changes, written by loop() (the only one on the serial port)
        self.add_on_set_parameters_callback(self.on_params)
        self.create_timer(1.0 / rate_hz, self.loop)
        self.get_logger().info(f"{port}: {self.arm.voltage():.1f} V | "
                               f"{'CAN MOVE' if self.can_move else 'read-only'} | {rate_hz:.0f} Hz")

    def on_params(self, params):
        for p in params:
            if p.name in ("p_gain", "d_gain", "accel"):
                if not isinstance(p.value, int) or not 0 <= p.value <= 254:
                    return SetParametersResult(successful=False, reason=f"{p.name} must be an int 0-254")
                self.gains_pending[p.name] = p.value
        return SetParametersResult(successful=True)

    def on_command(self, msg):
        if len(msg.position) != 6:
            self.get_logger().warn(f"joint_commands needs 6 positions, got {len(msg.position)}",
                                   throttle_duration_sec=2.0)
            return
        self.cmd = np.array(msg.position, dtype=float)

    def loop(self):
        # 1. read + publish
        try:
            q, dq, load = self.arm.read_state()
        except RuntimeError as e:  # a servo didn't answer: skip this tick
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = q.tolist()
        msg.velocity = dq.tolist()
        msg.effort = load.tolist()
        self.pub.publish(msg)

        # 2. temperatures ~1/s: published, and too hot -> stop obeying (servos hold their last goal)
        self.ticks += 1
        if self.ticks % self.temp_every == 0:
            try:
                temps = self.arm.temperatures()
                self.pub_temp.publish(Float64MultiArray(data=[float(t) for t in temps]))
                hot = JOINTS[temps.index(max(temps))]
                if self.can_move and not self.overheated:  # read-only or already stopped: nothing to do
                    self.check_heat(temps, hot)
            except RuntimeError:
                pass

        # 3. live gain changes
        if self.gains_pending and self.can_move:
            gains, self.gains_pending = self.gains_pending, {}
            try:
                self.arm.configure(**gains)
                self.get_logger().info(f"servo gains now {gains} (live)")
            except RuntimeError as e:
                self.get_logger().warn(f"gain change failed: {e}")

        # 4. apply the latest command once
        if self.cmd is None or not self.can_move or self.overheated:
            return
        cmd, self.cmd = self.cmd, None
        live = [j for j in range(6) if np.isfinite(cmd[j])]
        off = [j for j in range(6) if not np.isfinite(cmd[j]) and self.torque_on[j]]
        if off:
            self.arm.set_torque(off, False)
            for j in off:
                self.torque_on[j] = False
        if live:
            self.arm.send_targets(np.where(np.isfinite(cmd), cmd, q), joints=live)  # goal first...
            on = [j for j in live if not self.torque_on[j]]
            if on:  # ...then torque, so a limp joint doesn't jump to an old goal
                self.arm.set_torque(on, True)
                for j in on:
                    self.torque_on[j] = True

    def check_heat(self, temps, hot):
        """Stop obeying only if a servo stays at MAX_TEMP_C for HOT_HOLD_S (a one-off reading won't freeze it)."""
        now = time.monotonic()
        if max(temps) >= MAX_TEMP_C:
            if self.hot_since is None:
                self.hot_since = now
            if now - self.hot_since >= HOT_HOLD_S:
                self.overheated = True
                self.get_logger().error(f"OVERHEAT {temps} C >= {MAX_TEMP_C} ({hot}) for {HOT_HOLD_S:.0f} s: "
                                        f"ignoring commands (holding). Let it cool, then restart")
            else:
                self.get_logger().warn(f"{hot} at {max(temps)} C >= {MAX_TEMP_C}: stopping if it stays there "
                                       f"{HOT_HOLD_S:.0f} s", throttle_duration_sec=1.0)
            return
        if self.hot_since is not None:
            self.hot_since = None
            self.get_logger().info(f"back under {MAX_TEMP_C} C ({max(temps)} C): carrying on")
        if max(temps) >= WARN_TEMP_C:
            self.get_logger().warn(f"{hot} at {max(temps)} C (stop at {MAX_TEMP_C}): is it pushing on "
                                   f"something? Ease off", throttle_duration_sec=3.0)

    def shutdown(self):
        # follower: keep holding (it would drop). torque_limit lives in RAM, so restore it.
        if self.can_move and self.release_on_exit:
            try:
                self.arm.set_torque(range(6), False)
                self.arm.configure(torque_limit=1000)
            except RuntimeError:
                pass
        self.arm.close()


def main():
    rclpy.init()
    node = So101Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
