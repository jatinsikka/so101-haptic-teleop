"""Hapkit handle <-> gripper: the handle drives the gripper, and (C4 / free play) the handle stops where the
gripper closed on something, so you feel the object.

    ros2 run so101_teleop hapkit_bridge --ros-args -p port:=COM6

Needs James's firmware (poc/hapkit_gripper, m4.1): "P <xh>" in cm every 5 ms; walls with "W <x_c> <k>".

Handle -> gripper, as poc/gripper_teleop.py: left stop = closed, the first 20% of travel stays closed,
then linear to open at the right stop. Published on /hapkit/gripper_cmd (Float64, rad); teleop sends it
to the arm while button 1 is held.

Contact (poc/contact_wall.py, James's logic): the gripper has nearly stopped while its goal (teleop's
/follower/joint_commands) is still well below it. The contact point is where the handle was asking for
that gripper position; d = how far the handle is squeezed past it [cm].

Proportional grip (grip_mode "proportional"): both ends follow d, so what you feel tracks the real grip force.
  gripper: /hapkit/grip_lead = lead_base + lead_per_cm * d ticks (max lead_max). teleop keeps the gripper goal
           that far ahead of the gripper; a stalled servo pushes ~4 load units per tick (50 -> ~20% torque)
  handle:  the wall is a spring, wall_k * d PWM (firmware cap 400): firmer the harder you squeeze
grip_mode "fixed": lead stays lead_base (James's PoC: the same light grip however hard you squeeze).
feedback "auto"/"on": the wall is off in C1-C3 (F1-F3, from /touch/metrics), on in C4 and outside the study.
The study condition always wins ("on" used to force it on in C1-C3 too). "off": never.
Impact tap (wall_type "surface"): a decaying sinusoid, tap_freq_hz (20) fading to 1% in tap_decay_s (0.25).
Without feedback contact and d are still tracked, so C1-C3 grip exactly like C4, just without feeling it.
No wall unless you're engaged (fresh teleop goals) and the gripper's state is fresh.
The firmware drops the wall by itself 250 ms after the last command.

Also publishes /hapkit/grip (Float64MultiArray, for trial_logger):
  [xh from the left stop cm, d cm, lead ticks, in contact 0/1, feedback on 0/1]

xh is relative to wherever the handle was when the port opened (opening it resets the Arduino).
The left stop is the lowest xh seen, so push the handle to the left stop once after starting.
"""

import re
import time

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray

from so101_teleop.arm import JOINTS, TICKS_PER_RAD, ZERO_TICK, fine_timers
from so101_teleop.contact_wall import WALL_SPRING, WALL_SURFACE, ContactWall

SAMPLE = re.compile(rb"P (-?\d+(?:\.\d+)?)")
BOOT = b"# hapkit_gripper"
GRIP = JOINTS[5]
FRESH_S = 0.1  # teleop goals / gripper state older than this: not engaged, no wall


class NullSerial:
    """Swallows the wall commands while feedback is off: contact is still tracked, the motor stays off."""

    def write(self, data):
        pass


def ticks(rad):
    return rad * TICKS_PER_RAD + ZERO_TICK


class HapkitBridge(Node):
    def __init__(self):
        super().__init__("hapkit_bridge")
        fine_timers()  # else Windows runs the 5 ms timer at ~70 Hz: contact seen up to 15 ms later
        par = lambda name, default: self.declare_parameter(name, default).value
        self.span = par("span_cm", 15.57)              # handle stop to stop, measured by James
        self.dead = par("closed_fraction", 0.20)       # share of travel from the left stop that stays closed
        self.closed = par("closed_rad", 0.0)
        self.open = par("open_rad", 1.5)               # arm.py caps the gripper at 1.745
        self.stale_s = par("stale_s", 0.25)
        self.feedback = par("feedback", "auto")        # auto | on | off
        wall_k = par("wall_k", 150.0)                  # PWM per cm of d; firmware caps k at 300, PWM at 400
        wall_type = par("wall_type", WALL_SURFACE)     # surface (wall + tap on impact) | spring
        self.tap = (par("tap_freq_hz", 20.0), par("tap_decay_s", 0.25))  # James. 40 Hz / 0.15 s felt weaker (friction)
        self.proportional = par("grip_mode", "proportional") != "fixed"
        self.lead_base = par("lead_base", 50.0)        # ticks: grip at first contact (~20% torque)
        self.lead_per_cm = par("lead_per_cm", 75.0)    # ticks per cm squeezed past contact
        self.lead_max = par("lead_max", 200.0)         # ticks: firmest grip (2 cm past contact)
        landing = par("wall_landing_cm_s", 12.0)       # wall slides from the handle to contact (James: 6). Faster =
                                                       # force sooner (150 PWM in ~80 ms), slower = gentler
        port = par("port", "COM6")

        self.ser = serial.Serial(port, 115200, timeout=0, write_timeout=0.01)
        self.buf = b""
        self.firmware = None
        self.left = None       # left stop [cm], lowest xh seen
        self.xh = None
        self.last = time.monotonic()
        self.warned = False
        self.condition = 0
        self.grip = None       # (position rad, speed rad/s, time)
        self.goal = None       # (teleop's gripper goal rad, time)

        ticks_per_cm = (self.open - self.closed) * TICKS_PER_RAD / ((1 - self.dead) * self.span)
        self.null = NullSerial()
        # release_closing_ticks 250: a firmer grip compresses the cup a bit; only a real slip (> ~0.4 rad) releases
        self.wall = ContactWall(self.null, self.to_handle, wall_k,
                                WALL_SPRING if wall_type == WALL_SPRING else WALL_SURFACE, ticks_per_cm,
                                landing_speed=landing, release_closing_ticks=250 if self.proportional else 30,
                                stop_speed=par("stop_speed", 60.0) or None)  # 0 = James's thresholds only
        self.d = 0.0
        self.lead = self.lead_base
        self.surface = wall_type != WALL_SPRING
        self.configured = False
        self.t_start = time.monotonic()
        self.fw_warned = False

        self.pub = self.create_publisher(Float64, "/hapkit/gripper_cmd", 10)
        self.pub_lead = self.create_publisher(Float64, "/hapkit/grip_lead", 10)
        self.pub_grip = self.create_publisher(Float64MultiArray, "/hapkit/grip", 10)
        self.create_subscription(JointState, "/follower/joint_states", self.on_state, 10)
        self.create_subscription(JointState, "/follower/joint_commands", self.on_goal, 10)
        self.create_subscription(Float64MultiArray, "/touch/metrics", self.on_metrics, 10)
        self.create_timer(0.005, self.tick)
        mode = (f"proportional (lead {self.lead_base:.0f} + {self.lead_per_cm:.0f}/cm, max {self.lead_max:.0f})"
                if self.proportional else f"fixed (lead {self.lead_base:.0f})")
        self.get_logger().info(f"Hapkit on {port}, grip {mode}, feedback {self.feedback} (never in C1-C3) ({wall_type}, "
                               f"k {wall_k:.0f}, tap {self.tap[0]:.0f} Hz / {self.tap[1]:.2f} s). Push the handle to the LEFT stop once")

    # ---- inputs
    def on_state(self, msg):
        if GRIP in msg.name:
            i = msg.name.index(GRIP)
            v = msg.velocity[i] if len(msg.velocity) > i else 0.0
            self.grip = (msg.position[i], v, time.monotonic())

    def on_goal(self, msg):
        if GRIP in msg.name:
            self.goal = (msg.position[msg.name.index(GRIP)], time.monotonic())

    def on_metrics(self, msg):
        if len(msg.data) > 9:
            self.condition = int(msg.data[9])

    def read(self):
        self.buf += self.ser.read(self.ser.in_waiting or 1)
        *lines, self.buf = self.buf.split(b"\n")
        self.buf = self.buf[-64:]  # garbage guard: no valid line is this long
        for line in lines:
            line = line.strip()
            if line.startswith(BOOT):
                if self.xh is not None:  # reset mid-run: xh re-zeroed somewhere else
                    self.get_logger().warn("Hapkit reset: push the handle to the LEFT stop again")
                    self.wall_off()
                self.firmware, self.left, self.xh, self.configured = line, None, None, False
                continue
            m = SAMPLE.match(line)
            if m:
                self.xh = float(m.group(1))
                self.left = self.xh if self.left is None else min(self.left, self.xh)
                self.last = time.monotonic()

    # ---- mapping
    def opening(self, xh):
        travel = xh - self.left - self.dead * self.span
        return min(1.0, max(0.0, travel / ((1 - self.dead) * self.span)))

    def to_handle(self, gripper_ticks):
        """Gripper ticks -> the handle position that asks for them (inverse of the mapping)."""
        rad = (gripper_ticks - ZERO_TICK) / TICKS_PER_RAD
        o = min(1.0, max(0.0, (rad - self.closed) / (self.open - self.closed)))
        return self.left + self.dead * self.span + o * (1 - self.dead) * self.span

    def feedback_on(self):
        if self.feedback == "off" or not (self.firmware and b"m4.1" in self.firmware):
            return False
        return self.condition not in (1, 2, 3)  # C1-C3 are the no-feedback conditions, whatever "feedback" says

    def wall_off(self):
        """End contact and make sure the motor is off (R on the real port, even while feedback is off)."""
        self.wall.stop()
        if self.wall.ser is not self.ser:
            self.wall.ser = self.ser
            self.wall.stop()

    # ---- loop
    def tick(self):
        self.read()
        now = time.monotonic()
        if self.xh is None:
            return
        if now - self.last > self.stale_s:
            if not self.warned:
                self.get_logger().warn("no Hapkit data: gripper holds its last command")
                self.warned = True
            if self.wall.in_contact:
                self.wall_off()
            return
        self.warned = False
        if self.firmware is None and now - self.t_start > 3.0 and not self.fw_warned and self.feedback != "off":
            self.get_logger().warn("no firmware line from the Hapkit (expects poc/hapkit_gripper m4.1): no grip feedback")
            self.fw_warned = True
        self.pub.publish(Float64(data=self.closed + self.opening(self.xh) * (self.open - self.closed)))
        self.contact(now)

    def contact(self, now):
        if self.surface and not self.configured and self.feedback_on():
            port, self.wall.ser = self.wall.ser, self.ser
            self.wall.configure_surface(*self.tap)  # tap shape, on the real port; after boot, so the firmware hears it
            self.wall.ser = port
            self.configured = True
        live = (self.grip is not None and self.goal is not None
                and now - self.grip[2] < FRESH_S and now - self.goal[1] < FRESH_S)
        fb = self.feedback_on()
        if not live:
            if self.wall.in_contact:
                self.wall_off()
                self.get_logger().info("grip contact ended (not engaged)")
            self.publish_grip(fb)
            return
        port = self.ser if fb else self.null
        if self.wall.ser is not port:  # feedback switched (F1-F4): motor off now, or the wall back within 20 ms
            if port is self.null and self.wall.in_contact:
                self.ser.write(b"R\n")
            self.wall.ser = port
        pos, speed, _ = self.grip
        event = self.wall.update(now, self.xh, ticks(pos), ticks(self.goal[0]), speed * TICKS_PER_RAD)
        if event == "contact":
            self.get_logger().info(f"grip contact at {self.wall.x_c - self.left:.1f} cm from the left stop"
                                   + ("" if fb else " (no feedback)"))
        elif event == "released":
            self.get_logger().info("grip released")
        self.publish_grip(fb, now)

    def publish_grip(self, fb, now=None):
        """d [cm] past the rendered wall -> grip lead for teleop, + the log message."""
        self.d = 0.0
        if self.wall.in_contact and now is not None:
            self.d = max(0.0, self.wall._wall_position(now) - self.xh)  # same wall the spring pushes from
        lead = self.lead_base
        if self.proportional:
            lead = min(self.lead_max, self.lead_base + self.lead_per_cm * self.d)
        self.lead = lead
        self.pub_lead.publish(Float64(data=lead))
        self.pub_grip.publish(Float64MultiArray(data=[self.xh - self.left, self.d, lead,
                                                      float(self.wall.in_contact), float(fb)]))

    def close(self):
        try:
            self.wall_off()  # sends R: wall off now, not after the watchdog
            self.ser.flush()
        finally:
            self.ser.close()


def main():
    rclpy.init()
    node = HapkitBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
