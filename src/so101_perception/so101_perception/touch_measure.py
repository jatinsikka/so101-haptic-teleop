"""touch_measure -- measure where the demo objects are by touching them with the arm. Listen-only (never moves it).

    1. arm limp: hold it, power-cycle its 12 V, then the driver read-only:
         ros2 run so101_teleop so101_driver --ros-args -r __ns:=/follower -p port:=COM3
    2. ros2 run so101_perception touch_measure
    3. rest the jaw TIP against an object's SIDE (any angle, light touch), hold ~1 s, pull 2 cm away, next spot.
       3+ spots per object, spread around it. Not the top.

After each touch it refits that object (circle with its known radius from config/demo_objects.yaml) and rewrites
~/so101_demo/obstacles.yaml. Objects you don't touch keep their old positions. Touches more than 8 mm off the
circle (the side of a jaw instead of its tip) are dropped. Ctrl+C when done.
Why touch: the positions come from the same arm model the barrier uses, so they match it to ~2-3 mm
(the camera was 3-5 cm off).
"""

import os
import time
from collections import deque

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState

from so101_perception import snapshot
from so101_perception.geometry import ArmModel

STILL_M, STILL_S = 0.003, 1.0  # a touch: the tip moves < 3 mm for 1 s
REARM_M = 0.02                 # then move 2 cm before the next one counts
NEAR_M = 0.06                  # within 6 cm of an object's outline


class TouchMeasure(Node):
    def __init__(self):
        super().__init__("touch_measure")
        share = get_package_share_directory("so101_perception")
        self.out = os.path.expanduser(self.declare_parameter("file", str(snapshot.SNAPSHOT_FILE)).value)
        objects_file = self.declare_parameter("objects_file", share + "/config/demo_objects.yaml").value
        self.objects = snapshot.load_objects(objects_file)
        start = self.out if os.path.exists(self.out) else share + "/config/demo_obstacles.yaml"
        known = snapshot.load_centres(start)
        self.centres = {n: known.get(n, (0.30, 0.0)) for n in self.objects}
        self.pts = {n: [] for n in self.objects}
        self.arm = ArmModel(get_package_share_directory("so101_description") + "/urdf/so101.urdf")
        self.hist = deque()
        self.last = None
        self.t_live = 0.0
        self.create_subscription(JointState, "/follower/joint_states", self.on_joints, 10)
        self.get_logger().info(f"starting from {start}: "
                               + ", ".join(f"{n} ({x * 100:.1f}, {y * 100:+.1f} cm)" for n, (x, y) in self.centres.items())
                               + f". Touch each object's side 3+ times; saving to {self.out}")

    def on_joints(self, msg):
        tip = self.arm.frame("gripper_frame_link", dict(zip(msg.name, msg.position)))[:3, 3]
        now = time.monotonic()
        if now - self.t_live > 10.0:
            self.t_live = now
            self.get_logger().info(f"tip at x {tip[0] * 100:.1f} y {tip[1] * 100:+.1f} z {tip[2] * 100:.1f} cm")
        self.hist.append((now, tip))
        while now - self.hist[0][0] > STILL_S:
            self.hist.popleft()
        if self.last is not None:
            if np.linalg.norm(tip - self.last) < REARM_M:
                return
            self.last = None
        if now - self.hist[0][0] < 0.9 * STILL_S or np.ptp([p for _, p in self.hist], axis=0).max() > STILL_M:
            return
        gap = {n: abs(np.hypot(tip[0] - c[0], tip[1] - c[1]) - snapshot.layer_radius(self.objects[n], tip[2]))
               for n, c in self.centres.items()}
        name = min(gap, key=gap.get)
        if gap[name] > NEAR_M or tip[2] < 0.025:
            return  # not on an object's side (or resting on the tray)
        self.last = tip.copy()
        self.pts[name].append((tip[0], tip[1], snapshot.layer_radius(self.objects[name], tip[2])))
        c, rms, kept, dropped = snapshot.robust_centre(self.pts[name], self.centres[name])
        n = len(self.pts[name])
        msg = (f"{name} touch {n}: centre x {c[0] * 100:.1f} y {c[1] * 100:+.1f} cm, rms {rms * 1000:.0f} mm"
               + (f", {dropped} dropped (off the circle)" if dropped else ""))
        if kept >= 3:
            self.centres[name] = (float(c[0]), float(c[1]))
            snapshot.write_layout(self.out, self.centres, self.objects, "centres measured by touch (touch_measure)")
            msg += " -> saved"
        else:
            msg += f" ({3 - kept} more to save)"
        self.get_logger().info(msg)


def main():
    rclpy.init()
    node = TouchMeasure()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
