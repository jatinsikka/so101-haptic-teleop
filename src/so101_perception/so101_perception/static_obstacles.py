"""static_obstacles -- hard-coded obstacles, no camera. Same topic and format as `obstacles`, so the CBF barriers,
the Touch window and the leader arm's CBF use them unchanged. For demos where the camera must not surprise you.

    ros2 run so101_perception static_obstacles --ros-args -p file:=~/so101_demo/obstacles.yaml   # a snapshot
    ros2 run so101_perception static_obstacles                                   # one: 17 cm out, 20 cm tall
    ros2 run so101_perception static_obstacles --ros-args -p obstacles:="[0.17, 0.0, 0.035, 0.20, 0.25, 0.12, 0.03, 0.10]"

obstacles: 4 numbers per obstacle, arm frame (base_link) [m]: x (out from the base), y (+ = the arm's left),
           r (radius), z_top (height). A vertical cylinder from the table to z_top.
file: an obstacle file (the camera snapshot, `s` in the obstacles window); used instead of `obstacles` if set.
Put a real object at the same spot (the Touch window draws where it expects it).
Publishes /perception/obstacles at 10 Hz: [id, x, y, r, z_top, ...]
"""

import math

import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from so101_perception import snapshot

DEFAULT = [0.17, 0.0, 0.035, 0.20]  # 7 cm wide, 20 cm tall, straight out between pick (left) and place (right)


def parse(flat):
    """Flat list -> [(x, y, r, z_top)], dropping anything the receivers would reject anyway."""
    out = []
    for k in range(0, len(flat) - len(flat) % 4, 4):
        x, y, r, z = (float(v) for v in flat[k:k + 4])
        if all(map(math.isfinite, (x, y, r, z))) and 0 < r < 0.3 and 0 < z < 0.5 and math.hypot(x, y) < 1.0:
            out.append((x, y, r, z))
    return out


class StaticObstacles(Node):
    def __init__(self):
        super().__init__("static_obstacles")
        flat = list(self.declare_parameter("obstacles", DEFAULT).value)
        path = os.path.expanduser(self.declare_parameter("file", "").value)
        if path:
            try:
                flat = snapshot.load(path)
                self.get_logger().info(f"obstacles from {path}")
            except (OSError, KeyError, ValueError, TypeError) as e:
                self.get_logger().error(f"can't read {path} ({e}): using the obstacles parameter")
        self.obs = parse(flat)
        if len(flat) % 4 or len(self.obs) != len(flat) // 4:
            self.get_logger().warn("obstacles: 4 numbers each (x, y, r, z_top in m); some were dropped")
        self.msg = Float64MultiArray(data=[float(v) for i, o in enumerate(self.obs) for v in (i, *o)])
        self.pub = self.create_publisher(Float64MultiArray, "/perception/obstacles", 10)
        self.create_timer(0.1, lambda: self.pub.publish(self.msg))
        for i, (x, y, r, z) in enumerate(self.obs):
            side = "left" if y > 0.005 else "right" if y < -0.005 else "center"
            self.get_logger().info(f"obstacle {i}: {x * 100:.0f} cm out, {abs(y) * 100:.0f} cm {side}, "
                                   f"{2 * r * 100:.0f} cm wide, {z * 100:.0f} cm tall")
        if not self.obs:
            self.get_logger().warn("no obstacles: publishing an empty list")


def main():
    rclpy.init()
    node = StaticObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
