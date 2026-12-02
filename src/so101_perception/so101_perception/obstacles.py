"""obstacles -- overhead RealSense -> obstacles on the table, for the CBF.

    ros2 run so101_perception obstacles      # after `calibrate`. Run with touch_teleop so the arm is masked

Publishes   /perception/obstacles  Float64MultiArray, 5 numbers per obstacle: [id, x, y, r, z_top, ...]
                                   arm frame [m]: a vertical cylinder at (x, y), radius r, from the table to z_top
Subscribes  /follower/joint_states (to cut the arm out of the depth image)
Parameters  x_range [-0.15, 0.5] | y_range [-0.4, 0.4] | z_range [0.015, 0.3] (z min cuts the table)
            stride 2 | cell 0.01 | arm_radius 0.05 | show true (debug window)

Window: camera view (green = obstacle, orange = frozen because the arm is close, blue = arm mask)
        + top view (grey = points after masking).
"""

import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from so101_perception.geometry import ArmModel, Tracker, crop, depth_to_points, drop_edges, find_blobs, pack, to_base
from so101_perception.realsense import POSE_FILE, RealSense, load_pose


class Obstacles(Node):
    def __init__(self):
        super().__init__("obstacles")
        par = lambda name, default: self.declare_parameter(name, default).value
        self.x_range = tuple(par("x_range", [-0.15, 0.5]))
        self.y_range = tuple(par("y_range", [-0.4, 0.4]))
        self.z_range = tuple(par("z_range", [0.015, 0.3]))
        self.stride = int(par("stride", 2))
        self.cell = float(par("cell", 0.01))
        self.show = bool(par("show", True))

        if not POSE_FILE.exists():
            raise RuntimeError(f"no {POSE_FILE}: run `ros2 run so101_perception calibrate` first")
        self.T = load_pose()                  # camera -> arm frame
        self.T_inv = np.linalg.inv(self.T)    # arm frame -> camera (for drawing)
        urdf = get_package_share_directory("so101_description") + "/urdf/so101.urdf"
        self.arm = ArmModel(urdf, radius=float(par("arm_radius", 0.05)))
        self.tracker = Tracker()
        self.q = None                         # follower joints {name: rad}
        self.q_time = 0.0                     # when they arrived
        self.cam = RealSense()

        self.pub = self.create_publisher(Float64MultiArray, "/perception/obstacles", 10)
        self.create_subscription(JointState, "/follower/joint_states", self.on_joints, 10)
        self.create_timer(1.0 / 60, self.loop)  # polls; the camera sets the pace (30 Hz)
        self.t_last, self.fps = time.monotonic(), 0.0
        c = self.T[:3, 3]
        self.get_logger().info(f"camera at ({c[0]:.2f}, {c[1]:.2f}, {c[2]:.2f}) m. Publishing /perception/obstacles")

    def on_joints(self, msg):
        self.q = dict(zip(msg.name, msg.position))
        self.q_time = time.monotonic()

    def loop(self):
        frame = self.cam.read()
        if frame is None:
            return
        color, depth = frame
        t = time.monotonic()
        self.fps += 0.1 * (1.0 / max(t - self.t_last, 1e-3) - self.fps)
        self.t_last = t

        depth = drop_edges(depth)  # flying pixels at object edges
        pts = to_base(depth_to_points(depth, self.cam.fx, self.cam.fy, self.cam.cx, self.cam.cy, self.stride), self.T)
        pts = crop(pts, self.x_range, self.y_range, self.z_range)
        if t - self.q_time > 0.5:  # no fresh joint angles: the arm can't be cut out, so it would look like
            obstacles = self.tracker.obstacles()  # an obstacle. Keep the known ones, find nothing new.
            self.pub.publish(Float64MultiArray(data=pack(obstacles)))
            if self.show:
                self.draw(color, pts, [], obstacles)
            return
        segs = self.arm.segments(self.q)
        pts = pts[~ArmModel.near(pts, segs)]
        blobs = find_blobs(pts, self.x_range, self.y_range, self.cell)
        self.tracker.update(blobs, t, segs, camera_pos=self.T[:3, 3])
        obstacles = self.tracker.obstacles()
        self.pub.publish(Float64MultiArray(data=pack(obstacles)))
        if self.show:
            self.draw(color, pts, segs, obstacles)

    # ---- debug window
    def project(self, P):
        """Arm-frame points (N, 3) -> pixels (N, 2)."""
        c = np.asarray(P) @ self.T_inv[:3, :3].T + self.T_inv[:3, 3]
        z = np.maximum(c[:, 2], 1e-3)
        return np.column_stack((self.cam.fx * c[:, 0] / z + self.cam.cx, self.cam.fy * c[:, 1] / z + self.cam.cy))

    def draw(self, color, pts, segs, obstacles):
        for A, B, r in segs:  # arm mask
            a, b = self.project([A, B]).astype(int)
            cv2.line(color, tuple(a), tuple(b), (255, 120, 0), 3)
        ring = np.linspace(0, 2 * np.pi, 24)
        for o in obstacles:
            col = (0, 165, 255) if o.held else (0, 220, 0)
            for z in (0.0, o.z_top):
                P = np.column_stack((o.x + o.r * np.cos(ring), o.y + o.r * np.sin(ring), np.full(24, z)))
                cv2.polylines(color, [self.project(P).astype(np.int32)], True, col, 2)
            u, v = self.project([[o.x, o.y, o.z_top]])[0].astype(int)
            cv2.putText(color, f"#{o.id} r{o.r * 100:.0f} h{o.z_top * 100:.0f}cm", (u + 5, v - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
        status = f"{len(obstacles)} obstacles | {self.fps:.0f} fps"
        if time.monotonic() - self.q_time > 0.5:
            status += " | waiting for /follower/joint_states (start teleop): not detecting"
        cv2.putText(color, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        # top view: arm x up, arm y left (as seen from above, standing behind the robot)
        h = color.shape[0]
        ppm = h / (self.x_range[1] - self.x_range[0])  # pixels per metre
        w = int((self.y_range[1] - self.y_range[0]) * ppm)
        top = np.full((h, w, 3), 30, np.uint8)
        px = lambda x, y: (int((self.y_range[1] - y) * ppm), int((self.x_range[1] - x) * ppm))
        for x, y in pts[::4, :2]:
            cv2.circle(top, px(x, y), 1, (150, 150, 150), -1)
        for A, B, r in segs:
            cv2.line(top, px(*A[:2]), px(*B[:2]), (255, 120, 0), max(1, int(2 * r * ppm)))
        for o in obstacles:
            cv2.circle(top, px(o.x, o.y), int(o.r * ppm), (0, 165, 255) if o.held else (0, 220, 0), 2)
        cv2.circle(top, px(0, 0), 4, (255, 255, 255), -1)  # robot base
        cv2.imshow("obstacles", np.hstack((color, top)))
        cv2.waitKey(1)

    def destroy_node(self):
        self.cam.stop()
        cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = Obstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
