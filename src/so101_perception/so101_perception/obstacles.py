"""obstacles -- overhead RealSense -> obstacles on the table, for the CBF.

    ros2 run so101_perception obstacles      # after `calibrate`. Run with touch_teleop so the arm is masked

Publishes   /perception/obstacles  Float64MultiArray, 5 numbers per obstacle: [id, x, y, r, z_top, ...]
                                   arm frame [m]: a vertical cylinder at (x, y), radius r, from the table to z_top
Subscribes  /follower/joint_states (to cut the arm out of the depth image)
Parameters  x_range [-0.15, 0.5] | y_range [-0.4, 0.4] | z_range [0.015, 0.3] (z min cuts the table)
            stride 2 | cell 0.01 | arm_radius 0.05 | show true (debug window)
            Speed options (default off = the original detection): fps 30 (60) | align true (false) |
            fast_tracking false (true) | predict false (true)
            Snapshot: objects_file (default config/demo_objects.yaml) | snapshot_file (~/so101_demo/obstacles.yaml)
            | snapshot_after 0 (s; > 0 = take one snapshot automatically after that long)

Speed: frames are processed on their own thread the moment they arrive (newest only, never a backlog),
without the depth->color remap. The window and the log show how old each frame is when it arrives
("frame") and how long each step takes ("proc"). predict: obstacles are published moved ahead by
that delay along their velocity, so a sliding object's barrier is where the object is now.

Window: camera view (green = obstacle, orange = frozen because the arm is close, blue = arm mask)
        + top view (grey = points after masking).
        s = snapshot: save the obstacles now, sizes from demo_objects.yaml, for `obstacles:=static` demos.
"""

import threading
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from so101_perception.geometry import ArmModel, PointGrid, Tracker, drop_edges, find_blobs, pack
from so101_perception.realsense import POSE_FILE, RealSense, load_pose
from so101_perception import snapshot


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
        # Defaults = the detection that worked. Each speed option on its own, to test one at a time:
        self.predict = bool(par("predict", False))  # publish obstacles moved ahead along their velocity
        self.align = bool(par("align", True))       # false: skip the depth->color remap (~5 ms)
        fps = int(par("fps", 30))                   # 60: half the frame wait, but noisier depth
        fast = bool(par("fast_tracking", False))    # quicker smoothing + 2-frame confirm
        share = get_package_share_directory("so101_perception")
        self.objects_file = par("objects_file", share + "/config/demo_objects.yaml")
        self.snapshot_file = par("snapshot_file", str(snapshot.SNAPSHOT_FILE))
        self.snapshot_after = float(par("snapshot_after", 0.0))
        self.t_start = time.monotonic()

        if not POSE_FILE.exists():
            raise RuntimeError(f"no {POSE_FILE}: run `ros2 run so101_perception calibrate` first")
        self.T = load_pose()                  # camera -> arm frame
        self.T_inv = np.linalg.inv(self.T)    # arm frame -> camera (for drawing)
        urdf = get_package_share_directory("so101_description") + "/urdf/so101.urdf"
        self.arm = ArmModel(urdf, radius=float(par("arm_radius", 0.05)))
        self.tracker = Tracker(confirm=2, alpha_move=0.8, still_m=0.004) if fast else Tracker()
        self.q = None                         # follower joints {name: rad}
        self.q_time = 0.0                     # when they arrived
        try:
            self.cam = RealSense(fps=fps, align=self.align)
        except RuntimeError as e:
            if fps <= 30:
                raise
            self.get_logger().warn(f"camera refused {fps} fps, using 30 ({e})")
            fps = 30
            self.cam = RealSense(fps=fps, align=self.align)
        if self.align:  # depth already on the color image: color intrinsics, the calibrated pose
            self.intrinsics, self.T_points = (self.cam.fx, self.cam.fy, self.cam.cx, self.cam.cy), self.T
        else:           # depth in its own camera: its intrinsics, then depth -> color -> arm
            self.intrinsics, self.T_points = self.cam.depth_intrinsics, self.T @ self.cam.T_color_depth
        self.grid = None  # pixel rays in the arm frame, built on the first frame

        self.pub = self.create_publisher(Float64MultiArray, "/perception/obstacles", 10)
        self.create_subscription(JointState, "/follower/joint_states", self.on_joints, 10)
        self.t_last, self.fps = time.monotonic(), 0.0
        self.ms = {}           # smoothed step times [ms], for the window and the log
        self.t_log = time.monotonic()
        self.running = True
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()
        c = self.T[:3, 3]
        self.get_logger().info(f"camera at ({c[0]:.2f}, {c[1]:.2f}, {c[2]:.2f}) m, {fps} fps, align {self.align}, "
                               f"fast_tracking {fast}, predict {self.predict}. Publishing /perception/obstacles")

    def on_joints(self, msg):
        self.q = dict(zip(msg.name, msg.position))
        self.q_time = time.monotonic()

    def run(self):
        while self.running and rclpy.ok():
            frame = self.cam.read(wait=True, timeout_ms=500)
            if frame is not None:
                self.step(*frame)

    def timed(self, name, t0):
        """Smooth the time since t0 into self.ms[name]; returns now."""
        t1 = time.perf_counter()
        self.ms[name] = self.ms.get(name, 0.0) + 0.1 * ((t1 - t0) * 1000.0 - self.ms.get(name, 0.0))
        return t1

    def step(self, color, depth):
        t = time.monotonic()
        self.fps += 0.1 * (1.0 / max(t - self.t_last, 1e-3) - self.fps)
        self.t_last = t
        t0 = start = time.perf_counter()
        age = self.cam.age_ms if 0.0 <= self.cam.age_ms < 1000.0 else 50.0  # odd stamp clock: assume a typical 50
        self.ms["frame"] = self.ms.get("frame", age) + 0.1 * (age - self.ms.get("frame", age))

        if self.grid is None:
            self.grid = PointGrid(depth.shape, *self.intrinsics, self.stride, self.T_points)
        depth = drop_edges(depth)[::self.stride, ::self.stride]  # flying pixels at object edges (full res)
        t0 = self.timed("edges", t0)
        pts = self.grid.points(depth, self.x_range, self.y_range, self.z_range)
        t0 = self.timed("points", t0)
        segs = []
        if t - self.q_time > 0.5:  # no fresh joint angles: the arm can't be cut out, so it would look like
            obstacles = self.tracker.obstacles()  # an obstacle. Keep the known ones, find nothing new.
        else:
            segs = self.arm.segments(self.q)
            pts = pts[~ArmModel.near(pts, segs)]
            t0 = self.timed("mask", t0)
            blobs = find_blobs(pts, self.x_range, self.y_range, self.cell)
            t0 = self.timed("blobs", t0)
            self.tracker.update(blobs, t, segs, camera_pos=self.T[:3, 3])
            lead = (self.ms["frame"] + (time.perf_counter() - start) * 1000.0) / 1000.0
            obstacles = self.tracker.predicted(lead) if self.predict else self.tracker.obstacles()
            t0 = self.timed("track", t0)
        self.pub.publish(Float64MultiArray(data=pack(obstacles)))
        self.timed("proc", start)
        if self.snapshot_after > 0 and t - self.t_start > self.snapshot_after:
            self.snapshot_after = 0.0
            self.snapshot(obstacles)
        if self.show:
            self.draw(color, pts, segs, obstacles)
            self.timed("window", t0)
        if time.monotonic() - self.t_log > 5.0:
            self.t_log = time.monotonic()
            self.get_logger().info(self.timing())

    def snapshot(self, obstacles):
        dets = [(o.x, o.y, o.r, o.z_top) for o in obstacles]
        try:
            lines = snapshot.take(dets, self.objects_file, self.z_range[1], self.snapshot_file)
        except (OSError, KeyError, ValueError) as e:
            self.get_logger().error(f"snapshot failed: {e}")
            return
        nl = "\n  "
        self.get_logger().info(f"snapshot saved to {self.snapshot_file}:{nl}" + nl.join(lines))
        self.saved_at = time.monotonic()

    def timing(self):
        m = self.ms
        steps = " ".join(f"{k} {m[k]:.0f}" for k in ("edges", "points", "mask", "blobs", "track") if k in m)
        return (f"{self.fps:.0f} fps | frame {m.get('frame', 0):.0f} ms old + proc {m.get('proc', 0):.0f} ms "
                f"({steps}) | window {m.get('window', 0):.0f} ms")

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
        status = f"{len(obstacles)} obstacles | s = snapshot"
        if time.monotonic() - getattr(self, "saved_at", -9.0) < 3.0:
            status = f"{len(obstacles)} obstacles | SNAPSHOT SAVED"
        cv2.putText(color, self.timing(), (10, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        if time.monotonic() - self.q_time > 0.5:
            status += " | waiting for /follower/joint_states (start teleop): not detecting"
        cv2.putText(color, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        # top view: arm x up, arm y left (as seen from above, standing behind the robot)
        h = color.shape[0]
        ppm = h / (self.x_range[1] - self.x_range[0])  # pixels per metre
        w = int((self.y_range[1] - self.y_range[0]) * ppm)
        top = np.full((h, w, 3), 30, np.uint8)
        px = lambda x, y: (int((self.y_range[1] - y) * ppm), int((self.x_range[1] - x) * ppm))
        cols = ((self.y_range[1] - pts[:, 1]) * ppm).astype(int)  # all points in one go (a loop was ~10 ms)
        rows = ((self.x_range[1] - pts[:, 0]) * ppm).astype(int)
        ok = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        top[rows[ok], cols[ok]] = 150
        for A, B, r in segs:
            cv2.line(top, px(*A[:2]), px(*B[:2]), (255, 120, 0), max(1, int(2 * r * ppm)))
        for o in obstacles:
            cv2.circle(top, px(o.x, o.y), int(o.r * ppm), (0, 165, 255) if o.held else (0, 220, 0), 2)
        cv2.circle(top, px(0, 0), 4, (255, 255, 255), -1)  # robot base
        cv2.imshow("obstacles", np.hstack((color, top)))
        if cv2.waitKey(1) & 0xFF == ord("s"):
            self.snapshot(obstacles)

    def destroy_node(self):
        self.running = False
        self.worker.join(timeout=1.0)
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
