"""RealSense D455: color + depth.

align=True (calibrate): depth is remapped onto the color image (same pixels, same intrinsics).
align=False (obstacles): depth stays in its own camera, which saves a full-image remap per frame. Use
  depth_intrinsics for the points and T_color_depth to bring them into the color camera's frame.
Frames go through a 1-deep queue that keeps only the newest, so a slow frame never builds a backlog.
"""

import time
from pathlib import Path

import numpy as np
import pyrealsense2 as rs
import yaml

POSE_FILE = Path.home() / ".so101" / "camera_pose.yaml"  # written by `calibrate`, read by `obstacles`


class RealSense:
    def __init__(self, width=640, height=480, fps=30, align=True):
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self.queue = rs.frame_queue(1, keep_frames=True)  # newest frame only
        try:
            prof = self.pipe.start(cfg, self.queue)
        except RuntimeError as e:
            raise RuntimeError(f"RealSense won't start at {width}x{height} {fps} fps ({e}). Plugged into USB 3? "
                               "Closed in RealSense Viewer and in any other node?")
        dev = prof.get_device()
        usb = dev.get_info(rs.camera_info.usb_type_descriptor) if dev.supports(rs.camera_info.usb_type_descriptor) else "?"
        if usb.startswith("2"):  # starts fine, then no frames ever arrive: fail loudly instead
            self.pipe.stop()
            raise RuntimeError(f"RealSense is on USB {usb}: depth + color needs USB 3. Use a blue/SS port, "
                               "the camera's own cable, and no hub.")
        depth_sensor = dev.first_depth_sensor()
        if depth_sensor.supports(rs.option.global_time_enabled):
            depth_sensor.set_option(rs.option.global_time_enabled, 1)  # frame stamps on the PC clock
        self.scale = depth_sensor.get_depth_scale()  # raw units -> m
        self.align = rs.align(rs.stream.color) if align else None
        color_p = prof.get_stream(rs.stream.color).as_video_stream_profile()
        depth_p = prof.get_stream(rs.stream.depth).as_video_stream_profile()
        i = color_p.intrinsics
        self.fx, self.fy, self.cx, self.cy = i.fx, i.fy, i.ppx, i.ppy  # color camera
        self.K = np.array([[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]])
        self.dist = np.array(i.coeffs)  # small; used by the tag pose only
        d = depth_p.intrinsics
        self.depth_intrinsics = (d.fx, d.fy, d.ppx, d.ppy)
        e = depth_p.get_extrinsics_to(color_p)  # depth camera -> color camera, ~1.5 cm apart on a D455
        self.T_color_depth = np.eye(4)
        self.T_color_depth[:3, :3] = np.array(e.rotation).reshape(3, 3).T  # librealsense stores it column-major
        self.T_color_depth[:3, 3] = e.translation
        self.age_ms = 0.0  # how old the last frame was when we got it (exposure -> USB -> here)

    def read(self, wait=False, timeout_ms=1000):
        """(color BGR, depth in m), or None if no new frame yet (wait=False) or none in timeout_ms."""
        if wait:
            ok, f = self.queue.try_wait_for_frame(timeout_ms)
            if not ok:
                return None
        else:
            f = self.queue.poll_for_frame()
            if not f:
                return None
        fs = f.as_frameset()
        if self.align:
            fs = self.align.process(fs)
        c, d = fs.get_color_frame(), fs.get_depth_frame()
        if not c or not d:
            return None
        self.age_ms = time.time() * 1000.0 - d.get_timestamp()
        return np.asanyarray(c.get_data()).copy(), np.asanyarray(d.get_data()).astype(np.float32) * np.float32(self.scale)

    def stop(self):
        self.pipe.stop()


def load_pose(path=POSE_FILE):
    """4x4 T_base_cam (color camera pose in the arm's base frame)."""
    with open(path) as f:
        return np.array(yaml.safe_load(f)["T_base_cam"], dtype=float)
