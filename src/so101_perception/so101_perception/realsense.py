"""RealSense D455: color + depth, with depth aligned to the color image (same pixels, same intrinsics)."""

from pathlib import Path

import numpy as np
import pyrealsense2 as rs
import yaml

POSE_FILE = Path.home() / ".so101" / "camera_pose.yaml"  # written by `calibrate`, read by `obstacles`


class RealSense:
    def __init__(self, width=640, height=480, fps=30):
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        try:
            prof = self.pipe.start(cfg)
        except RuntimeError as e:
            raise RuntimeError(f"RealSense won't start ({e}). Plugged into USB 3? Closed in RealSense Viewer?")
        dev = prof.get_device()
        usb = dev.get_info(rs.camera_info.usb_type_descriptor) if dev.supports(rs.camera_info.usb_type_descriptor) else "?"
        if usb.startswith("2"):  # starts fine, then no frames ever arrive: fail loudly instead
            self.pipe.stop()
            raise RuntimeError(f"RealSense is on USB {usb}: depth + color needs USB 3. Use a blue/SS port, "
                               "the camera's own cable, and no hub.")
        self.scale = dev.first_depth_sensor().get_depth_scale()  # raw units -> m
        self.align = rs.align(rs.stream.color)
        i = prof.get_stream(rs.stream.color).as_video_stream_profile().intrinsics
        self.fx, self.fy, self.cx, self.cy = i.fx, i.fy, i.ppx, i.ppy
        self.K = np.array([[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]])
        self.dist = np.array(i.coeffs)  # small; used by the tag pose only

    def read(self, wait=False):
        """(color BGR, depth in m), or None if no new frame yet (wait=False)."""
        fs = self.pipe.wait_for_frames() if wait else self.pipe.poll_for_frames()
        if not fs:
            return None
        fs = self.align.process(fs)
        c, d = fs.get_color_frame(), fs.get_depth_frame()
        if not c or not d:
            return None
        return np.asanyarray(c.get_data()).copy(), np.asanyarray(d.get_data()) * self.scale

    def stop(self):
        self.pipe.stop()


def load_pose(path=POSE_FILE):
    """4x4 T_base_cam (camera pose in the arm's base frame)."""
    with open(path) as f:
        return np.array(yaml.safe_load(f)["T_base_cam"], dtype=float)
