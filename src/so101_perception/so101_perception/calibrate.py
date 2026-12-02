"""Where is the camera? Once, after mounting it. The table + one tag (printed, or on a phone screen).

    ros2 run so101_perception make_tag      # writes aruco_tag0.png: print it or open it on a phone
    ros2 run so101_perception calibrate --tag-x 0.289 --tag-y 0.0 --tag-z 0.009

Place the tag flat, center at (tag-x, tag-y) in the arm's frame (x forward from base_link, which is 3.9 cm behind
the shoulder motor's center; y to the arm's left), TOP edge facing away from the robot.
--tag-z = how high the tag sits above the table (a phone's thickness; 0 for paper).

How:
  1. Table plane from depth (RANSAC over thousands of points): gives the camera's height and tilt.
     Accurate, and needs no tag size.
  2. The tag only gives position and heading: its center and its bottom -> top direction, projected onto
     the table plane. A small tag is fine for this.
"""

import argparse
import time

import cv2
import numpy as np
import yaml

from so101_perception.geometry import depth_to_points, fit_plane, pose_from_table, ray_to_plane, to_base
from so101_perception.realsense import POSE_FILE, RealSense

DICT = cv2.aruco.DICT_4X4_50


def make_tag():
    p = argparse.ArgumentParser()
    p.add_argument("--id", type=int, default=0)
    p.add_argument("--px", type=int, default=800)
    a, _ = p.parse_known_args()
    img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(DICT), a.id, a.px)
    img = cv2.copyMakeBorder(img, a.px // 6, a.px // 6, a.px // 6, a.px // 6, cv2.BORDER_CONSTANT, value=255)
    out = f"aruco_tag{a.id}.png"
    cv2.imwrite(out, img)
    print(f"wrote {out}. Print it or open it on a phone (screen up, auto-rotate off).")


def rays(cam, px):
    """Pixels (N, 2) -> camera rays (N, 3) with z = 1 (lens distortion removed)."""
    u = cv2.undistortPoints(np.asarray(px, np.float64).reshape(-1, 1, 2), cam.K, cam.dist).reshape(-1, 2)
    return np.column_stack((u, np.ones(len(u))))


def calibrate():
    p = argparse.ArgumentParser()
    p.add_argument("--tag-x", type=float, default=0.289, help="tag center, arm frame [m]")
    p.add_argument("--tag-y", type=float, default=0.0)
    p.add_argument("--tag-z", type=float, default=0.0, help="tag height above the table [m], e.g. a phone")
    p.add_argument("--tag-id", type=int, default=0)
    p.add_argument("--frames", type=int, default=30)
    a, _ = p.parse_known_args()
    tag = np.array([a.tag_x, a.tag_y, a.tag_z])
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICT), cv2.aruco.DetectorParameters())

    cam = RealSense()
    corners_seen, clouds = [], []
    print(f"looking for tag {a.tag_id}... (Esc to quit)")
    try:
        while len(corners_seen) < a.frames:
            frame = cam.read(wait=True)
            if frame is None:
                continue
            color, depth = frame
            corners, ids, _ = detector.detectMarkers(color)
            if ids is not None and a.tag_id in ids.ravel():
                c = corners[list(ids.ravel()).index(a.tag_id)].reshape(4, 2)  # TL, TR, BR, BL
                corners_seen.append(c)
                if len(corners_seen) % 6 == 0:  # a few depth frames for the table
                    pts = depth_to_points(depth, cam.fx, cam.fy, cam.cx, cam.cy, stride=4)
                    clouds.append(pts[pts[:, 2] < 1.5])
                cv2.polylines(color, [c.astype(np.int32)], True, (0, 255, 0), 2)
                bottom, top = (c[2] + c[3]) / 2, (c[0] + c[1]) / 2
                cv2.arrowedLine(color, tuple(bottom.astype(int)), tuple(top.astype(int)), (0, 0, 255), 2)
            cv2.putText(color, f"tag {a.tag_id}: {len(corners_seen)}/{a.frames}  (red arrow must point AWAY "
                        f"from the robot)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            cv2.imshow("calibrate", color)
            if cv2.waitKey(1) == 27:
                return
    finally:
        cam.stop()
        cv2.destroyAllWindows()

    # 1. table plane
    n, c, frac, rms = fit_plane(np.vstack(clouds))
    # 2. tag: median corners over all frames -> center, bottom -> top
    C = np.median(np.array(corners_seen), axis=0)
    r = rays(cam, [C.mean(axis=0), (C[0] + C[1]) / 2, (C[2] + C[3]) / 2])
    T = pose_from_table(n, c, r[0], r[1], r[2], tag)

    # checks: tag size as seen on the plane, and how much the tag center moved between frames
    TL, TR = (ray_to_plane(v, n, c, a.tag_z) for v in rays(cam, C[:2]))
    centers = [ray_to_plane(v, n, c, a.tag_z) for v in rays(cam, [f.mean(axis=0) for f in corners_seen])]
    spread_mm = 1000 * max(np.linalg.norm(p - np.median(centers, axis=0)) for p in centers)
    table_z_mm = 1000 * np.median(to_base(np.vstack(clouds), T)[:, 2])

    POSE_FILE.parent.mkdir(exist_ok=True)
    with open(POSE_FILE, "w") as f:
        yaml.safe_dump({"T_base_cam": T.round(6).tolist(), "tag": {"x": a.tag_x, "y": a.tag_y, "z": a.tag_z},
                        "date": time.strftime("%Y-%m-%d %H:%M")}, f)
    print(f"camera at x {T[0, 3]:.3f} y {T[1, 3]:.3f} z {T[2, 3]:.3f} m (arm frame), "
          f"looking {np.degrees(np.arccos(-T[2, 2])):.0f} deg from straight down")
    print(f"table plane: {frac:.0%} of points, rms {rms * 1000:.1f} mm | table at z = {table_z_mm:+.1f} mm")
    print(f"tag seen as {np.linalg.norm(TR - TL) * 1000:.0f} mm wide (measure the black square to compare) | "
          f"tag center moved {spread_mm:.1f} mm between frames")
    print(f"saved {POSE_FILE}")
    if frac < 0.3 or rms > 0.004:
        print("WARNING: the table plane is weak. Is most of the image the table?")
