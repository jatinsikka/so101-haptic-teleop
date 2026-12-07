"""Perception math on synthetic data. Run: python -m pytest src/so101_perception/test -q"""

import math
from pathlib import Path

import cv2
import numpy as np

from so101_perception.geometry import (ArmModel, Blob, PointGrid, Tracker, crop, depth_to_points, find_blobs, pack,
                                       to_base)

URDF = Path(__file__).resolve().parents[2] / "so101_description" / "urdf" / "so101.urdf"
WS_X, WS_Y = (-0.1, 0.5), (-0.4, 0.4)


def box_points(cx, cy, size, height, step=0.004):
    """Top surface of a box (what an overhead camera sees)."""
    g = np.arange(-size / 2, size / 2 + 1e-9, step)
    xx, yy = np.meshgrid(cx + g, cy + g)
    return np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, height)))


def test_depth_to_points_center_pixel():
    depth = np.zeros((4, 4))
    depth[2, 2] = 0.8
    p = depth_to_points(depth, fx=400, fy=400, cx=2, cy=2, stride=1)
    assert p.shape == (1, 3) and np.allclose(p[0], [0, 0, 0.8])


def test_to_base_and_crop_drop_table():
    T = np.eye(4)
    T[:3, 3] = [0.1, 0, 0]
    pts = to_base(np.array([[0.1, 0, 0.0], [0.1, 0, 0.05]]), T)
    assert np.allclose(pts[:, 0], 0.2)
    kept = crop(pts, WS_X, WS_Y, (0.015, 0.3))
    assert len(kept) == 1 and kept[0, 2] == 0.05  # the table point is gone


def test_two_boxes_two_blobs():
    pts = np.vstack((box_points(0.25, 0.10, 0.05, 0.06), box_points(0.25, -0.15, 0.04, 0.03)))
    blobs = sorted(find_blobs(pts, WS_X, WS_Y), key=lambda b: b.y)
    assert len(blobs) == 2
    for b, (y, half, h) in zip(blobs, [(-0.15, 0.02, 0.03), (0.10, 0.025, 0.06)]):
        assert abs(b.x - 0.25) < 0.005 and abs(b.y - y) < 0.005
        assert half * math.sqrt(2) - 0.01 < b.r < half * math.sqrt(2) + 0.02  # covers the corners
        assert abs(b.z_top - h) < 1e-6


def angled_cylinder(center, radius, height, camera, step=0.003):
    """What a tilted camera sees of a cylinder: the whole top, and only the side facing it."""
    pts = []
    for rr in np.arange(0, radius + 1e-9, step):  # top disk
        for a in np.linspace(0, 2 * np.pi, max(6, int(2 * np.pi * rr / step)), endpoint=False):
            pts.append([center[0] + rr * np.cos(a), center[1] + rr * np.sin(a), height])
    for a in np.linspace(0, 2 * np.pi, int(2 * np.pi * radius / step), endpoint=False):  # side wall
        normal = np.array([np.cos(a), np.sin(a), 0.0])
        for z in np.arange(0.02, height, step):
            p = np.array([center[0] + radius * normal[0], center[1] + radius * normal[1], z])
            if normal @ (camera - p) > 0:  # faces the camera
                pts.append(p)
    return np.array(pts)


def test_angled_view_center_and_radius():
    """Our camera: 30 cm out, 32 cm left, 56 cm up. A 5 cm radius, 12 cm tall tub to its right."""
    camera = np.array([0.305, 0.319, 0.557])
    pts = angled_cylinder((0.25, -0.05), 0.05, 0.12, camera)
    (b,) = find_blobs(pts, WS_X, WS_Y)
    assert math.hypot(b.x - 0.25, b.y + 0.05) < 0.004, (b.x, b.y)  # not pulled toward the camera
    assert 0.05 <= b.r < 0.058, b.r                                   # covers it, not much bigger
    assert abs(b.z_top - 0.12) < 0.002


def test_drop_edges():
    from so101_perception.geometry import drop_edges
    d = np.full((6, 6), 0.70)
    d[:, 3:] = 0.58  # a box edge: 12 cm depth jump
    out = drop_edges(d)
    assert (out[:, 2:4] == 0).all() and (out[:, :2] == 0.70).all() and (out[:, 4:] == 0.58).all()


def test_noise_is_not_a_blob():
    rng = np.random.default_rng(0)
    pts = np.column_stack((rng.uniform(0, 0.4, 30), rng.uniform(-0.3, 0.3, 30), rng.uniform(0.02, 0.1, 30)))
    assert find_blobs(pts, WS_X, WS_Y) == []


def test_arm_fk_and_mask():
    arm = ArmModel(str(URDF))
    q0 = {}
    tip = arm.frame("gripper_frame_link", q0)[:3, 3]
    assert 0.25 < np.linalg.norm(tip[:2]) < 0.5, tip  # zero pose: arm stretched out
    # pan only spins about the base: tip height and reach stay the same
    tip_pan = arm.frame("gripper_frame_link", {"shoulder_pan": 0.7})[:3, 3]
    assert abs(tip_pan[2] - tip[2]) < 1e-5  # the URDF writes pi as 3.14159
    # points along the arm are masked, a box far away is not
    on_arm = np.array([arm.frame(l, q0)[:3, 3] for l in ("upper_arm_link", "lower_arm_link", "wrist_link")])
    far = box_points(0.2, 0.3, 0.04, 0.05)
    kept = arm.mask(np.vstack((on_arm, far)), q0)
    assert len(kept) == len(far)


def test_tracker_confirm_hold_forget():
    tr = Tracker(confirm=3, forget_s=1.0)
    no_arm = [(np.array([-1.0, -1.0, 0.0]), np.array([-1.0, -1.0, 0.01]), 0.01)]  # arm far away
    b = Blob(0.25, 0.1, 0.03, 0.06)
    for i in range(2):
        tr.update([b], 0.1 * i, no_arm)
    assert tr.obstacles() == []           # not confirmed yet
    tr.update([b], 0.2, no_arm)
    assert len(tr.obstacles()) == 1       # 3rd sighting

    # the arm comes down on top of it: the camera loses it, but it is held
    arm_over = [(np.array([0.25, 0.1, 0.20]), np.array([0.25, 0.1, 0.09]), 0.03)]
    tr.update([], 5.0, arm_over)
    assert len(tr.obstacles()) == 1 and tr.obstacles()[0].held
    # a shrunken blob while the arm is close doesn't change it
    tr.update([Blob(0.26, 0.1, 0.01, 0.02)], 5.1, arm_over)
    assert tr.obstacles()[0].r == 0.03

    # arm gone and nothing there for > forget_s: dropped
    tr.update([], 5.2, no_arm)
    tr.update([], 6.5, no_arm)
    assert tr.obstacles() == []
    assert len(pack([])) == 0


def test_calibration_from_table_and_tag():
    """Synthetic camera 0.6 m in front of the robot, 0.55 m up, looking back at it (tilted, a bit rotated).
    Table points + tag corner rays from that camera must give back the same pose."""
    from so101_perception.geometry import fit_plane, pose_from_table
    yaw, tilt = 0.1, 0.9  # camera looks toward -x (the robot), pitched down
    look = np.array([-math.cos(tilt) * math.cos(yaw), -math.cos(tilt) * math.sin(yaw), -math.sin(tilt)])
    right = np.cross(look, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(look, right)
    T_true = np.eye(4)
    T_true[:3, :3] = np.column_stack((right, down, look))  # camera x right, y down, z forward
    T_true[:3, 3] = [0.6, 0.03, 0.55]
    T_cb = np.linalg.inv(T_true)  # arm -> camera

    def cam(p):
        return np.asarray(p) @ T_cb[:3, :3].T + T_cb[:3, 3]

    rng = np.random.default_rng(1)
    table = np.column_stack((rng.uniform(0.0, 0.6, 4000), rng.uniform(-0.3, 0.3, 4000), rng.normal(0, 0.001, 4000)))
    clutter = np.column_stack((rng.uniform(0, 0.1, 300), rng.uniform(-0.05, 0.05, 300), rng.uniform(0.02, 0.3, 300)))
    n, c, frac, rms = fit_plane(cam(np.vstack((table, clutter))))
    assert frac > 0.9 and rms < 0.002

    tag = np.array([0.289, 0.0, 0.009])  # on a 9 mm phone
    ray = lambda p: cam(p) / cam(p)[2]
    T = pose_from_table(n, c, ray(tag), ray(tag + [0.02, 0, 0]), ray(tag - [0.02, 0, 0]), tag)
    assert np.linalg.norm(T[:3, 3] - T_true[:3, 3]) < 0.003
    assert np.allclose(T[:3, :3], T_true[:3, :3], atol=0.01)


def test_phantom_arm_obstacle_is_dropped():
    """An 'obstacle' that was really the arm (seen before the arm could be masked) goes away once the arm's
    joints are known, but a real box with the gripper hovering 2 cm above it stays."""
    arm = ArmModel(str(URDF))
    q = {"shoulder_lift": -0.8, "elbow_flex": 0.8}
    segs = arm.segments(q)
    W, T = arm.frame("wrist_link", q)[:3, 3], arm.frame("gripper_frame_link", q)[:3, 3]
    mid = (W + T) / 2
    tr = Tracker(confirm=1)
    tr.update([Blob(mid[0], mid[1], 0.03, mid[2] + 0.02)], 0.0, [])  # no joints yet: the arm became a 'box'
    assert len(tr.obstacles()) == 1
    tr.update([], 0.1, segs)
    assert tr.obstacles() == []

    box_top = T[2] - 0.02  # real box right under the gripper tip
    tr = Tracker(confirm=1)
    tr.update([Blob(T[0], T[1], 0.03, box_top)], 0.0, [])
    tr.update([], 0.1, segs)
    assert len(tr.obstacles()) == 1 and tr.obstacles()[0].held


def test_no_new_obstacle_on_the_arm():
    tr = Tracker(confirm=1)
    arm_segs = [(np.array([0.2, 0.0, 0.0]), np.array([0.2, 0.0, 0.2]), 0.05)]
    tr.update([Blob(0.2, 0.0, 0.02, 0.1)], 0.0, arm_segs)  # an arm leftover
    assert tr.obstacles() == []


def test_tracker_follows_motion_and_predicts():
    """A still object stays put despite jitter; a sliding one is followed fast and predicted ahead."""
    no_arm = [(np.array([-1.0, -1.0, 0.0]), np.array([-1.0, -1.0, 0.01]), 0.01)]
    tr = Tracker(confirm=2, alpha_move=0.8)
    rng = np.random.default_rng(0)
    for i in range(30):  # still, 2 mm jitter
        tr.update([Blob(0.25 + rng.normal(0, 0.002), 0.1, 0.03, 0.06)], i / 30, no_arm)
    o = tr.obstacles()[0]
    assert abs(o.x - 0.25) < 0.003
    assert tr.predicted(0.1)[0].x == o.x  # still: no prediction from noise

    x = 0.25
    for i in range(30, 45):  # slides +y at 0.2 m/s
        y = 0.1 + 0.2 * (i - 30) / 30
        tr.update([Blob(x, y, 0.03, 0.06)], i / 30, no_arm)
    o = tr.obstacles()[0]
    assert y - o.y < 0.01                 # follows within 1 cm (0.3 alpha alone lags ~1.6 cm)
    p = tr.predicted(0.1)[0]
    assert abs(p.y - (y + 0.02)) < 0.008  # 0.1 s ahead at 0.2 m/s = +2 cm
    assert abs(p.x - x) < 0.003

    tr.update([], 46 / 30, no_arm)        # not seen this frame: no prediction
    assert tr.predicted(0.1)[0].y == tr.obstacles()[0].y


def test_point_grid_matches_slow_path():
    rng = np.random.default_rng(2)
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.array([2.4, 0.1, 0.05]))[0]  # looking down at the table
    T[:3, 3] = [0.5, 0.0, 0.6]
    depth = rng.uniform(0.4, 0.9, (48, 64))
    depth[rng.random(depth.shape) < 0.1] = 0  # holes
    fx, fy, cx, cy, s = 40.0, 40.0, 32.0, 24.0, 2
    ranges = ((-0.15, 0.5), (-0.4, 0.4), (0.015, 0.3))
    slow = crop(to_base(depth_to_points(depth, fx, fy, cx, cy, s), T), *ranges)
    fast = PointGrid(depth.shape, fx, fy, cx, cy, s, T).points(depth[::s, ::s], *ranges)
    assert len(slow) > 20 and fast.shape == slow.shape
    assert np.abs(fast - slow).max() < 1e-4  # float32 rays


def test_tray_rim_is_not_an_obstacle():
    """A 4 cm tall, 1 cm wide rim touching a 12 cm can and a 7 cm cup: two blobs (can, cup), no rim."""
    rng = np.random.default_rng(3)
    pts = []
    for x in np.arange(0.10, 0.40, 0.003):  # rim along y = 0.20 and y = -0.20, and x = 0.40
        for y in (0.20, -0.20):
            pts.append((x, y + rng.uniform(-0.004, 0.004), 0.04))
    for y in np.arange(-0.20, 0.20, 0.003):
        pts.append((0.40 + rng.uniform(-0.004, 0.004), y, 0.04))

    def disc(cx, cy, r, h):
        for _ in range(600):
            a, d = rng.uniform(0, 2 * np.pi), r * np.sqrt(rng.uniform())
            pts.append((cx + d * np.cos(a), cy + d * np.sin(a), rng.uniform(0.02, h)))

    disc(0.25, 0.165, 0.035, 0.12)   # can, touching the rim
    disc(0.36, -0.05, 0.035, 0.07)   # cup, touching the far rim
    blobs = find_blobs(np.array(pts), (-0.15, 0.5), (-0.4, 0.4))
    assert len(blobs) == 2
    for b in blobs:
        assert b.r < 0.06  # no rim glued on

    # a solid low block (3 cm tall, 6 cm wide) is still an obstacle
    pts = []
    disc(0.2, 0.0, 0.03, 0.03)
    assert len(find_blobs(np.array(pts), (-0.15, 0.5), (-0.4, 0.4))) == 1


def test_oversized_obstacle_does_not_freeze_itself():
    """A blob that came out too big (r 11 cm) next to the arm still shrinks once the real one is seen."""
    arm_segs = [(np.array([0.10, 0.0, 0.0]), np.array([0.10, 0.0, 0.25]), 0.05)]  # arm 15 cm from the can
    tr = Tracker(confirm=1)
    tr.update([Blob(0.25, 0.0, 0.11, 0.14)], 0.0, arm_segs)
    for i in range(1, 30):
        tr.update([Blob(0.25, 0.0, 0.04, 0.14)], i / 30, arm_segs)
    o = tr.obstacles()[0]
    assert not o.held and o.r < 0.045


def test_fill_holes_does_not_bridge():
    from so101_perception.geometry import fill_holes
    occ = np.zeros((12, 12), np.uint8)
    occ[2:7, 2:7] = 1
    occ[4, 4] = 0           # hole inside the first object
    occ[2:7, 8:11] = 1      # second object, one empty column away
    out = fill_holes(occ)
    assert out[4, 4] == 1   # hole filled
    assert out[3:6, 7].sum() == 0  # gap stays open
    n, _ = cv2.connectedComponents(out, connectivity=8)
    assert n - 1 == 2
