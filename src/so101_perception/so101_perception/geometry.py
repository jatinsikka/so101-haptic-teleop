"""Depth camera -> obstacles on the table. Pure math (numpy + OpenCV), no camera, no ROS: unit-tested.

Pipeline, per frame:
  1. depth image -> 3D points (camera frame)        drop_edges, depth_to_points
  2. camera frame -> arm frame (base_link, table z = 0) to_base
  3. keep the workspace above the table             crop
  4. drop the arm itself (FK from the URDF)         ArmModel.mask
  5. group the rest into blobs on a 1 cm grid        find_blobs
  6. blobs -> stable obstacles over time             Tracker
An obstacle is a vertical cylinder: center (x, y), radius r, top height z_top (it stands on the table).
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, replace

import cv2
import numpy as np


# ---- 1-3. points

def depth_to_points(depth_m, fx, fy, cx, cy, stride=2):
    """Pinhole model: pixel (u, v) at depth z -> (x, y, z) = ((u - cx) z / fx, (v - cy) z / fy, z).
    stride 2 keeps every 2nd pixel (4x fewer points, still 1 point per ~3 mm at 0.7 m)."""
    d = depth_m[::stride, ::stride]
    v, u = np.mgrid[0:depth_m.shape[0]:stride, 0:depth_m.shape[1]:stride]
    ok = d > 0  # 0 = no depth reading
    z = d[ok]
    return np.column_stack(((u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z))


def to_base(points_cam, T_base_cam):
    """p_base = R p_cam + t."""
    return points_cam @ T_base_cam[:3, :3].T + T_base_cam[:3, 3]


def crop(points, x_range, y_range, z_range):
    """Keep points inside the workspace box. z_range[0] > 0 cuts the table (and its depth noise)."""
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    keep = ((x_range[0] <= x) & (x <= x_range[1]) & (y_range[0] <= y) & (y <= y_range[1])
            & (z_range[0] <= z) & (z <= z_range[1]))
    return points[keep]


class PointGrid:
    """Fast steps 1-3 for a fixed camera: each pixel's ray, already in the arm frame, is computed once.
    Per frame: z = depth * ray_z + t_z for every pixel, crop on z (drops the table: > 99% of pixels),
    then x and y only for what's left. Same points as crop(to_base(depth_to_points(...))), ~10x faster.
    Takes the depth image already strided (depth[::stride, ::stride]) and edge-cleaned."""

    def __init__(self, shape, fx, fy, cx, cy, stride, T_base_cam):
        v, u = np.mgrid[0:shape[0]:stride, 0:shape[1]:stride]
        rays = np.column_stack((((u - cx) / fx).ravel(), ((v - cy) / fy).ravel(), np.ones(u.size)))
        self.dirs = (rays @ T_base_cam[:3, :3].T).astype(np.float32)  # base-frame direction per unit depth
        self.t = T_base_cam[:3, 3].astype(np.float32)

    def points(self, depth_strided, x_range, y_range, z_range):
        d = depth_strided.ravel().astype(np.float32, copy=False)
        z = d * self.dirs[:, 2] + self.t[2]
        keep = (d > 0) & (z >= z_range[0]) & (z <= z_range[1])
        d, dirs, z = d[keep], self.dirs[keep], z[keep]
        x = d * dirs[:, 0] + self.t[0]
        y = d * dirs[:, 1] + self.t[1]
        keep = (x >= x_range[0]) & (x <= x_range[1]) & (y >= y_range[0]) & (y <= y_range[1])
        return np.column_stack((x[keep], y[keep], z[keep])).astype(np.float64)


# ---- 4. the arm (forward kinematics straight from the URDF)

def _rpy(r, p, y):
    """URDF rpy: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, q):
    """Rotation by q about a unit axis (Rodrigues)."""
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k


# Arm drawn as capsules (thick line segments) between these link origins, base -> gripper tip.
ARM_CHAIN = ["shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link",
             "gripper_frame_link"]


class ArmModel:
    def __init__(self, urdf_path, radius=0.05, base_radius=0.08):
        self.radius = radius            # capsule radius around each link [m]
        self.base_radius = base_radius  # the base + shoulder motor are bulkier
        self.joints = {}                # child link -> (joint name, parent link, origin 4x4, axis, type)
        for j in ET.parse(urdf_path).getroot().findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
            a = j.find("axis")
            axis = np.array([float(v) for v in a.get("xyz").split()]) if a is not None else np.zeros(3)
            self.joints[j.find("child").get("link")] = (j.get("name"), j.find("parent").get("link"), T,
                                                        axis, j.get("type"))

    def frame(self, link, q):
        """4x4 pose of `link` in base_link. q: {joint name: rad}; missing joints = 0."""
        if link not in self.joints:  # base_link
            return np.eye(4)
        name, parent, T_origin, axis, kind = self.joints[link]
        T = self.frame(parent, q) @ T_origin
        if kind in ("revolute", "continuous") and np.any(axis):
            R = np.eye(4)
            R[:3, :3] = _axis_angle(axis / np.linalg.norm(axis), q.get(name, 0.0))
            T = T @ R
        return T

    def segments(self, q):
        """Capsules (A, B, radius) covering the arm, in base_link."""
        pts = [self.frame(link, q)[:3, 3] for link in ARM_CHAIN]
        segs = [(np.zeros(3), pts[0], self.base_radius)]  # base column up to the shoulder
        segs += [(pts[i], pts[i + 1], self.radius) for i in range(len(pts) - 1)]
        return segs

    @staticmethod
    def near(points, segs, extra=0.0):
        """True where a point is within a capsule (+ extra margin)."""
        hit = np.zeros(len(points), dtype=bool)
        for A, B, r in segs:
            AB = B - A
            t = np.clip(((points - A) @ AB) / max(AB @ AB, 1e-12), 0.0, 1.0)
            closest = A + t[:, None] * AB
            hit |= np.linalg.norm(points - closest, axis=1) < r + extra
        return hit

    def mask(self, points, q):
        """Drop points on the arm."""
        return points[~self.near(points, self.segments(q))]


# ---- 5. blobs

@dataclass
class Blob:
    x: float
    y: float
    r: float      # radius that covers the whole blob [m]
    z_top: float  # height of its top [m]


def find_blobs(points, x_range, y_range, cell=0.01, min_points=3, min_cells=4, top_band=0.01, low_h=0.06):
    """Top-down occupancy grid: a cell is full if >= min_points land in it.
    Low AND thin things are erased first: cells under low_h tall that are only 1-2 cells wide (a tray's rim,
    a cable). Otherwise a rim touching two cups glues them into one huge blob. Solid objects of any height,
    and anything taller than low_h, are kept.
    Touching full cells form one blob (8-connected). Blobs smaller than min_cells are noise.
    top_band: points within this of the top count as the top surface."""
    if len(points) == 0:
        return []
    nx = int(math.ceil((x_range[1] - x_range[0]) / cell))
    ny = int(math.ceil((y_range[1] - y_range[0]) / cell))
    ix = np.clip(((points[:, 0] - x_range[0]) / cell).astype(int), 0, nx - 1)
    iy = np.clip(((points[:, 1] - y_range[0]) / cell).astype(int), 0, ny - 1)
    counts = np.zeros((ny, nx), dtype=np.int32)
    np.add.at(counts, (iy, ix), 1)
    occ = (counts >= min_points).astype(np.uint8)
    top_z = np.zeros((ny, nx))
    np.maximum.at(top_z, (iy, ix), points[:, 2])
    low = occ & (top_z < low_h)
    solid_low = cv2.morphologyEx(low, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # erases 1-2 cell wide lines
    occ = (occ & ~low) | solid_low
    occ = fill_holes(occ)  # a cup seen from above is a ring: fill it, but never bridge two objects
    n, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)

    blobs = []
    point_label = labels[iy, ix]
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] < min_cells:
            continue
        p = points[point_label == k]
        if len(p) < 5:
            continue
        z_top = float(np.percentile(p[:, 2], 95))
        # Center from the TOP: a tilted camera sees all of the top but only the near side, so the mean of all
        # points is pulled toward the camera. Smallest circle around the top points instead.
        top = p[p[:, 2] > z_top - top_band]
        (cx, cy), _ = cv2.minEnclosingCircle(top[:, :2].astype(np.float32))
        # Radius from every point, so things wider at the bottom are covered too. + 3 mm: the points are
        # ~3 mm apart, so the outermost one sits just inside the real edge.
        r = float(np.hypot(p[:, 0] - cx, p[:, 1] - cy).max()) + 0.003
        blobs.append(Blob(float(cx), float(cy), r, z_top))
    return blobs


def fill_holes(occ):
    """Fill empty cells that are enclosed by full ones (not reachable from the grid's border).
    Unlike a morphological close, it never joins two separate objects across a 1-cell gap."""
    pad = np.pad(occ, 1)
    mask = np.zeros((pad.shape[0] + 2, pad.shape[1] + 2), np.uint8)
    outside = pad.copy()
    cv2.floodFill(outside, mask, (0, 0), 1)  # everything reachable from the border becomes 1
    holes = outside[1:-1, 1:-1] == 0
    return occ | holes.astype(occ.dtype)


def drop_edges(depth_m, jump=0.015):
    """Zero pixels where depth jumps > `jump` to a neighbour. At an object's edge the camera returns
    in-between depths ("flying pixels") that smear its outline outward."""
    d = depth_m
    big = np.zeros(d.shape, dtype=bool)
    for dy, dx in ((0, 1), (1, 0)):
        a, b = d[: d.shape[0] - dy, : d.shape[1] - dx], d[dy:, dx:]
        j = (np.abs(a - b) > jump) & (a > 0) & (b > 0)
        big[: d.shape[0] - dy, : d.shape[1] - dx] |= j
        big[dy:, dx:] |= j
    out = d.copy()
    out[big] = 0
    return out


# ---- 6. tracking

@dataclass
class Track:
    id: int
    x: float
    y: float
    r: float
    z_top: float
    hits: int = 1         # frames it was seen in
    last_seen: float = 0  # s
    held: bool = False    # arm too close to see it: frozen where it was last seen
    vx: float = 0.0       # velocity estimate [m/s], for prediction
    vy: float = 0.0
    t_move: float = 0.0   # last position update [s]

    def center(self):
        return np.array([self.x, self.y, self.z_top])


@dataclass
class Tracker:
    """Turns noisy per-frame blobs into stable obstacles.
      - a new blob must show up in `confirm` frames in a row before it counts (no flicker)
      - matched blobs smooth the obstacle (low-pass). Position: alpha_still while it jitters in place
        (< still_m per frame, steady barrier), alpha_move once it really moves (follows fast).
        Size and height always alpha_shape: they don't change when an object slides.
      - a velocity estimate lets predicted(lead) publish where it is NOW, not where the frame saw it
      - near the arm, an obstacle is FROZEN: the arm hides it from the camera and the arm mask eats its
        edge, so what's seen there is wrong. Obstacles are assumed static while the arm is close.
      - new blobs near the arm are ignored (leftovers of the arm itself)
      - an obstacle the arm passes through is the arm itself (it can't be inside a real object): dropped
      - an obstacle not seen for forget_s (and not frozen) is dropped
    """
    match_m: float = 0.04
    confirm: int = 3
    forget_s: float = 1.0
    alpha_move: float = 0.3      # = alpha_still: plain low-pass (fast_tracking raises it)
    alpha_still: float = 0.3
    alpha_shape: float = 0.3
    still_m: float = 0.004       # per-frame jitter of a still object's center (~1 point spacing)
    v_alpha: float = 0.5         # velocity low-pass
    v_min: float = 0.03          # m/s: slower than this counts as still (no prediction from noise)
    v_max: float = 0.5           # m/s: clamp, a glitch can't throw the barrier across the table
    arm_margin: float = 0.05
    tracks: list = field(default_factory=list)
    next_id: int = 0

    def update(self, blobs, t, arm_segs, camera_pos=None):
        self.tracks = [tr for tr in self.tracks if not self._arm_inside(tr, arm_segs)]
        for tr in self.tracks:
            tr.held = self._arm_close(tr, arm_segs, camera_pos)
        unmatched = list(blobs)
        for tr in sorted(self.tracks, key=lambda tr: -tr.hits):  # established tracks pick first
            if not unmatched:
                break
            d = [math.hypot(b.x - tr.x, b.y - tr.y) for b in unmatched]
            i = int(np.argmin(d))
            if d[i] > self.match_m + tr.r:
                continue
            b = unmatched.pop(i)
            tr.last_seen = t
            if tr.held:
                continue  # seen, but not trusted: keep the old shape
            dx, dy = b.x - tr.x, b.y - tr.y
            a = self.alpha_move if math.hypot(dx, dy) > self.still_m else self.alpha_still
            x0, y0 = tr.x, tr.y
            tr.x += a * dx
            tr.y += a * dy
            s = self.alpha_shape
            tr.r += s * (b.r - tr.r)
            tr.z_top += s * (b.z_top - tr.z_top)
            dt = t - tr.t_move
            if 1e-3 < dt < 0.2:  # velocity from consecutive frames only
                tr.vx += self.v_alpha * ((tr.x - x0) / dt - tr.vx)
                tr.vy += self.v_alpha * ((tr.y - y0) / dt - tr.vy)
            tr.t_move = t
            tr.hits += 1
        for b in unmatched:
            if ArmModel.near(np.array([[b.x, b.y, b.z_top]]), arm_segs, self.arm_margin + b.r)[0]:
                continue
            self.tracks.append(Track(self.next_id, b.x, b.y, b.r, b.z_top, last_seen=t, t_move=t))
            self.next_id += 1
        keep = []
        for tr in self.tracks:
            if tr.held or tr.t_move != t:  # frozen or not seen this frame: don't predict it moving
                tr.vx = tr.vy = 0.0
            if tr.held:
                tr.last_seen = t if tr.hits >= self.confirm else tr.last_seen
            gone = t - tr.last_seen > (self.forget_s if tr.hits >= self.confirm else 0.2)
            if not gone:
                keep.append(tr)
        self.tracks = keep

    def obstacles(self):
        return [tr for tr in self.tracks if tr.hits >= self.confirm]

    def predicted(self, lead_s):
        """Confirmed obstacles moved ahead by lead_s along their velocity (the camera + processing delay),
        so the barrier sits where the object is now. Still or frozen ones are unchanged."""
        out = []
        for tr in self.obstacles():
            v = math.hypot(tr.vx, tr.vy)
            if v < self.v_min or tr.held:
                out.append(tr)
                continue
            k = min(v, self.v_max) / v * min(max(lead_s, 0.0), 0.2)
            out.append(replace(tr, x=tr.x + k * tr.vx, y=tr.y + k * tr.vy))
        return out

    @staticmethod
    def _arm_inside(tr, segs, core=0.02):
        """The arm's core (2 cm around each link's axis) crosses the obstacle's axis below its top."""
        if not segs:
            return False
        axis = np.column_stack((np.full(9, tr.x), np.full(9, tr.y), np.linspace(0.1, 0.9, 9) * tr.z_top))
        return bool(ArmModel.near(axis, [(A, B, core) for A, B, _ in segs]).any())

    def _arm_close(self, tr, segs, camera_pos):
        """Arm within arm_margin of the obstacle, or blocking the camera's view of its top."""
        top = tr.center()
        # radius capped: an obstacle that got too big would count the arm as close, freeze, and never shrink back
        if ArmModel.near(top[None, :], segs, min(tr.r, 0.05) + self.arm_margin)[0]:
            return True
        if camera_pos is None:
            return False
        ray = top + np.linspace(0.0, 1.0, 20)[:, None] * (camera_pos - top)  # top -> camera
        return bool(ArmModel.near(ray, segs, 0.01).any())


# ---- calibration: table plane (from depth) + tag (position and heading only)

def fit_plane(points, iters=300, tol=0.005, seed=0):
    """Largest plane in the cloud (RANSAC), refined by least squares on its inliers.
    Returns (n, c, inlier fraction, rms): n.p + c = 0, n unit, signed so the camera (origin) is at +c."""
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        a, b, d = points[rng.choice(len(points), 3, replace=False)]
        n = np.cross(b - a, d - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs(points @ n - n @ a) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    P = points[best]
    centroid = P.mean(axis=0)
    n = np.linalg.svd(P - centroid)[2][-1]  # normal = direction of least spread
    c = -n @ centroid
    if c < 0:
        n, c = -n, -c
    rms = float(np.sqrt(np.mean((P @ n + c) ** 2)))
    return n, float(c), float(best.mean()), rms


def ray_to_plane(ray, n, c, height=0.0):
    """Where the camera ray s*ray meets the plane lifted `height` toward the camera."""
    return ray * (height - c) / (n @ ray)


def pose_from_table(n, c, center_ray, top_ray, bottom_ray, tag_xyz):
    """T_base_cam from the table plane and a tag lying on it.
    Arm z = table normal (up, toward the camera). Arm x = the tag's bottom -> top direction (away from
    the robot). The tag center is at tag_xyz in the arm frame."""
    h = tag_xyz[2]
    center = ray_to_plane(center_ray, n, c, h)
    x = ray_to_plane(top_ray, n, c, h) - ray_to_plane(bottom_ray, n, c, h)
    z = n  # n points from the table toward the camera: that's "up"
    x -= (x @ z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.column_stack((x, y, z))  # arm axes in the camera frame
    origin = center - R @ np.asarray(tag_xyz, dtype=float)
    T_cam_base = np.eye(4)
    T_cam_base[:3, :3], T_cam_base[:3, 3] = R, origin
    return np.linalg.inv(T_cam_base)


# ---- message layout for /perception/obstacles (Float64MultiArray): 5 numbers per obstacle

FIELDS = ("id", "x", "y", "r", "z_top")


def pack(tracks):
    return [float(v) for tr in tracks for v in (tr.id, tr.x, tr.y, tr.r, tr.z_top)]
