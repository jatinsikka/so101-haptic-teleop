"""Camera snapshot -> obstacle file. The camera says where each object is; demo_objects.yaml says its exact
size (camera radii run large and heights are capped by z_range). Each detection is matched to a known object
by height and width; a stacked object (candle on a wide base) becomes one cylinder per layer, same spot.

Also the maths for touch_measure: the arm's tip on an object's side at a few spots, a circle fit with the known
radius gives the centre (fit_circle, robust_centre).

File (~/so101_demo/obstacles.yaml), hand-editable, read by static_obstacles:
    obstacles:
      - {name: candle, x: 0.215, y: 0.0, r: 0.052, z_top: 0.028}
"""

import itertools
import math
import os
import time
from pathlib import Path

import numpy as np
import yaml

SNAPSHOT_FILE = Path(os.path.expanduser("~/so101_demo/obstacles.yaml"))
MAX_COST = 1.0  # worse than this = not that object


def load_objects(path):
    """demo_objects.yaml -> {name: [(r, z_top), ...]} in metres, bottom layer first, heights from the table."""
    data = yaml.safe_load(open(path, encoding="utf-8")) or {}
    base = float(data.get("surface_cm", 0.0))
    return {name: [(d / 200.0, (base + h) / 100.0) for d, h in o["layers"]] for name, o in data["objects"].items()}


def cost(det, layers, z_cap):
    """How unlike a detection (x, y, r, z_top) is this object. The camera sees the widest layer and the top,
    capped at z_cap."""
    r = max(rl for rl, _ in layers)
    h = min(layers[-1][1], z_cap)
    return abs(det[3] - h) / max(h, 0.05) + 0.5 * abs(det[2] - r) / r


def match(dets, objects, z_cap):
    """Best one-to-one pairing -> ({name: det}, [unmatched dets]). Most matches first, then lowest cost."""
    names = list(objects)
    best, best_key = {}, (0, 0.0)
    for k in range(min(len(dets), len(names)), 0, -1):
        for picked in itertools.permutations(range(len(dets)), k):
            for chosen in itertools.combinations(names, k):
                costs = [cost(dets[i], objects[n], z_cap) for i, n in zip(picked, chosen)]
                if max(costs) > MAX_COST:
                    continue
                key = (k, -sum(costs))
                if not best or key > best_key:
                    best, best_key = {n: dets[i] for i, n in zip(picked, chosen)}, key
        if best:
            break
    used = {id(d) for d in best.values()}
    return best, [d for d in dets if id(d) not in used]


def cylinders(matched, objects):
    """{name: det} -> [(name, x, y, r, z_top)], one per layer at the camera's position."""
    return [(n, d[0], d[1], r, z) for n, d in matched.items() for r, z in objects[n]]


def save(path, cyls, unmatched, missing):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    row = lambda n, x, y, r, z: f"{{name: {n}, x: {x:.3f}, y: {y:.3f}, r: {r:.4f}, z_top: {z:.4f}}}"
    lines = [f"# obstacles snapshot {time.strftime('%Y-%m-%d %H:%M')}: positions from the camera, sizes from demo_objects",
             "# arm frame, m: x out from base_link (3.9 cm behind the base motor), y + = the arm's left. Edit freely.",
             "obstacles:"]
    lines += [f"  - {row(*c)}" for c in cyls]
    if missing:
        lines.append(f"# not found by the camera: {', '.join(missing)}")
    if unmatched:
        lines.append("# seen but not a known object (camera size; uncomment to use):")
        lines += [f"#  - {row('unknown', *d)}" for d in unmatched]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def load(path):
    """Obstacle file -> flat [x, y, r, z_top, ...]."""
    data = yaml.safe_load(open(path, encoding="utf-8")) or {}
    return [float(o[k]) for o in data.get("obstacles") or [] for k in ("x", "y", "r", "z_top")]


def layer_radius(layers, z):
    """Radius of the layer at height z (a candle: its base below the base's top, its body above)."""
    for r, z_top in layers:
        if z <= z_top + 0.005:
            return r
    return layers[-1][0]


def fit_circle(pts, c0, iters=30):
    """Centre minimising sum (|p - c| - r_i)^2 (Gauss-Newton from c0). pts: [(x, y, r)] -> (centre, rms m)."""
    c = np.array(c0, float)
    P = np.array([p[:2] for p in pts], float)
    R = np.array([p[2] for p in pts], float)
    if len(pts) == 1:  # one touch: the centre is r further along the line from c0's side
        d = P[0] - c
        return P[0] - R[0] * d / max(np.linalg.norm(d), 1e-9), 0.0
    for _ in range(iters):
        d = c - P
        n = np.linalg.norm(d, axis=1).clip(1e-9)
        step = np.linalg.lstsq(d / n[:, None], R - n, rcond=None)[0]
        c += step
        if np.linalg.norm(step) < 1e-7:
            break
    return c, float(np.sqrt(np.mean((np.linalg.norm(c - P, axis=1) - R) ** 2)))


def robust_centre(pts, c0, off=0.008):
    """fit_circle, then drop every touch more than `off` off the circle at once (a jaw's side instead of its tip)
    and refit, until none are; at least 3 stay. One at a time doesn't work: the bad ones pull the circle toward
    themselves, so after the worst goes the rest look fine. -> (centre, rms, kept, dropped)."""
    keep = list(pts)
    c, rms = fit_circle(keep, c0)
    while len(keep) > 3:
        res = np.array([abs(np.hypot(p[0] - c[0], p[1] - c[1]) - p[2]) for p in keep])
        bad = [i for i in np.argsort(-res) if res[i] > off][:len(keep) - 3]
        if not bad:
            break
        keep = [p for i, p in enumerate(keep) if i not in bad]
        c, rms = fit_circle(keep, c)
    return c, rms, len(keep), len(pts) - len(keep)


def write_layout(path, centres, objects, note):
    """{name: (x, y)} + sizes from demo_objects -> obstacle file (hand-editable)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"# obstacles {time.strftime('%Y-%m-%d %H:%M')}: {note}",
             "# arm frame, m: x out from base_link (3.9 cm behind the base motor), y + = the arm's left. Edit freely.",
             "obstacles:"]
    lines += [f"  - {{name: {n}, x: {x:.3f}, y: {y:.3f}, r: {r:.4f}, z_top: {z:.4f}}}"
              for n, (x, y) in centres.items() for r, z in objects[n]]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def load_centres(path):
    """Obstacle file -> {name: (x, y)} (one entry per object, layers share it)."""
    data = yaml.safe_load(open(path, encoding="utf-8")) or {}
    return {o["name"]: (float(o["x"]), float(o["y"])) for o in data.get("obstacles") or []}


def take(dets, objects_file, z_cap, path=SNAPSHOT_FILE):
    """Match, save, and return a one-line summary per object for the log."""
    objects = load_objects(objects_file)
    matched, unmatched = match(dets, objects, z_cap)
    missing = [n for n in objects if n not in matched]
    save(path, cylinders(matched, objects), unmatched, missing)
    out = [f"{n}: {d[0] * 100:.1f} cm out, {d[1] * 100:+.1f} cm left (camera r {d[2] * 100:.1f} h {d[3] * 100:.1f})"
           for n, d in matched.items()]
    out += [f"NOT FOUND: {n}" for n in missing]
    out += [f"unknown (left out): {d[0] * 100:.1f} cm out, {d[1] * 100:+.1f} cm left, r {d[2] * 100:.1f} h "
            f"{d[3] * 100:.1f}" for d in unmatched]
    return out
