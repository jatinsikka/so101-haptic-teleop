"""Joint-space CBF filter. Run: python -m pytest src/so101_teleop/test -q (with so101_perception on the path)."""

import itertools
import time
from pathlib import Path

import numpy as np

from so101_teleop.arm import LIMITS
from so101_teleop.cbf import JointCbf, project

URDF = str(Path(__file__).resolve().parents[2] / "so101_description" / "urdf" / "so101.urdf")


def brute_force(x0, A, b):
    """Try every set of up to 5 active rules (exact, slow): the reference answer."""
    best, best_cost = None, np.inf
    feasible = lambda x: np.all(A @ x >= b - 1e-9)
    if feasible(x0):
        return x0
    for k in range(1, 6):
        for W in itertools.combinations(range(len(b)), k):
            Aw = A[list(W)]
            if abs(np.linalg.det(Aw @ Aw.T)) < 1e-10:
                continue
            lam = np.linalg.solve(Aw @ Aw.T, b[list(W)] - Aw @ x0)
            x = x0 + Aw.T @ lam
            if lam.min() >= -1e-9 and feasible(x) and np.sum((x - x0) ** 2) < best_cost:
                best, best_cost = x, np.sum((x - x0) ** 2)
    return best


def test_project_matches_brute_force():
    rng = np.random.default_rng(0)
    for _ in range(150):
        A = rng.normal(size=(8, 5))
        b = rng.normal(size=8) - 1.0  # x = 0 is often (not always) feasible
        x0 = rng.normal(size=5) * 2
        ref = brute_force(x0, A, b)
        x, ok = project(x0, A, b)
        if ref is None:
            continue
        assert ok and np.allclose(x, ref, atol=1e-6)


def cbf(**kw):
    return JointCbf(URDF, LIMITS, **kw)


def test_fast_fk_matches_urdf_fk():
    f = cbf()
    q = np.array([0.4, -0.7, 0.9, 0.3, -1.0])
    P = f.points(q)[0]
    qd = dict(zip(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"], q))
    ref = np.array([f.arm.frame(l, qd)[:3, 3] for l in ("lower_arm_link", "wrist_link", "gripper_frame_link")])
    assert np.allclose(P, ref, atol=1e-12)


def tip_z(f, q):
    return f.points(q)[0][2][2]


def test_wall_never_crossed():
    """Leader drives the shoulder down hard: the tip stops at the wall, not below it."""
    f = cbf()
    q = np.array([0.0, -0.8, 0.8, 0.0, 0.0])
    leader = np.array([0.0, 0.6, 0.8, 0.0, 0.0])  # far below the table
    z_min = 1.0
    for _ in range(400):  # 4 s at 100 Hz
        q_dot = np.clip((leader - q) * 100, -3, 3)
        q = q + f.filter(q, q_dot) / 100
        z_min = min(z_min, tip_z(f, q))
    assert z_min > f.wall_z - 1e-3, z_min
    assert abs(tip_z(f, q) - f.wall_z) < 0.003  # rests on it


def test_obstacle_kept_clear_by_gripper_and_forearm():
    """A tall tub right where the arm swings: no point of the gripper or forearm gets inside its grown shape."""
    f = cbf()
    q = np.array([-0.9, -0.3, 0.6, 0.6, 0.0])
    P = f.points(np.array([0.0, -0.3, 0.6, 0.6, 0.0]))[0]
    f.obstacles = np.array([[P[2][0], P[2][1], 0.04, P[2][2] + 0.05]])  # tub around where the tip will pass
    leader = np.array([0.9, -0.3, 0.6, 0.6, 0.0])  # pan straight through it
    worst = 1.0
    for _ in range(500):
        q = q + f.filter(q, np.clip((leader - q) * 100, -3, 3)) / 100
        P = f.points(q)[0]
        for a, bb, rad in ((1, 2, f.radius["gripper"]), (0, 1, f.radius["forearm"])):
            for s in np.linspace(0, 1, 50):
                p = (1 - s) * P[a] + s * P[bb]
                c = f.obstacles[0]
                d = max(np.hypot(*(p[:2] - c[:2])) - c[2], p[2] - c[3]) - rad
                worst = min(worst, d)
    assert worst > f.margin - 0.004, worst  # sampled line: a few mm of slack


def test_joint_limits_and_speed():
    f = cbf()
    q = np.array([1.8, -0.5, 0.5, 0.0, 0.0])
    for _ in range(200):
        q_dot = f.filter(q, np.array([5.0, 0, 0, 0, 0]))
        assert abs(q_dot[0]) <= f.v_max + 1e-9
        q = q + q_dot / 100
    assert q[0] <= f.hi[0] + 1e-6


def test_fast_enough():
    f = cbf()
    f.obstacles = np.array([[0.2, 0.1, 0.04, 0.12], [0.25, -0.1, 0.05, 0.08], [0.3, 0.0, 0.03, 0.1]])
    q = np.array([0.0, -0.5, 0.7, 0.4, 0.0])
    t = time.perf_counter()
    for _ in range(50):
        f.filter(q, np.array([0.5, 1.0, -0.5, 0.2, 0.0]))
    ms = (time.perf_counter() - t) / 50 * 1000
    print(f"joint CBF filter: {ms:.2f} ms per call (3 obstacles)")
    assert ms < 5.0  # 100 Hz loop: 10 ms budget
