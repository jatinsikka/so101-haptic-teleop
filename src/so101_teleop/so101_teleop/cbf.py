"""Joint-space CBF safety filter for the leader arm (Bloom et al., IEEE ToH 2026, eq. 22). No ROS: unit-tested.

The leader gives joint angles, so the filter works on joint speeds q_dot (5 arm joints):

    minimize   |q_dot - q_dot_wanted|^2                 the closest safe command
    subject to grad_h . J(q) . q_dot >= -alpha h         each barrier (J: joint speeds -> that point's speed)
               q_dot >= -alpha (q - q_min), ...          joint limits, as barriers
               |q_dot| <= v_max                          motor speed limits

Barriers: the wall (tip height above it) and each camera obstacle on two links, the gripper (wrist -> tip)
and the forearm (elbow -> wrist), each with its own thickness + margin. Unlike the Touch path (task space),
every protected point has its own Jacobian, so the forearm is protected too.
Inside a barrier already (h < 0), the rule is "don't go deeper", not "get out now": nothing moves on its own.
"""

import numpy as np

from so101_perception.geometry import ArmModel

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
LINKS = ("lower_arm_link", "wrist_link", "gripper_frame_link")  # elbow, wrist, tip
CHAIN = ("shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link", "gripper_frame_link")


# ---- the QP: closest point to x0 with A x >= b
def project(x0, A, b, tol=1e-9, max_iter=50):
    """min |x - x0|^2  s.t.  A x >= b.   Active set: add the most violated rule, project onto the active rules
    (x = x0 + A_W^T lambda, solve for lambda), drop any rule whose lambda < 0 (it would pull, not push), repeat.
    Returns (x, ok). ok = False: no answer found (rules conflict) -> caller holds still."""
    W = []
    x = x0.copy()
    for _ in range(max_iter):
        viol = b - A @ x
        viol[W] = -np.inf
        i = int(np.argmax(viol))
        if viol[i] <= tol:
            return x, True
        W.append(i)
        while W:
            Aw = A[W]
            lam = np.linalg.lstsq(Aw @ Aw.T, b[W] - Aw @ x0, rcond=None)[0]
            if lam.min() >= -tol:
                break
            W.pop(int(np.argmin(lam)))
        x = x0 + (A[W].T @ lam if W else 0.0)
    return x, False


# ---- barriers (same shapes as touch_driver's haptic_math.hpp)
def cylinder_barrier(c, p, grow):
    """Distance from p to the vertical cylinder c = (x, y, r, z_top) grown by `grow`, and its gradient."""
    d = p[:2] - c[:2]
    rho = np.hypot(*d)
    out = np.array([d[0] / rho, d[1] / rho, 0.0]) if rho > 1e-9 else np.array([1.0, 0.0, 0.0])
    dr, dz = rho - (c[2] + grow), p[2] - (c[3] + grow)
    if dr > 0 and dz > 0:  # past the rim
        h = np.hypot(dr, dz)
        return h, np.array([out[0] * dr / h, out[1] * dr / h, dz / h])
    if dr >= dz:
        return dr, out
    return dz, np.array([0.0, 0.0, 1.0])


class JointCbf:
    def __init__(self, urdf, limits, alpha=10 / 3, wall_z=0.015, margin=0.02, gripper_radius=0.03,
                 forearm_radius=0.03, v_max=3.0, samples=9):
        self.arm = ArmModel(urdf)
        self.lo, self.hi = limits[:5, 0] + 0.02, limits[:5, 1] - 0.02  # 1 degree inside the URDF limits
        self.alpha, self.wall_z, self.margin = alpha, wall_z, margin
        self.radius = {"gripper": gripper_radius, "forearm": forearm_radius}
        self.v_max = v_max
        self.s = np.linspace(0.0, 1.0, samples)
        self.obstacles = np.zeros((0, 4))  # rows: x, y, r, z_top
        self.last = {}                     # for logging: what held the arm back

    def _positions(self, qd):
        """Elbow, wrist, tip in one pass down the chain (base -> tip)."""
        out, T = {}, np.eye(4)
        for link in CHAIN:
            T = T @ self._joint(link, qd)
            out[link] = T[:3, 3]
        return np.array([out[l] for l in LINKS])

    def _joint(self, link, qd):
        """Transform from the parent link to `link` at the current joint angle."""
        name, _, T_origin, axis, kind = self.arm.joints[link]
        if kind not in ("revolute", "continuous") or not np.any(axis):
            return T_origin
        k = axis / np.linalg.norm(axis)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        a = qd.get(name, 0.0)
        R = np.eye(4)
        R[:3, :3] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
        return T_origin @ R

    def points(self, q):
        """Elbow, wrist, tip positions (3, 3) and their Jacobians (3, 3, 5), numerically."""
        qd = dict(zip(ARM_JOINTS, q))
        P = self._positions(qd)
        J = np.zeros((3, 3, 5))
        eps = 1e-6
        for j, name in enumerate(ARM_JOINTS):
            qe = dict(qd)
            qe[name] += eps
            J[:, :, j] = (self._positions(qe) - P) / eps
        return P, J

    def rules(self, q):
        """A, b with A q_dot >= b, and a name per row."""
        P, J = self.points(q)
        rows, b, names = [], [], []

        def add(grad_q, h, name):
            rows.append(grad_q)
            b.append(-self.alpha * max(h, 0.0))  # inside already: just don't go deeper
            names.append(name)

        add(J[2][2], P[2][2] - self.wall_z, "wall")  # tip height above the wall: d(tip z)/dq
        for k, c in enumerate(self.obstacles):
            for link, (a, bb) in (("gripper", (1, 2)), ("forearm", (0, 1))):
                best = None
                for s in self.s:  # closest point on the link's center line
                    p = (1 - s) * P[a] + s * P[bb]
                    h, g = cylinder_barrier(c, p, self.radius[link] + self.margin)
                    if best is None or h < best[0]:
                        best = (h, g, (1 - s) * J[a] + s * J[bb])
                h, g, Jp = best
                add(g @ Jp, h, f"obstacle {k} ({link})")
        eye = np.eye(5)
        for j in range(5):
            add(eye[j], q[j] - self.lo[j], f"{ARM_JOINTS[j]} min")
            add(-eye[j], self.hi[j] - q[j], f"{ARM_JOINTS[j]} max")
            rows += [eye[j], -eye[j]]  # speed limits (not barriers)
            b += [-self.v_max, -self.v_max]
            names += [f"{ARM_JOINTS[j]} speed", f"{ARM_JOINTS[j]} speed"]
        return np.array(rows), np.array(b), names

    def filter(self, q, q_dot):
        """Safe joint speeds closest to q_dot."""
        A, b, names = self.rules(np.asarray(q, float))
        x, ok = project(np.asarray(q_dot, float), A, b)
        if not ok:
            x = np.zeros(5)
        active = [n for n, r in zip(names, A @ x - b) if r < 1e-6 and "speed" not in n]
        self.last = {"ok": ok, "active": active, "changed": float(np.linalg.norm(x - q_dot))}
        return x
