// Math + safety filters. No device/ROS/graphics code -> unit-tested in test/test_haptic_math.cpp.
//
// Frames:
//   touch: CHAI3D device frame. x toward you, y right, z up. [m]
//   arm:   SO-101 base_link.   x forward,     y left,  z up. [m]
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace touch {

using Vec3 = std::array<double, 3>;
using Arm5 = std::array<double, 5>;  // pan, lift, elbow, wrist_flex, wrist_roll

constexpr double kPi = 3.14159265358979323846;  // M_PI isn't standard C++

// Hard caps. Compiled in so the YAML can only go lower.
// Touch (CHAI3D spec): 3.3 N peak, 0.88 N continuous, 400 N/m, 4 N/(m/s).
constexpr double kHardMaxForce_N = 2.5;               // short presses only (0.88 N continuous)
constexpr double kHardMaxStiffness_N_per_m = 400;  // the Touch max: stiffer goes unstable
constexpr double kHardMaxDamping_Ns_per_m = 4.0;
constexpr double kHardMaxSlew_N_per_s = 200.0;  // 0 -> 2.5 N in 12 ms: a crisp contact onset
constexpr double kHardMaxTransient_N = 1.5;     // contact "click" amplitude: short and decaying, never sustained

// ---- vectors
inline double clamp(double x, double lo, double hi) { return std::min(std::max(x, lo), hi); }
inline Vec3 add(const Vec3& a, const Vec3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vec3 mul(double s, const Vec3& a) { return {s * a[0], s * a[1], s * a[2]}; }
inline double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline bool finite(const Vec3& a) { return std::isfinite(a[0]) && std::isfinite(a[1]) && std::isfinite(a[2]); }
inline double wrap_angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }  // (-pi, pi]

// ---- 1. position map with clutch
// Anchors are set when button 1 is pressed:
//   p_arm = arm_anchor + scale * S * (p_touch - touch_anchor),   S = diag(sign)
// Release, re-center the stylus, press again: arm stays put (indexing).
// S is its own inverse and orthogonal, so the same S maps forces back.
struct WorkspaceMap {
  double scale = 2.0;
  Vec3 sign{1, -1, 1};  // toward you (+x) -> arm out (+x); your right (+y) -> arm's right (-y); up -> up
  Vec3 touch_anchor{};
  Vec3 arm_anchor{};
};

inline Vec3 flip(const Vec3& s, const Vec3& v) { return {s[0] * v[0], s[1] * v[1], s[2] * v[2]}; }

inline Vec3 touch_to_arm(const WorkspaceMap& m, const Vec3& p_touch) {
  return add(m.arm_anchor, mul(m.scale, flip(m.sign, sub(p_touch, m.touch_anchor))));
}
// Arm-frame displacement -> the stylus displacement that causes it. Springs use this,
// so every stiffness is "as felt at the stylus".
inline Vec3 arm_delta_to_touch(const WorkspaceMap& m, const Vec3& d_arm) { return mul(1.0 / m.scale, flip(m.sign, d_arm)); }
inline Vec3 arm_dir_to_touch(const WorkspaceMap& m, const Vec3& n_arm) { return flip(m.sign, n_arm); }
inline Vec3 touch_dir_to_arm(const WorkspaceMap& m, const Vec3& v_touch) { return flip(m.sign, v_touch); }

// ---- 2. stylus orientation -> wrist
// pitch = asin(axis_z): tilt of the stylus axis.         -> wrist_flex (via tool pitch)
// twist = rotation about the stylus axis since anchor.   -> wrist_roll
// twist: project a stylus-fixed vector (anchor b0, now b) onto the plane normal to axis a,
//        signed angle between the projections about a.
inline double stylus_pitch(const Vec3& axis) { return std::asin(clamp(axis[2], -1.0, 1.0)); }

inline double twist_about(const Vec3& a, const Vec3& b0, const Vec3& b) {
  const Vec3 p0 = sub(b0, mul(dot(b0, a), a));
  const Vec3 p1 = sub(b, mul(dot(b, a), a));
  return std::atan2(dot(a, cross(p0, p1)), dot(p0, p1));
}

// ---- 3. virtual wall (plane in the arm frame)
// depth = (point - p) . n          > 0: inside (n points to free space)
// proxy = p + depth * n            closest surface point (used by the floor backstop)
// f     = max(0, k*depth - b*v_n)  impedance force, felt at the stylus; never pulls
// Damper needed: a sampled spring adds energy each bounce (passive if b > k*T/2).
struct Wall {
  Vec3 point{0.0, 0.0, 0.05};
  Vec3 normal{0.0, 0.0, 1.0};  // unit (node normalizes)
  double stiffness = 150.0;    // N/m at the stylus
  double damping = 0.5;        // N/(m/s) at the stylus
};

struct WallProxy {
  double depth = 0.0;  // arm frame [m], > 0 = inside
  Vec3 proxy{};        // arm frame
};

inline WallProxy wall_proxy(const Wall& w, const Vec3& p) {
  WallProxy r;
  r.depth = dot(sub(w.point, p), w.normal);
  r.proxy = r.depth > 0.0 ? add(p, mul(r.depth, w.normal)) : p;
  return r;
}

// depth_touch [m], v_normal [m/s] in touch terms
inline double wall_force_mag(double k, double b, double depth_touch, double v_normal) {
  if (depth_touch <= 0.0) return 0.0;
  return std::max(0.0, k * depth_touch - b * v_normal);
}

// ---- CBF wall: Bloom et al., "Haptic virtual fixtures for telemanipulation using CBFs", IEEE ToH 2026
// The arm target x chases the hand, filtered so it can't cross the wall:
//   tracking  (eq. 7):   u = K (x_hand - x)              K = tracking gain [1/s]
//   barrier   (eq. 16):  h = n . (x_tip - wall.point)    height above the wall, safe while h >= 0
//   CBF       (eq. 14):  n . u* >= -alpha h              approach at most alpha x height
//   closed form (eq. 26, 29), one wall:  Psi = n . u + alpha h
//       Psi >= 0: u* = u            (safe: untouched)
//       Psi <  0: u* = u - Psi n    (only the part INTO the wall is cut; sideways stays free)
//   force     (eq. 23, 32): F = D (u* - u) = -D Psi n    felt as damping when you come in too fast
// When does the force start? (eq. 35) ratio K/alpha > 1: BEFORE the hand reaches the wall
//   (if it comes in too fast); = 1: AT the wall; < 1: only once the hand is PAST it.
// Never crosses in discrete time: h_next >= (1 - alpha dt) h >= 0 while alpha dt <= 1.
struct CbfResult {
  Vec3 u_safe{};        // u*, the filtered velocity
  double removed = 0;   // -Psi when active (speed removed along n, >= 0), else 0
};

inline CbfResult cbf_filter(const Vec3& n, double h, const Vec3& u, double alpha) {
  const double psi = dot(n, u) + alpha * h;
  if (psi >= 0.0) return {u, 0.0};
  return {sub(u, mul(psi, n)), -psi};
}

// ---- several barriers at once: the wall + obstacles from the camera (paper eq. 22, in task space)
// Each barrier i gives one linear rule on u*:   grad_i . u* >= -alpha h_i
// The safety filter is the QP   min |u* - u|^2  subject to all rules   (the closest safe command).
// One rule: the closed form above. Several: the answer touches at most 3 of them (u has 3 numbers), so try
// every set of 1-3 "active" rules, project u onto them, and keep the closest result that obeys every rule
// with non-negative multipliers (KKT). A few hundred tiny solves at most: fine at 1 kHz.
struct Barrier {
  Vec3 grad{};    // the rule's row: grad . u >= -alpha h. Unit dh/dx for a point moving with u (any length works)
  double h = 0;   // > 0 safe, distance to the surface [m]
};

// Obstacle from the camera: a vertical cylinder standing on the table.
struct Cylinder {
  double x = 0, y = 0, r = 0, z_top = 0;  // arm frame [m]
};

inline Barrier plane_barrier(const Wall& w, const Vec3& p) { return {w.normal, dot(sub(p, w.point), w.normal)}; }

// Distance from p to the cylinder grown by `margin` (exact outside, so the barrier is smooth around it).
//   beside it: distance to the side    above it: height over the top    near the rim: distance to the edge
inline Barrier cylinder_barrier(const Cylinder& c, const Vec3& p, double margin) {
  const double dx = p[0] - c.x, dy = p[1] - c.y;
  const double rho = std::hypot(dx, dy);
  const Vec3 out = rho > 1e-9 ? Vec3{dx / rho, dy / rho, 0.0} : Vec3{1.0, 0.0, 0.0};  // sideways, away
  const double dr = rho - (c.r + margin);    // > 0: beside it
  const double dz = p[2] - (c.z_top + margin);  // > 0: above it
  if (dr > 0 && dz > 0) {                    // past the rim, diagonally
    const double d = std::hypot(dr, dz);
    return {{out[0] * dr / d, out[1] * dr / d, dz / d}, d};
  }
  if (dr >= dz) return {out, dr};            // beside (or inside, nearest the side)
  return {{0, 0, 1}, dz};                    // above (or inside, nearest the top)
}

// The whole gripper, not one point: the segment from the wrist A to the tip B, `radius` thick.
// Every point on it moves with the same command velocity u (the gripper's angle is fixed within a tick),
// so the barrier is simply the closest point's: one rule per obstacle, whatever part of the gripper is nearest.
inline Barrier segment_cylinder_barrier(const Cylinder& c, const Vec3& A, const Vec3& B, double radius,
                                        double margin) {
  constexpr int kSamples = 9;  // ~1.2 cm apart on the 10 cm gripper
  Barrier best = cylinder_barrier(c, A, radius + margin);
  for (int i = 1; i < kSamples; ++i) {
    const Barrier b = cylinder_barrier(c, add(A, mul(i / double(kSamples - 1), sub(B, A))), radius + margin);
    if (b.h < best.h) best = b;
  }
  return best;
}

struct QpResult {
  Vec3 u_safe{};
  Vec3 delta{};        // u* - u: what the filter changed (-> CBF force)
  int active = 0;      // rules holding u* back
  bool solved = true;  // false: rules conflict (already inside two), u* = 0
};

inline QpResult cbf_qp(const Barrier* b, int m, const Vec3& u, double alpha) {
  constexpr double kTol = 1e-9;
  auto ok = [&](const Vec3& v) {
    for (int i = 0; i < m; ++i)
      if (dot(b[i].grad, v) < -alpha * b[i].h - kTol) return false;
    return true;
  };
  QpResult best;
  best.u_safe = u;
  if (ok(u)) return best;  // already safe: untouched

  // Skip rules that can't be active. If every h >= 0, u* = 0 is allowed, so |u*| <= |u| (projection onto a set
  // holding 0). A rule with alpha h >= |grad| |u| then holds for every such command: it can't hold u* back.
  bool all_safe = true;
  for (int i = 0; i < m; ++i) all_safe = all_safe && b[i].h >= 0;
  int cand[64], n = 0;
  for (int i = 0; i < m && n < 64; ++i)
    if (!all_safe || alpha * b[i].h < norm(b[i].grad) * norm(u)) cand[n++] = i;

  double best_cost = 1e300;
  bool found = false;
  int idx[3];
  // active set S: u* = u + sum lambda_j g_j, with g_j . u* = -alpha h_j for j in S  ->  G lambda = rhs
  auto try_set = [&](int k) {
    double G[3][3], rhs[3], lam[3];
    for (int a = 0; a < k; ++a) {
      for (int c = 0; c < k; ++c) G[a][c] = dot(b[idx[a]].grad, b[idx[c]].grad);
      rhs[a] = -alpha * b[idx[a]].h - dot(b[idx[a]].grad, u);
    }
    // Cramer's rule (k <= 3)
    auto det3 = [](double M[3][3], int k) {
      if (k == 1) return M[0][0];
      if (k == 2) return M[0][0] * M[1][1] - M[0][1] * M[1][0];
      return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
             M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    };
    const double D = det3(G, k);
    if (std::fabs(D) < 1e-9) return;  // parallel rules: a smaller set covers it
    for (int a = 0; a < k; ++a) {
      double Ga[3][3];
      for (int r = 0; r < k; ++r)
        for (int c = 0; c < k; ++c) Ga[r][c] = c == a ? rhs[r] : G[r][c];
      lam[a] = det3(Ga, k) / D;
      if (lam[a] < -kTol) return;  // that rule would pull, not push: not active
    }
    Vec3 v = u;
    for (int a = 0; a < k; ++a) v = add(v, mul(lam[a], b[idx[a]].grad));
    const double cost = dot(sub(v, u), sub(v, u));
    if (cost < best_cost && ok(v)) {
      best_cost = cost;
      best.u_safe = v;
      best.active = k;
      found = true;
    }
  };
  for (int i = 0; i < n; ++i) {
    idx[0] = cand[i];
    try_set(1);
    for (int j = i + 1; j < n; ++j) {
      idx[1] = cand[j];
      try_set(2);
      for (int k = j + 1; k < n; ++k) {
        idx[2] = cand[k];
        try_set(3);
      }
    }
  }
  if (!found) {  // conflicting rules: stop
    best.u_safe = {0, 0, 0};
    best.solved = false;
  }
  best.delta = sub(best.u_safe, u);
  return best;
}

// One joint, one tick: move q toward goal at most v_max fast, change speed at most a_max per second, and start
// braking early enough to stop ON the goal (a joint at speed v needs v^2 / 2a to stop, so v <= sqrt(2 a d)).
// The servo brakes at its own acceleration limit: a command that stops faster than that makes it overshoot and
// swing back. With a_max below the servo's limit it can follow the command exactly.
inline void accel_limited_step(double& q, double& v, double goal, double v_max, double a_max, double dt) {
  const double d = goal - q;
  const double v_want = std::copysign(std::min({v_max, std::sqrt(2 * a_max * std::fabs(d)), std::fabs(d) / dt}), d);
  v += clamp(v_want - v, -a_max * dt, a_max * dt);
  q += v * dt;
}

// Past the wall the CBF removes all of u = K x gap, so its force acts like a spring of stiffness D x K.
// K is changed live: keep D x K under the wall's hard cap whatever K is.
inline double cbf_damping_capped(double D, double K) {
  return std::min(D, kHardMaxStiffness_N_per_m / std::max(K, 1e-6));
}

// ---- 4. output safety filter (every force sent goes through this)
// NaN/inf -> return false, output 0 (caller latches a fault)
// |F| clamped to max_N, direction kept
// |F - F_prev| <= slew * dt, dt capped at 2 ms (a stalled tick can't allow a big jump)
inline bool safe_force(const Vec3& desired, const Vec3& prev, double max_N, double slew_N_per_s, double dt, Vec3& out) {
  if (!finite(desired) || !finite(prev)) {
    out = {0.0, 0.0, 0.0};
    return false;
  }
  const double mx = clamp(max_N, 0.0, kHardMaxForce_N);
  const double step = clamp(slew_N_per_s, 0.0, kHardMaxSlew_N_per_s) * clamp(dt, 0.0, 0.002);
  Vec3 target = desired;
  const double m = norm(target);
  if (m > mx) target = mul(mx / m, target);
  Vec3 d = sub(target, prev);
  const double dm = norm(d);
  if (dm > step) d = mul(step / dm, d);
  out = add(prev, d);
  const double om = norm(out);
  if (om > mx) out = mul(mx / om, out);
  return true;
}

// ---- contact transient (event-based haptics, Kuchenbecker, Fiene & Niemeyer 2006)
// A real hard surface rings for a few ms when you hit it. Playing that decaying sinusoid at impact, on top of
// the 400 N/m spring, makes the wall feel much harder than more stiffness could (the Touch can't go stiffer).
//   F(t) = amp * exp(-t/decay) * sin(2 pi f t) * dir,   amp = gain * impact speed (capped)
// It starts at 0 (sin), is gone after ~5 decays, and a lockout stops hits from chaining into a buzz.
// It goes on AFTER the slew limit (which would smooth it away), with its own hard cap.
struct Transient {
  Vec3 dir{};      // touch frame, unit: out of the barrier
  double amp = 0;  // N at t = 0
  double t = 1e9;  // s since the hit
};

// Start a transient if speed_in (m/s into the barrier, at the stylus) is real and the last one is over.
inline bool transient_hit(Transient& tr, const Vec3& dir, double speed_in, double gain, double max_N,
                          double lockout_s) {
  if (!(speed_in > 0.005) || !finite(dir) || norm(dir) < 1e-9 || tr.t < lockout_s) return false;
  tr.dir = mul(1.0 / norm(dir), dir);
  tr.amp = std::min({gain * speed_in, max_N, kHardMaxTransient_N});
  tr.t = 0.0;
  return true;
}

// Advance by dt and return this tick's force (zero once it has died out).
inline Vec3 transient_force(Transient& tr, double freq_hz, double decay_s, double dt) {
  const double tau = std::max(decay_s, 1e-3);
  const double t = tr.t;
  tr.t += clamp(dt, 0.0, 0.002);
  if (t > 5 * tau) return {0, 0, 0};
  return mul(tr.amp * std::exp(-t / tau) * std::sin(2 * 3.14159265358979 * freq_hz * t), tr.dir);
}

// 1st-order low-pass: y += alpha * (x - y), alpha = dt / (dt + 1/(2*pi*fc))
inline double lowpass_alpha(double fc_hz, double dt) {
  if (fc_hz <= 0.0) return 1.0;
  return dt / (dt + 1.0 / (2.0 * kPi * fc_hz));
}

}  // namespace touch
