// Whole-arm CBF barriers for the Touch path: gripper, forearm and upper arm vs the camera obstacles,
// gripper body and elbow vs the wall. Still the same small QP in u = the wrist point's velocity (3 numbers).
//
// The gripper moves with u (its angle is fixed within a tick). The elbow and shoulder don't: when the wrist
// moves by u, the IK bends pan/lift/elbow, so a link point p moves by
//     v_p = J_p J_W^-1 u = M_p u       (J = d point / d (pan, lift, elbow); wrist_flex doesn't move them)
// so its rule  grad_h . v_p >= -alpha h  becomes  (M_p^T grad_h) . u >= -alpha h: still linear in u.
// Along a rigid link, velocity is linear in position, so a point between the ends uses the blended M.
#pragma once

#include <algorithm>
#include <cmath>

#include "touch_driver/kinematics.hpp"

namespace touch {

using Mat3 = std::array<Vec3, 3>;  // rows

inline Mat3 identity3() { return {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}; }
inline Vec3 mat_t_vec(const Mat3& M, const Vec3& v) {  // M^T v
  return add(add(mul(v[0], M[0]), mul(v[1], M[1])), mul(v[2], M[2]));
}
inline Mat3 mat_mul(const Mat3& A, const Mat3& B) {
  Mat3 C{};
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) C[r][c] = A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c];
  return C;
}
inline Mat3 transpose3(const Mat3& A) {
  return {Vec3{A[0][0], A[1][0], A[2][0]}, Vec3{A[0][1], A[1][1], A[2][1]}, Vec3{A[0][2], A[1][2], A[2][2]}};
}
inline Mat3 inverse3(const Mat3& A) {  // caller makes sure it's invertible
  const Vec3 c0 = cross(A[1], A[2]), c1 = cross(A[2], A[0]), c2 = cross(A[0], A[1]);
  const double det = dot(A[0], c0);
  return transpose3({mul(1 / det, c0), mul(1 / det, c1), mul(1 / det, c2)});
}
inline Mat3 blend(const Mat3& A, const Mat3& B, double s) {
  return {add(mul(1 - s, A[0]), mul(s, B[0])), add(mul(1 - s, A[1]), mul(s, B[1])), add(mul(1 - s, A[2]), mul(s, B[2]))};
}

// The arm's key points and how the shoulder and elbow move per unit of wrist velocity.
struct ArmMotion {
  Vec3 S{}, E{}, W{}, T{};  // shoulder (lift axis), elbow, wrist, tool tip
  Mat3 MS{}, ME{};          // v_S = MS u, v_E = ME u   (v_W = v_T = u)
};

inline ArmMotion arm_motion(const PlanarArm& a, const Arm5& q) {
  const ArmPose p = forward(a, q);
  ArmMotion m;
  m.S = p.S, m.E = p.E, m.W = p.W, m.T = p.T;
  Mat3 JS{}, JE{}, JW{};  // numerical Jacobians, columns = pan, lift, elbow
  constexpr double eps = 1e-6;
  for (int j = 0; j < 3; ++j) {
    Arm5 qe = q;
    qe[j] += eps;
    const ArmPose pe = forward(a, qe);
    for (int r = 0; r < 3; ++r) {
      JS[r][j] = (pe.S[r] - p.S[r]) / eps;
      JE[r][j] = (pe.E[r] - p.E[r]) / eps;
      JW[r][j] = (pe.W[r] - p.W[r]) / eps;
    }
  }
  // Damped inverse of J_W: near a singularity (wrist above the pan axis) the plain inverse blows up.
  // lambda is small next to J_W's smallest stretch (~0.02 m/rad even at the IK's 20 deg elbow limit),
  // so elsewhere it is the plain inverse.
  constexpr double lambda = 0.002;
  Mat3 JtJ = mat_mul(transpose3(JW), JW);
  for (int i = 0; i < 3; ++i) JtJ[i][i] += lambda * lambda;
  const Mat3 JW_inv = mat_mul(inverse3(JtJ), transpose3(JW));
  m.MS = mat_mul(JS, JW_inv);
  m.ME = mat_mul(JE, JW_inv);
  return m;
}

// Link A -> B, `grow` = its half-thickness + margin, vs one cylinder: the closest of 9 points on the line.
inline Barrier link_cylinder_barrier(const Cylinder& c, const Vec3& A, const Vec3& B, const Mat3& MA, const Mat3& MB,
                                     double grow) {
  constexpr int kSamples = 9;
  Barrier best{{0, 0, 0}, 1e300};
  for (int i = 0; i < kSamples; ++i) {
    const double s = i / double(kSamples - 1);
    const Barrier p = cylinder_barrier(c, add(A, mul(s, sub(B, A))), grow);
    if (p.h < best.h) best = {mat_t_vec(blend(MA, MB, s), p.grad), p.h};
  }
  return best;
}

// Gripper body vs the wall: the lowest point of a cylinder (radius r) around the wrist -> tip line.
// Pointing straight at the wall this is the tip; lying flat it is the jaws' underside.
inline Barrier gripper_wall_barrier(const Wall& w, const Vec3& W, const Vec3& T, double r) {
  const Vec3 d = sub(T, W);
  const double len = norm(d);
  const double along = len > 1e-9 ? dot(d, w.normal) / len : 1.0;
  const double lean = std::sqrt(std::max(0.0, 1 - along * along));  // 0 = pointing at the wall
  const double low = std::min(dot(sub(W, w.point), w.normal), dot(sub(T, w.point), w.normal)) - r * lean;
  return {w.normal, low};
}

struct ArmGeometry {
  double gripper_radius = 0.03, forearm_radius = 0.03, upper_arm_radius = 0.03;  // half-thickness [m]
  double margin = 0.02;   // extra gap kept from each obstacle [m]
  bool whole_arm = true;  // false: the tip vs the wall and the gripper vs obstacles only (the paper's setup)
};

struct Nearest {
  double h = -1;           // distance to the nearest obstacle (thickness + margin included), -1 = none
  const char* link = "";   // which part of the arm
};

// Fills out[] (room for 2 + 3 n) and returns how many rules.
inline int arm_barriers(const ArmMotion& a, const Wall& wall, const Cylinder* obs, int n, const ArmGeometry& g,
                        Barrier* out, Nearest* nearest) {
  int m = 0;
  const Mat3 I = identity3();
  if (g.whole_arm) {
    out[m++] = gripper_wall_barrier(wall, a.W, a.T, g.gripper_radius);
    out[m++] = {mat_t_vec(a.ME, wall.normal), dot(sub(a.E, wall.point), wall.normal) - g.forearm_radius};
  } else {
    out[m++] = plane_barrier(wall, a.T);
  }
  struct Link {
    const char* name;
    const Vec3 &A, &B;
    const Mat3 &MA, &MB;
    double r;
  };
  const Link links[3] = {{"gripper", a.W, a.T, I, I, g.gripper_radius},
                         {"forearm", a.E, a.W, a.ME, I, g.forearm_radius},
                         {"upper arm", a.S, a.E, a.MS, a.ME, g.upper_arm_radius}};
  for (int i = 0; i < n; ++i)
    for (int k = 0; k < (g.whole_arm ? 3 : 1); ++k) {
      const Link& L = links[k];
      out[m] = link_cylinder_barrier(obs[i], L.A, L.B, L.MA, L.MB, L.r + g.margin);
      if (nearest && (!*nearest->link || out[m].h < nearest->h)) *nearest = {out[m].h, L.name};
      // Inside the margin already (a box set down next to the arm, camera noise): don't go deeper, but don't
      // push out either. Pushing out would move the arm on its own, and several links inside at once can ask
      // for opposite pushes (no answer -> the arm freezes).
      out[m].h = std::max(out[m].h, 0.0);
      ++m;
    }
  return m;
}

}  // namespace touch
