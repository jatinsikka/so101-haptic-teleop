// Tests for haptic_math.hpp. No device, no ROS. Exit code 0 = all passed.
// Each test is also a small, checkable statement of a concept from the README.
#include <chrono>
#include <cstdio>
#include <random>

#include "touch_driver/haptic_math.hpp"

using namespace touch;

static int failures = 0;
#define CHECK(cond, ...)                                          \
  do {                                                            \
    if (!(cond)) {                                                \
      ++failures;                                                 \
      std::printf("FAIL %s:%d  %s  ", __FILE__, __LINE__, #cond); \
      std::printf(__VA_ARGS__);                                   \
      std::printf("\n");                                          \
    }                                                             \
  } while (0)
static bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
static bool near3(const Vec3& a, const Vec3& b, double tol = 1e-9) { return norm(sub(a, b)) <= tol; }

// The clutch: at the anchor the arm is exactly at its anchor. Default signs [1,-1,1], scale 2:
// stylus 1 cm TOWARD you (+x touch) -> arm 2 cm OUT (+x arm); 1 cm to your right -> arm 2 cm to -y.
static void test_workspace_map() {
  WorkspaceMap m;
  m.touch_anchor = {0.01, -0.02, 0.03};
  m.arm_anchor = {0.25, 0.0, 0.15};
  CHECK(near3(touch_to_arm(m, m.touch_anchor), m.arm_anchor), "anchor");
  const Vec3 p = touch_to_arm(m, add(m.touch_anchor, {0.01, 0, 0}));
  CHECK(near3(p, {0.27, 0.0, 0.15}), "toward you -> arm out: %g %g %g", p[0], p[1], p[2]);
  const Vec3 rt = touch_to_arm(m, add(m.touch_anchor, {0, 0.01, 0}));
  CHECK(near3(rt, {0.25, -0.02, 0.15}), "your right -> arm -y");
  const Vec3 up = touch_to_arm(m, add(m.touch_anchor, {0, 0, 0.01}));
  CHECK(near3(up, {0.25, 0.0, 0.17}), "up -> up");
  // a spring in the arm frame, mapped back, has the SAME direction as the hand motion that caused it
  const Vec3 d_touch{0.003, -0.004, 0.002};
  const Vec3 d_arm = sub(touch_to_arm(m, add(m.touch_anchor, d_touch)), m.arm_anchor);
  CHECK(near3(arm_delta_to_touch(m, d_arm), d_touch), "round trip");
}

// Twist: rotate a stylus frame about its own axis by a known angle; we must measure that angle.
static void test_twist() {
  const Vec3 a{0, 0.6, 0.8};   // some stylus axis (unit)
  const Vec3 b0{1, 0, 0};      // perpendicular to it
  const Vec3 c = cross(a, b0); // the third axis
  for (double ang : {0.0, 0.3, -1.2, 2.5}) {
    const Vec3 b = add(mul(std::cos(ang), b0), mul(std::sin(ang), c));
    CHECK(near(twist_about(a, b0, b), ang, 1e-12), "twist %g got %g", ang, twist_about(a, b0, b));
  }
  CHECK(near(stylus_pitch({0, 0, 1}), kPi / 2), "pitch up");
  CHECK(near(stylus_pitch({1, 0, 0}), 0.0), "pitch level");
}

static void test_wall() {
  Wall w;  // plane z = 0.05, normal +z
  WallProxy r = wall_proxy(w, {0.3, 0, 0.10});
  CHECK(r.depth < 0 && near3(r.proxy, {0.3, 0, 0.10}), "free space: proxy = hand");
  r = wall_proxy(w, {0.3, 0.1, 0.03});  // 2 cm inside
  CHECK(near(r.depth, 0.02, 1e-12) && near3(r.proxy, {0.3, 0.1, 0.05}, 1e-12), "proxy on the surface");
  CHECK(near(wall_force_mag(150, 0.5, 0.01, 0.0), 1.5, 1e-12), "spring");
  CHECK(near(wall_force_mag(150, 0.5, 0.01, -0.2), 1.6, 1e-12), "moving in: damper adds");
  CHECK(near(wall_force_mag(150, 0.5, 0.01, 10.0), 0.0), "leaving fast: never pulls");
  CHECK(near(wall_force_mag(150, 0.5, -0.01, 0.0), 0.0), "outside: nothing");
}

static void test_safe_force() {
  Vec3 out;
  const double dt = 0.001;
  // slew: from 0, a huge request moves only slew*dt per tick
  CHECK(safe_force({100, 0, 0}, {0, 0, 0}, 1.0, 10.0, dt, out), "finite input rejected");
  CHECK(near(norm(out), 0.01), "slew %g", norm(out));
  // clamp preserves direction
  Vec3 prev{0, 0, 0};
  for (int k = 0; k < 2000; ++k) { safe_force({3, 4, 0}, prev, 1.0, 10.0, dt, out); prev = out; }
  CHECK(near3(out, {0.6, 0.8, 0}, 1e-9), "clamp %g %g %g", out[0], out[1], out[2]);
  // compiled-in hard caps beat a reckless config
  safe_force({100, 0, 0}, {0, 0, 0}, 1e6, 1e6, dt, out);
  CHECK(norm(out) <= kHardMaxSlew_N_per_s * dt + 1e-12, "slew cap %g", norm(out));
  prev = {0, 0, 0};
  for (int k = 0; k < 2000; ++k) { safe_force({100, 0, 0}, prev, 1e6, 1e6, dt, out); prev = out; }
  CHECK(near(norm(out), kHardMaxForce_N), "hard cap %g", norm(out));
  // a stalled tick (dt = 0.5 s) must not allow a big jump
  safe_force({1, 0, 0}, {0, 0, 0}, 1.0, 10.0, 0.5, out);
  CHECK(norm(out) <= 10.0 * 0.002 + 1e-12, "dt cap %g", norm(out));
  // NaN anywhere -> refuse, output zero
  CHECK(!safe_force({std::nan(""), 0, 0}, {0.5, 0, 0}, 1.0, 10.0, dt, out), "NaN accepted");
  CHECK(near3(out, {0, 0, 0}), "NaN output not zero");
  CHECK(!safe_force({0, 0, 0}, {INFINITY, 0, 0}, 1.0, 10.0, dt, out), "inf prev accepted");
}

// Simulate the CBF wall as the haptic loop runs it: target x chases the hand at u = K (hand - x),
// filtered. Wall z = 0, normal +z. The hand moves down at 5 cm/s from z = 10 cm to z = -5 cm.
// Returns the hand height when the force first switched on, and the lowest target height.
struct CbfRun {
  double hand_z_at_activation = NAN, min_target_z = 1e9;
};
static CbfRun run_cbf(double K, double alpha) {
  const Vec3 n{0, 0, 1};
  const double dt = 0.001;
  Vec3 x{0.3, 0.0, 0.10};
  CbfRun out;
  for (int k = 0; k < 3000; ++k) {
    const Vec3 hand{0.3, 0.0001 * k, 0.10 - 0.05 * k * dt};       // down 5 cm/s, drifting sideways
    const Vec3 u = mul(K, sub(hand, x));                          // eq. 7
    const CbfResult c = cbf_filter(n, x[2], u, alpha);            // h = height above z = 0
    if (c.removed > 0 && std::isnan(out.hand_z_at_activation)) out.hand_z_at_activation = hand[2];
    x = add(x, mul(dt, c.u_safe));
    out.min_target_z = std::min(out.min_target_z, x[2]);
  }
  return out;
}

static void test_cbf() {
  const Vec3 n{0, 0, 1};
  // closed form: safe command untouched; too fast toward the wall -> exactly -alpha h along n
  CbfResult c = cbf_filter(n, 0.10, {0.1, 0, -0.5}, 10.0);  // allowed -1.0 m/s, asked -0.5
  CHECK(c.removed == 0.0 && near3(c.u_safe, {0.1, 0, -0.5}), "safe command untouched");
  c = cbf_filter(n, 0.01, {0.1, 0, -0.5}, 10.0);            // allowed -0.1 m/s
  CHECK(near(c.u_safe[2], -0.1) && near(c.u_safe[0], 0.1) && near(c.removed, 0.4), "cut to -alpha h, sideways kept");
  c = cbf_filter(n, 0.0, {0, 0, 0.3}, 10.0);
  CHECK(c.removed == 0.0, "leaving the wall is free");

  // the CBF force can never act stiffer than the wall's hard cap, whatever K is set to live
  CHECK(near(cbf_damping_capped(40.0, 10.0), 40.0), "D kept when D x K is under the cap");
  CHECK(cbf_damping_capped(40.0, 30.0) * 30.0 <= kHardMaxStiffness_N_per_m + 1e-9, "D x K capped");

  // never crosses, whatever the ratio
  for (const double ratio : {0.5, 1.0, 3.0}) {
    const CbfRun r = run_cbf(10.0, 10.0 / ratio);
    CHECK(r.min_target_z >= -1e-12, "ratio %.1f: target crossed the wall (%g)", ratio, r.min_target_z);
  }
  // paper eq. 35: when the force starts depends on K/alpha
  const CbfRun before = run_cbf(10.0, 10.0 / 3.0), at = run_cbf(10.0, 10.0), after = run_cbf(10.0, 20.0);
  CHECK(before.hand_z_at_activation > 0.0, "K/alpha = 3: force before the hand reaches the wall (%g)",
        before.hand_z_at_activation);
  CHECK(std::fabs(at.hand_z_at_activation) < 0.002, "K/alpha = 1: force at the wall (%g)", at.hand_z_at_activation);
  CHECK(after.hand_z_at_activation < 0.0, "K/alpha = 0.5: force only past the wall (%g)", after.hand_z_at_activation);
  std::printf("CBF activation (hand height when the force starts): K/a=3 %+.1f mm, K/a=1 %+.1f mm, K/a=0.5 %+.1f mm\n",
              before.hand_z_at_activation * 1000, at.hand_z_at_activation * 1000, after.hand_z_at_activation * 1000);
}

// Cylinder barrier: distance to the (grown) cylinder, gradient = the way out.
static void test_cylinder_barrier() {
  const Cylinder c{0.2, 0.0, 0.04, 0.10};
  Barrier b = cylinder_barrier(c, {0.30, 0.0, 0.05}, 0.02);  // beside: 10 - 4 - 2 = 4 cm
  CHECK(near(b.h, 0.04) && near3(b.grad, {1, 0, 0}), "beside: h %g", b.h);
  b = cylinder_barrier(c, {0.2, 0.01, 0.15}, 0.02);          // above: 15 - 10 - 2 = 3 cm
  CHECK(near(b.h, 0.03) && near3(b.grad, {0, 0, 1}), "above: h %g", b.h);
  b = cylinder_barrier(c, {0.29, 0.0, 0.16}, 0.02);          // past the rim: 3 cm out, 4 cm up -> 5 cm
  CHECK(near(b.h, 0.05) && near(norm(b.grad), 1.0) && near3(b.grad, {0.6, 0, 0.8}), "rim: h %g", b.h);
  b = cylinder_barrier(c, {0.21, 0.0, 0.05}, 0.0);           // inside: nearest the side
  CHECK(b.h < 0 && near3(b.grad, {1, 0, 0}), "inside: h %g", b.h);
}

// The QP with one barrier IS the closed form; with several it is the closest command that obeys all.
static void test_cbf_qp() {
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  const Wall w{{0, 0, 0.015}, {0, 0, 1}};
  for (int i = 0; i < 200; ++i) {  // 1. one plane: same as cbf_filter
    const Vec3 u{U(rng), U(rng), U(rng)};
    const Vec3 p{0.2, 0.0, 0.015 + 0.05 * (U(rng) + 1)};
    const Barrier b = plane_barrier(w, p);
    const QpResult q = cbf_qp(&b, 1, u, 3.0);
    CHECK(near3(q.u_safe, cbf_filter(w.normal, b.h, u, 3.0).u_safe, 1e-9), "one rule = closed form");
  }
  const Cylinder c{0.2, 0.0, 0.04, 0.10};
  for (int i = 0; i < 200; ++i) {  // 2. wall + cylinder near the cylinder's foot: obeys both, and is the closest
    const Vec3 p{0.27 + 0.02 * U(rng), 0.02 * U(rng), 0.02 + 0.01 * (U(rng) + 1)};
    const Barrier b[2] = {plane_barrier(w, p), cylinder_barrier(c, p, 0.02)};
    const Vec3 u{-0.5 + 0.3 * U(rng), 0.3 * U(rng), -0.3 + 0.2 * U(rng)};  // into both
    const QpResult q = cbf_qp(b, 2, u, 3.0);
    if (!q.solved) continue;
    for (const Barrier& bb : b) CHECK(dot(bb.grad, q.u_safe) >= -3.0 * bb.h - 1e-9, "obeys every rule");
    const double cost = norm(sub(q.u_safe, u));
    for (int k = 0; k < 300; ++k) {  // no random safe command nearby is closer to u
      const Vec3 v = add(q.u_safe, mul(0.05, {U(rng), U(rng), U(rng)}));
      bool safe = true;
      for (const Barrier& bb : b) safe = safe && dot(bb.grad, v) >= -3.0 * bb.h;
      CHECK(!safe || norm(sub(v, u)) >= cost - 1e-9, "closest safe command");
    }
  }
}

// Closed loop: the tip chases a hand that goes straight through an obstacle (and is pushed toward the
// wall). The tip never enters either, and slides around the obstacle to the hand on the other side.
static void test_cbf_obstacle_sim() {
  const Wall w{{0, 0, 0.015}, {0, 0, 1}};
  const Cylinder c{0.2, 0.01, 0.04, 0.10};
  const double K = 10.0, alpha = 10.0 / 3.0, dt = 0.001, margin = 0.02;
  Vec3 x{0.05, 0.0, 0.04};
  double h_min = 1.0;
  for (int i = 0; i < 4000; ++i) {
    const Vec3 hand = i < 1000 ? Vec3{0.05 + 0.35 * i / 1000.0, 0.0, 0.0} : Vec3{0.40, 0.0, 0.0};  // also below the wall
    const Barrier b[2] = {plane_barrier(w, x), cylinder_barrier(c, x, margin)};
    h_min = std::min({h_min, b[0].h, b[1].h});
    x = add(x, mul(dt, cbf_qp(b, 2, mul(K, sub(hand, x)), alpha).u_safe));
  }
  CHECK(h_min > -1e-6, "never inside: min h %g mm", h_min * 1000);
  CHECK(x[0] > 0.39 && std::fabs(x[1]) < 0.01, "got around it: %g %g %g", x[0], x[1], x[2]);
  std::printf("CBF obstacle sim: closest approach %+.1f mm (margin %.0f mm), end at (%.3f, %.3f, %.3f)\n",
              h_min * 1000, margin * 1000, x[0], x[1], x[2]);
}

// The jaw case: gripper pointing down (wrist 10 cm above the tip), driven sideways past a tall tub at
// mid-height. Before, only the tip and wrist were kept out and the gripper's side hit the tub. Now no point of
// the gripper's line gets closer than its half-width + margin.
static void test_gripper_side_sim() {
  const Cylinder c{0.20, 0.0, 0.05, 0.18};
  const double radius = 0.03, margin = 0.02, K = 10.0, alpha = 10.0 / 3.0, dt = 0.001;
  const Vec3 down{0, 0, -0.10};  // wrist -> tip
  Vec3 W{0.20, -0.20, 0.15};      // tip at 5 cm, beside the tub
  double gap_min = 1.0;
  for (int i = 0; i < 4000; ++i) {
    const Vec3 hand = i < 1500 ? Vec3{0.20 + 0.02 * i / 1500.0, -0.20 + 0.40 * i / 1500.0, 0.15} : Vec3{0.22, 0.20, 0.15};
    const Barrier b = segment_cylinder_barrier(c, W, add(W, down), radius, margin);
    W = add(W, mul(dt, cbf_qp(&b, 1, mul(K, sub(hand, W)), alpha).u_safe));
    for (int k = 0; k <= 100; ++k) {  // true gap: every point of the gripper's surface to the tub
      const Vec3 P = add(W, mul(k / 100.0, down));
      gap_min = std::min(gap_min, std::hypot(P[0] - c.x, P[1] - c.y) - c.r - radius);
    }
  }
  CHECK(gap_min > margin - 0.001, "gripper side gap %g mm", gap_min * 1000);
  CHECK(W[1] > 0.19, "got past the tub: y %g", W[1]);
  std::printf("gripper side sim: closest gripper surface %.1f mm from the tub (margin %.0f)\n", gap_min * 1000,
              margin * 1000);
}

// Worst case at 1 kHz, whole arm: gripper body + elbow on the wall, 8 obstacles x 3 links = 26 barriers,
// all close and all pushing back (none can be skipped).
static void test_cbf_qp_time() {
  constexpr int m = 26;
  Barrier b[m];
  b[0] = {{0, 0, 1}, 0.001};
  for (int i = 1; i < m; ++i) {
    const double a = 0.37 * i;
    b[i] = {{std::cos(a) * 0.6, std::sin(a) * 0.6, 0.8}, 0.001 * i};
  }
  const auto t0 = std::chrono::steady_clock::now();
  const int n = 1000;
  double sink = 0;
  for (int k = 0; k < n; ++k) sink += cbf_qp(b, m, {0.3, -0.2, -1.0 - 1e-4 * k}, 3.0).u_safe[2];
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / n;
  CHECK(us < 400.0, "cbf_qp with %d barriers took %.0f us (budget 1000 per tick)", m, us);
  std::printf("cbf_qp worst case (%d barriers): %.0f us per call%s\n", m, us, sink == 42 ? "!" : "");
}

// Skipping rules that can't be active must not change the answer: no safe command near u* is closer to u.
static void test_cbf_qp_skip() {
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> U(-1, 1), H(0.0, 0.3);
  double worst = 0;
  for (int t = 0; t < 300; ++t) {
    Barrier b[10];
    for (auto& r : b) r = {{U(rng), U(rng), U(rng)}, H(rng)};
    const Vec3 u{2 * U(rng), 2 * U(rng), 2 * U(rng)};
    const QpResult q = cbf_qp(b, 10, u, 3.0);
    for (int k = 0; k < 200; ++k) {
      const Vec3 v{q.u_safe[0] + 0.05 * U(rng), q.u_safe[1] + 0.05 * U(rng), q.u_safe[2] + 0.05 * U(rng)};
      bool ok = true;
      for (const auto& r : b) ok = ok && dot(r.grad, v) >= -3.0 * r.h;
      if (ok) worst = std::max(worst, norm(sub(q.u_safe, u)) - norm(sub(v, u)));
    }
  }
  CHECK(worst < 1e-9, "skipping rules changed the answer: a safe command %.2e closer exists", worst);
}


// Fast stop: the hand sweeps a joint at full speed, then stops dead. The servo is modelled as what a wobble
// means: an underdamped position loop (rings at ~5 Hz, damping ratio 0.3). Old limiter: speed only, so the
// command stops in one tick and kicks the servo into ringing. New: the command brakes at 12 rad/s^2, a gentler
// kick: less overshoot. The rest of the wobble is the servo's own damping (its D gain).
static void test_braking_limiter() {
  const double dt = 0.001, v_max = 2.0, a_cmd = 12.0, goal_end = 0.6;
  const double wn = 2 * 3.14159 * 5.0, zeta = 0.3;
  auto run = [&](bool braking, double& worst_v, double& worst_a) {
    double q = 0, v = 0, th = 0, w = 0, top = 0, v_prev = 0;
    worst_v = worst_a = 0;
    for (int i = 0; i < 4000; ++i) {
      const double goal = std::min(goal_end, 4.0 * i * dt);  // hand faster than the arm, then stops dead
      if (braking) {
        accel_limited_step(q, v, goal, v_max, a_cmd, dt);
      } else {
        const double q0 = q;
        q += clamp(goal - q, -v_max * dt, v_max * dt);
        v = (q - q0) / dt;
      }
      worst_v = std::max(worst_v, std::fabs(v));
      worst_a = std::max(worst_a, std::fabs(v - v_prev) / dt);
      v_prev = v;
      w += (wn * wn * (q - th) - 2 * zeta * wn * w) * dt;  // the servo
      th += w * dt;
      top = std::max(top, th);
    }
    CHECK(std::fabs(q - goal_end) < 1e-4, "command settles on the goal: %g", q);
    return top - goal_end;
  };
  double v1, a1, v2, a2;
  const double old_past = run(false, v1, a1), new_past = run(true, v2, a2);
  CHECK(v2 <= v_max + 1e-9 && a2 <= a_cmd + 1e-6, "limits: %g rad/s, %g rad/s^2", v2, a2);
  CHECK(new_past < 0.5 * old_past, "servo overshoot old %g, new %g rad", old_past, new_past);
  std::printf("fast stop (5 Hz servo): overshoot %.1f deg with the old limiter, %.1f deg with braking\n",
              old_past * 57.3, new_past * 57.3);
}

// Contact transient: starts at zero (no kick), scales with impact speed, stays under its caps, dies out,
// and a second hit inside the lockout is ignored (no chaining into a buzz).
static void test_transient() {
  const Vec3 up{0, 0, 1};
  const double gain = 8.0, cap = 1.2, f = 120.0, decay = 0.015, lockout = 0.15, dt = 0.001;
  Transient tr;
  CHECK(!transient_hit(tr, up, 0.0, gain, cap, lockout), "no hit without speed");
  CHECK(!transient_hit(tr, up, std::nan(""), gain, cap, lockout), "NaN speed ignored");
  CHECK(transient_hit(tr, up, 0.1, gain, cap, lockout), "0.1 m/s hit starts one");
  CHECK(near(tr.amp, 0.8), "amp = gain x speed: %g", tr.amp);
  double first = norm(transient_force(tr, f, decay, dt)), peak = 0, late = 0;
  for (int i = 1; i < 200; ++i) {
    const Vec3 F = transient_force(tr, f, decay, dt);
    peak = std::max(peak, norm(F));
    if (i * dt > 5 * decay) late = std::max(late, norm(F));
    if (i == 50) CHECK(!transient_hit(tr, up, 1.0, gain, cap, lockout), "second hit inside the lockout ignored");
  }
  CHECK(first < 1e-9, "starts at zero: %g N", first);
  CHECK(peak > 0.3 && peak <= 0.8 + 1e-9, "peak %g N", peak);
  CHECK(late == 0.0, "gone after 5 decays: %g N", late);
  CHECK(transient_hit(tr, up, 5.0, gain, cap, lockout) && near(tr.amp, cap), "fast hit capped: %g", tr.amp);
  CHECK(transient_hit(tr = Transient{}, up, 5.0, gain, 9.0, lockout) && tr.amp <= kHardMaxTransient_N,
        "hard cap %g", tr.amp);
}

int main() {
  test_workspace_map();
  test_twist();
  test_wall();
  test_safe_force();
  test_cbf();
  test_cylinder_barrier();
  test_cbf_qp();
  test_cbf_obstacle_sim();
  test_gripper_side_sim();
  test_cbf_qp_time();
  test_cbf_qp_skip();
  test_braking_limiter();
  test_transient();
  std::printf(failures ? "%d FAILURE(S)\n" : "all haptic_math tests passed\n", failures);
  return failures ? 1 : 0;
}
