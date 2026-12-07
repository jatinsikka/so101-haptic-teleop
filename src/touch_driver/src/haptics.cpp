// Touch via CHAI3D: haptic loop + window. Structure from CHAI3D examples/GLFW/01-mydevice.
//
// Each 1 kHz tick: read_touch -> read_ros -> deadman -> update_target -> compute_force -> output
// -> publish_state. Virtual fixture after Bloom et al., IEEE ToH 2026, key [c]:
//   OFF (no fixture) | IMPEDANCE (spring on the hand past the wall) | CBF (filter stops the arm before
//   the wall; force = D x speed removed). Plus the tracking force ("rubber band") in every mode.
//
// CHAI3D's Phantom driver does NOT clamp forces, check errors, or report calibration
// (and getPosition() returns false on success). All safety is here + haptic_math.hpp:
//   1. enable_force=false -> zero force only
//   2. deadman: button 1 held, fresh press only
//   3. engage ramp
//   4. follower watchdog
//   5. safe_force: NaN -> fault, clamp, slew
//   6. fault latch until /touch/clear_fault
//   7. shutdown: zero force, stop loop, then close device
// Pacing: setForce...() waits for the device's 1 kHz servo tick; no sleep needed.
#include "touch_driver/haptics.hpp"
#include "touch_driver/arm_barriers.hpp"

#include <cstdio>
#include <sstream>

#include "chai3d.h"
#include <GLFW/glfw3.h>

namespace touch {

using namespace chai3d;

namespace {
cVector3d cv(const Vec3& v) { return cVector3d(v[0], v[1], v[2]); }
Vec3 vv(const cVector3d& v) { return {v.x(), v.y(), v.z()}; }
const cVector3d kZero(0, 0, 0);

// One tick's reading of the Touch (touch frame).
struct Reading {
  Vec3 p{}, v{};        // position, velocity
  Vec3 axis{}, side{};  // stylus axis, a vector perpendicular to it (for twist)
  bool button1 = false;
  bool button2 = false;  // gripper stand-in
  bool ok = true;       // all finite
};

// The SO-101 drawn from its URDF meshes. One cMultiMesh per <visual>, posed every frame.
struct MeshArm {
  const RobotModel* model = nullptr;
  std::vector<cMultiMesh*> parts;  // nullptr where a mesh failed to load

  // color: nullptr = URDF colors. alpha < 1 = see-through. Returns meshes loaded.
  int create(cWorld* world, const RobotModel& m, const std::string& dir, const float* color, float alpha) {
    model = &m;
    int loaded = 0;
    for (const MeshPart& p : m.parts) {
      auto* mm = new cMultiMesh();
      if (!mm->loadFromFile(dir + "/" + p.file)) {
        delete mm;
        parts.push_back(nullptr);
        continue;
      }
      cMaterial mat;
      if (color) mat.setColorf(color[0], color[1], color[2]);
      else mat.setColorf(p.rgba[0], p.rgba[1], p.rgba[2]);
      mm->setUseVertexColors(false, true);
      mm->setMaterial(mat, true);
      if (alpha < 1.0f) {
        mm->setUseTransparency(true, true);
        mm->setTransparencyLevel(alpha, false, false, true);
      }
      world->addChild(mm);
      parts.push_back(mm);
      ++loaded;
    }
    return loaded;
  }
  void update(const Arm5& q, bool show) {
    const std::vector<Pose3> T = link_poses(*model, q, 0.0);  // gripper closed (Hapkit drives it)
    for (size_t i = 0; i < parts.size(); ++i) {
      if (!parts[i]) continue;
      const Pose3 W = compose(T[model->parts[i].link], model->parts[i].origin);
      parts[i]->setLocalPos(cv(W.p));
      parts[i]->setLocalRot(cMatrix3d(W.R[0], W.R[1], W.R[2], W.R[3], W.R[4], W.R[5], W.R[6], W.R[7], W.R[8]));
      parts[i]->setShowEnabled(show);
    }
  }
};

// Stick-figure arm (fallback if the meshes can't be loaded): base, shoulder, elbow, wrist, tool.
struct StickArm {
  cShapeLine* seg[4]{};
  cShapeSphere* joint[4]{};
  void create(cWorld* world, float r, float g, float b, double width) {
    for (auto& s : seg) {
      s = new cShapeLine(kZero, kZero);
      s->setLineWidth(width);
      s->m_colorPointA.set(r, g, b);
      s->m_colorPointB.set(r, g, b);
      world->addChild(s);
    }
    for (auto& j : joint) {
      j = new cShapeSphere(0.006);
      j->m_material->setColorf(r, g, b);
      world->addChild(j);
    }
  }
  void update(const PlanarArm& arm, const Arm5& q, bool show) {
    const ArmPose p = forward(arm, q);
    const Vec3 pts[5] = {{arm.pan_x, arm.pan_y, 0.0}, p.S, p.E, p.W, p.T};
    for (int i = 0; i < 4; ++i) {
      seg[i]->m_pointA = cv(pts[i]);
      seg[i]->m_pointB = cv(pts[i + 1]);
      joint[i]->setLocalPos(cv(pts[i + 1]));
      seg[i]->setShowEnabled(show);
      joint[i]->setShowEnabled(show);
    }
  }
};
}  // namespace

struct HapticApp::Impl {
  Shared& shared;
  const Config cfg;
  const PlanarArm arm;
  const RobotModel model;

  cHapticDeviceHandler* handler = nullptr;
  cGenericHapticDevicePtr device;
  bool device_open = false;
  cThread* thread = nullptr;
  std::atomic<bool> running{false}, finished{true};

  // ---- haptic loop state (haptic thread only)
  struct Loop {
    FromRos in;                // last copy from ROS
    bool follower_live = false;
    bool engaged = false;
    bool need_release = true;  // button already down at startup doesn't count
    bool fault = false;
    Fault reason = Fault::kNone;
    double ramp = 0;
    WorkspaceMap map;          // anchors set on engage
    double pitch0 = 0, phi0 = 0, roll0 = 0;
    double phi_cmd = 0;        // tool pitch the arm gets: the stylus tilt, through the barriers (CBF on)
    Vec3 side0{1, 0, 0};
    double twist = 0, twist_prev = 0;
    Arm5 q_target{};           // rate-limited (what the arm is told)
    Arm5 qd_target{};          // its joint speeds [rad/s] (the limiter brakes with them)
    // wrist points (arm frame): hand = where the stylus says; cmd = commanded point that chases the
    // hand (eq. 7); proxy = cmd after the floor; ik = what the IK reaches; reached = q_target's
    Vec3 p_hand{}, p_cmd{}, p_proxy{}, p_ik{}, p_reached{};
    Vec3 p_tool{};             // tool tip of q_target
    Vec3 v_filt{};             // low-passed stylus velocity (for damping)
    double hand_depth = 0;     // how far the hand's tip is past the wall [m, arm side] (impedance force)
    double cbf_removed = 0;    // speed the CBF filter removed [m/s, arm side] = |cbf_delta|
    Vec3 cbf_delta{};          // u* - u, arm side (CBF force, eq. 23)
    int n_obstacles = 0, n_active = 0;
    double obstacle_h = -1;    // arm's distance to the nearest obstacle (margin included), -1 = none
    const char* obstacle_link = "";  // which part of the arm is nearest
    bool filter_on = false, at_floor = false, clamped = false;
    double f_wall = 0, f_cbf = 0, f_track = 0;  // force components [N], for the window
    Vec3 F_prev{};
    Transient transient;       // contact "click" when the hand hits a barrier
    double gripper = 1e9;      // gripper command [rad], ramps toward open/closed (1e9 = not set yet)
    bool grip_closed = true, button2_prev = false;  // first press opens
    double prev_hand_depth = 0, prev_obstacle_h = -1;
    double rate_hz = 0;
    std::uint64_t ticks = 0;
  } L;

  // ---- graphics
  GLFWwindow* window = nullptr;
  int fb_w = 0, fb_h = 0;
  cWorld* world = nullptr;
  cCamera* camera = nullptr;
  cViewport* viewport = nullptr;
  MeshArm ghost_mesh, follower_mesh;
  StickArm ghost, follower;
  bool use_meshes = false;
  cShapeSphere *hand = nullptr, *tool = nullptr;
  cShapeLine *spring = nullptr, *force_arrow = nullptr;
  cMesh* wall_mesh = nullptr;
  cShapeCylinder* obstacle_shapes[kMaxObstacles] = {};  // camera obstacles (orange)
  cShapeCylinder* margin_shapes[kMaxObstacles] = {};    // + the safety margin (faint)
  cLabel *status = nullptr, *info = nullptr, *help = nullptr, *banner = nullptr;
  cLabel* temp_labels[6] = {};        // servo temperatures, a column on the right
  cLabel* temp_header = nullptr;       // "servos OK, max 41 C" above them
  cLabel* toast = nullptr;             // big message for ~2 s after [c] or [1]-[5]
  cFontPtr big_font;
  Clock::time_point toast_until{};
  cFontPtr font;
  cFrequencyCounter graphics_rate;
  bool engaged_now = false;  // keys only act when not engaged

  Impl(Shared& s, const Config& c, const PlanarArm& a, const RobotModel& m) : shared(s), cfg(c), arm(a), model(m) {}

  // ================================================================ haptic loop
  static void trampoline(void* self) {
    auto* m = static_cast<Impl*>(self);
    m->cfg.viewer ? m->viewer_loop() : m->haptic_loop();
  }

  // Viewer mode (no Touch): every 5 ms, the leader arm's pose becomes the ghost; the real arm, wall,
  // obstacles and temps are drawn as usual. No forces, nothing published to the arm.
  void viewer_loop() {
    finished = false;
    L.q_target = cfg.home;
    const Reading still{};  // no stylus
    while (running) {
      const Clock::time_point now = Clock::now();
      read_ros(now, false);
      const bool leader_live = std::chrono::duration<double>(now - L.in.leader_stamp).count() < 0.5;
      if (leader_live) L.q_target = L.in.q_leader;
      const ArmPose ap = forward(arm, L.q_target);
      L.p_hand = L.p_reached = ap.W;
      L.p_tool = ap.T;
      const ArmGeometry geom{cfg.gripper_radius, cfg.forearm_radius, cfg.upper_arm_radius, cfg.obstacle_margin,
                             cfg.whole_arm};
      Barrier b[2 + 3 * kMaxObstacles];
      Nearest closest;  // how close the LEADER's pose is to the obstacles (the real arm is held back by the CBF)
      arm_barriers(arm_motion(arm, L.q_target), cfg.wall, L.in.obstacles.data(), L.n_obstacles, geom, b, &closest);
      L.obstacle_h = closest.h;
      L.obstacle_link = closest.link;
      L.engaged = leader_live;  // "driving" in the window
      L.rate_hz = 200;
      ++L.ticks;
      publish_state({0, 0, 0}, still);
      cSleepMs(5);
    }
    finished = true;
  }

  void haptic_loop() {
    finished = false;
    L.map = cfg.map;
    L.q_target = cfg.home;
    L.p_hand = L.p_cmd = L.p_proxy = L.p_reached = forward(arm, L.q_target).W;
    Clock::time_point t_prev = Clock::now(), t_rate = t_prev;
    std::uint64_t ticks_at_rate = 0;

    while (running) {
      const Clock::time_point now = Clock::now();
      const double dt = std::chrono::duration<double>(now - t_prev).count();
      t_prev = now;

      const Reading r = read_touch();       // 1
      read_ros(now, r.button1);             // 2
      deadman(r);                           // 3
      update_target(r, dt);                 // 4
      update_gripper(r, dt);
      const Vec3 F = compute_force(r, dt);  // 5
      const Vec3 F_out = output(F, dt);     // 6
      publish_state(F_out, r);              // 7

      ++L.ticks;
      const double since = std::chrono::duration<double>(now - t_rate).count();
      if (since >= 0.5) {
        L.rate_hz = (L.ticks - ticks_at_rate) / since;
        ticks_at_rate = L.ticks;
        t_rate = now;
      }
    }
    // shutdown: zero force for 10 ticks before the device is closed
    for (int i = 0; i < 10; ++i) device->setForceAndTorqueAndGripperForce(kZero, kZero, 0.0);
    finished = true;
  }

  // 1. read the Touch. Bad values latch a fault.
  Reading read_touch() {
    cVector3d pos, vel;
    cMatrix3d rot;
    unsigned buttons = 0;
    device->getPosition(pos);
    device->getRotation(rot);
    device->getLinearVelocity(vel);
    device->getUserSwitches(buttons);
    const cVector3d cols[3] = {rot.getCol0(), rot.getCol1(), rot.getCol2()};
    Reading r;
    r.p = vv(pos);
    r.v = vv(vel);
    r.axis = vv(cols[cfg.stylus_axis % 3]);
    r.side = vv(cols[(cfg.stylus_axis + 1) % 3]);
    r.button1 = (buttons & 0x1) != 0;
    r.button2 = (buttons & 0x2) != 0;
    r.ok = finite(r.p) && finite(r.v) && finite(r.axis) && finite(r.side);
    if (!r.ok) latch(Fault::kBadReading);
    return r;
  }

  // 2. ROS input (try_lock: never wait), watchdog, fault clear.
  void read_ros(Clock::time_point now, bool button1) {
    if (shared.from_ros_mtx.try_lock()) {
      L.in = shared.from_ros;
      shared.from_ros.clear_fault = false;
      shared.from_ros_mtx.unlock();
    }
    L.follower_live = L.in.have_follower && std::chrono::duration<double>(now - L.in.stamp).count() < cfg.watchdog_s;
    // obstacles: the last ones the camera sent (they're static, so an old list is still the best guess)
    L.n_obstacles = shared.obstacles_on ? std::min(L.in.n_obstacles, kMaxObstacles) : 0;
    if (L.in.clear_fault) {
      if (L.fault && !button1) {  // a still-bad reading re-latches next tick
        L.fault = false;
        L.reason = Fault::kNone;
        L.need_release = true;
      }
      L.in.clear_fault = false;
    }
  }

  // 3. deadman + clutch. On a fresh press: anchor stylus pose to the real arm pose.
  void deadman(const Reading& r) {
    if (L.fault || !r.button1) {
      if (!r.button1) L.need_release = false;
      L.engaged = false;
    } else if (!L.engaged && !L.need_release) {
      L.engaged = true;
      L.ramp = 0.0;
      if (L.follower_live)  // anchor at the real arm -> no jump
        for (int i = 0; i < 5; ++i) L.q_target[i] = clamp(L.in.q_follower[i], arm.lo[i], arm.hi[i]);
      L.qd_target = {};
      const ArmPose ap = forward(arm, L.q_target);
      L.map.touch_anchor = r.p;
      L.map.arm_anchor = ap.W;  // the hand drives the wrist point
      L.pitch0 = stylus_pitch(r.axis);
      L.phi0 = ap.phi;
      L.phi_cmd = ap.phi;
      L.roll0 = L.q_target[4];
      L.side0 = r.side;
      L.twist = L.twist_prev = 0.0;
    }
  }

  // 4. arm target, the paper's Fig. 4 (with our analytic IK in place of its IK QP):
  //    hand -> tracking u = K (hand - cmd) -> [CBF filter] -> integrate -> floor -> IK -> rate limit.
  //    Not engaged: ghost sits on the real arm.
  void update_target(const Reading& r, double dt) {
    L.hand_depth = L.cbf_removed = 0.0;
    L.cbf_delta = {0, 0, 0};
    L.n_active = 0;
    L.filter_on = L.at_floor = L.clamped = false;
    if (!L.engaged) {
      if (L.follower_live) L.q_target = L.in.q_follower;
      L.qd_target = {};
      const ArmPose ap = forward(arm, L.q_target);
      L.p_hand = L.p_cmd = L.p_proxy = L.p_reached = L.p_ik = ap.W;
      L.p_tool = ap.T;
      return;
    }
    const double tw = twist_about(r.axis, L.side0, r.side);
    L.twist += wrap_angle(tw - L.twist_prev);  // unwrap
    L.twist_prev = tw;
    const double phi_des = L.phi0 + cfg.pitch_gain * (stylus_pitch(r.axis) - L.pitch0);
    const double roll = L.roll0 + cfg.roll_gain * L.twist;

    const FixtureMode mode = static_cast<FixtureMode>(shared.mode.load());
    L.filter_on = mode == FixtureMode::kCbf || shared.filter_always;
    // The filter below steers the wrist point; tilting swings the gripper about it, so the tilt goes
    // through the barriers too (roll can't: the gripper is a cylinder about its own axis).
    L.phi_cmd = L.filter_on ? safe_tilt(phi_des, roll) : phi_des;
    const double phi = L.phi_cmd;
    const Vec3& n = cfg.wall.normal;
    const ArmPose now = forward(arm, L.q_target);
    const Vec3 to_tip = sub(now.T, now.W);  // we steer the wrist point; the wall acts on the TIP
    L.p_hand = touch_to_arm(L.map, r.p);    // desired wrist point

    // a. tracking (eq. 7): the commanded point chases the hand
    Vec3 u = mul(shared.cbf_gain.load(), sub(L.p_hand, L.p_cmd));

    // b. CBF safety filter: in CBF mode, or in every mode with [f]. Barriers on the commanded arm
    //    (arm_barriers.hpp): the wall on the gripper body + elbow (eq. 16), each camera obstacle on the
    //    gripper, forearm and upper arm. u* = the closest command that obeys all of them (QP, eq. 22).
    const ArmMotion am = arm_motion(arm, inverse(arm, L.p_cmd, phi, roll, L.q_target).q);
    const ArmGeometry geom{cfg.gripper_radius, cfg.forearm_radius, cfg.upper_arm_radius, cfg.obstacle_margin,
                           cfg.whole_arm};
    Barrier b[2 + 3 * kMaxObstacles];
    Nearest closest;
    const int m = arm_barriers(am, cfg.wall, L.in.obstacles.data(), L.n_obstacles, geom, b, &closest);
    L.obstacle_h = closest.h;
    L.obstacle_link = closest.link;
    if (L.filter_on) {
      const QpResult q = cbf_qp(b, m, u, shared.cbf_alpha.load());
      L.cbf_delta = q.delta;  // -> CBF force (eq. 23), step 5
      L.cbf_removed = norm(q.delta);
      L.n_active = q.active;
      u = q.u_safe;
    }
    L.p_cmd = add(L.p_cmd, mul(clamp(dt, 0.0, 0.002), u));

    // c. impedance wall (eq. 10): how far the HAND's tip is past the wall. Force only (step 5).
    L.hand_depth = std::max(0.0, dot(sub(cfg.wall.point, add(L.p_hand, to_tip)), n));

    // d. floor backstop, every mode: the commanded tip never goes below the table (floor_below
    //    under the wall). Not part of the paper: it only protects the gripper in OFF/IMPEDANCE.
    Wall floor = cfg.wall;
    floor.point = sub(cfg.wall.point, mul(cfg.floor_below, n));
    L.p_proxy = L.p_cmd;
    IkResult ik = inverse(arm, L.p_proxy, phi, roll, L.q_target);
    const WallProxy wp = wall_proxy(floor, forward(arm, ik.q).T);
    if (wp.depth > 0.0) {
      L.at_floor = true;
      L.p_proxy = L.p_cmd = add(L.p_cmd, mul(wp.depth, n));  // also move cmd: no wind-up below the floor
      ik = inverse(arm, L.p_proxy, phi, roll, L.q_target);
    }
    L.clamped = ik.clamped;
    L.p_ik = ik.reached;

    // joint limiter: at most max_joint_speed, and never asks a joint to stop faster than its servo can brake
    // (max_joint_accel < the servo's accel), so a fast stop or a barrier doesn't overshoot and swing back
    for (int i = 0; i < 5; ++i)
      accel_limited_step(L.q_target[i], L.qd_target[i], ik.q[i], shared.max_joint_speed, shared.max_joint_accel,
                         clamp(dt, 0.0, 0.002));
    const ArmPose ap = forward(arm, L.q_target);
    L.p_reached = ap.W;
    L.p_tool = ap.T;
  }

  // Gripper distances the tool pitch can change (wrist fixed): vs the wall and vs each obstacle. Raw, so < 0
  // inside a margin (arm_barriers clamps those to 0).
  int tilt_h(double phi, double roll, double* h) const {
    const ArmPose a = forward(arm, inverse(arm, L.p_cmd, phi, roll, L.q_target).q);
    int m = 0;
    h[m++] = cfg.whole_arm ? gripper_wall_barrier(cfg.wall, a.W, a.T, cfg.gripper_radius).h
                           : plane_barrier(cfg.wall, a.T).h;
    const Mat3 I = identity3();
    for (int i = 0; i < L.n_obstacles; ++i)
      h[m++] = link_cylinder_barrier(L.in.obstacles[i], a.W, a.T, I, I, cfg.gripper_radius + cfg.obstacle_margin).h;
    return m;
  }

  // Tilt follows the stylus freely; it only stops where the gripper would enter a margin (or go deeper if
  // already inside). No CBF slow-down here: the Touch can't push back on tilt, so easing off would just
  // feel like a sticky wrist. The margin is the buffer. Too far -> the largest safe fraction (6 halvings).
  double safe_tilt(double phi_des, double roll) const {
    double h0[1 + kMaxObstacles], h1[1 + kMaxObstacles];
    const int m = tilt_h(L.phi_cmd, roll, h0);
    auto ok = [&](double phi) {
      tilt_h(phi, roll, h1);
      for (int i = 0; i < m; ++i)
        if (h1[i] < std::min(h0[i], 0.0) - 1e-6) return false;
      return true;
    };
    const double step = phi_des - L.phi_cmd;
    if (ok(phi_des)) return phi_des;
    double lo = 0.0, hi = 1.0;
    for (int it = 0; it < 6; ++it) {
      const double mid = 0.5 * (lo + hi);
      (ok(L.phi_cmd + mid * step) ? lo : hi) = mid;
    }
    return L.phi_cmd + lo * step;
  }

  // Gripper stand-in: each press of button 2 toggles open/closed; the command ramps there smoothly.
  // teleop only passes it to the arm while button 1 is held, like the rest of the arm.
  void update_gripper(const Reading& r, double dt) {
    if (r.button2 && !L.button2_prev) L.grip_closed = !L.grip_closed;
    L.button2_prev = r.button2;
    const double goal = L.grip_closed ? cfg.gripper_closed : cfg.gripper_open;
    if (L.gripper > 100) {  // untouched: send nothing, the gripper stays where it is (like before)
      if (!L.button2_prev) return;
      L.gripper = cfg.gripper_closed;  // rest pose is about closed
    }
    const double step = cfg.gripper_speed * clamp(dt, 0.0, 0.002);
    L.gripper += clamp(goal - L.gripper, -step, step);
  }

  // 5. desired force (touch frame, stiffness as felt at the stylus), before the safety filter.
  Vec3 compute_force(const Reading& r, double dt) {
    const double dtc = clamp(dt, 1e-4, 0.002);
    // velocity estimate is noisy; noise x damping = "sandpaper". Low-pass it first.
    L.v_filt = add(L.v_filt, mul(lowpass_alpha(cfg.velocity_lpf_hz, dtc), sub(r.v, L.v_filt)));
    if (!L.engaged) {
      L.transient = Transient{};
      return {0, 0, 0};
    }
    const Vec3& v = L.v_filt;
    const Vec3 n = arm_dir_to_touch(L.map, cfg.wall.normal);  // wall normal, touch frame
    const FixtureMode mode = static_cast<FixtureMode>(shared.mode.load());

    // contact transient trigger (IMPEDANCE / CBF): the hand's tip crosses into the wall, or the arm gets
    // stopped by an obstacle (CBF). Impact speed: the hand into the wall / the speed the filter blocks.
    if (cfg.transient_enabled && shared.transients_on && mode != FixtureMode::kOff) {
      if (L.hand_depth > 0.0 && L.prev_hand_depth <= 0.0)
        transient_hit(L.transient, n, -dot(v, n), cfg.transient_gain, cfg.transient_max_N, cfg.transient_lockout_s);
      const bool held = L.obstacle_h >= 0 && L.obstacle_h < 0.002;
      const bool was_held = L.prev_obstacle_h >= 0 && L.prev_obstacle_h < 0.002;
      if (mode == FixtureMode::kCbf && held && !was_held && L.cbf_removed > 1e-9)
        transient_hit(L.transient, arm_dir_to_touch(L.map, mul(1.0 / L.cbf_removed, L.cbf_delta)),
                      L.cbf_removed / L.map.scale, cfg.transient_gain, cfg.transient_max_N, cfg.transient_lockout_s);
    }
    L.prev_hand_depth = L.hand_depth;
    L.prev_obstacle_h = L.obstacle_h;
    L.f_wall = L.f_cbf = L.f_track = 0.0;
    Vec3 F = mul(-cfg.free_damping, v);  // light damping everywhere

    // impedance wall (eq. 9, IMPEDANCE mode): spring-damper on how far the hand is past the wall.
    // Felt only after the hand crosses it; the arm itself is not stopped.
    if (mode == FixtureMode::kImpedance && L.hand_depth > 0.0) {
      L.f_wall = wall_force_mag(cfg.wall.stiffness, cfg.wall.damping, L.hand_depth / L.map.scale, dot(v, n));
      F = add(F, mul(L.f_wall, n));
    }

    // CBF force (eq. 23, CBF mode): D x (u* - u), in the direction the filter pushed (wall or obstacle).
    // Felt as damping when you come in too fast, and as the wall once you push past it.
    // Arm speed / scale = the same speed at the stylus. + wall damping, never pulls.
    if (mode == FixtureMode::kCbf && L.cbf_removed > 1e-9) {
      const double D = cbf_damping_capped(cfg.cbf_damping, shared.cbf_gain.load());
      const Vec3 dir = arm_dir_to_touch(L.map, mul(1.0 / L.cbf_removed, L.cbf_delta));  // where the filter pushed
      L.f_cbf = wall_force_mag(D, cfg.wall.damping, L.cbf_removed / L.map.scale, dot(v, dir));
      F = add(F, mul(L.f_cbf, dir));
    }

    // tracking force (eq. 8, all modes, [h]): rubber band from the hand to the robot, so you feel
    // where the arm is and how far behind it lags. Robot = the real arm if heard, else the command.
    if (shared.tracking_on) {
      const Vec3 robot = L.follower_live ? forward(arm, L.in.q_follower).W : L.p_reached;
      const Vec3 Ft = mul(cfg.tracking_stiffness, arm_delta_to_touch(L.map, sub(robot, L.p_hand)));
      L.f_track = norm(Ft);
      F = add(F, Ft);
    }

    // reach / joint limits: only where the IK itself can't go (not the rate-limit lag, which steps every tick)
    if (cfg.reach_enabled)
      F = add(F, mul(cfg.reach_stiffness, arm_delta_to_touch(L.map, sub(L.p_ik, L.p_proxy))));

    L.ramp = std::min(1.0, L.ramp + dt / cfg.engage_ramp_s);  // engage ramp
    return mul(L.ramp, F);
  }

  // 6. safety filter -> device. Dropping to zero is not slew-limited (can't kick).
  Vec3 output(const Vec3& F, double dt) {
    Vec3 out{0, 0, 0};
    if (cfg.enable_force && L.engaged && !L.fault && !safe_force(F, L.F_prev, cfg.max_force_N, cfg.slew_N_per_s, dt, out))
      latch(Fault::kBadForce);  // out is zero
    L.F_prev = out;  // the slew limit tracks the smooth force only
    // contact transient on top (not slew-limited: that would smooth it away), then the same |F| cap
    const Vec3 click = transient_force(L.transient, cfg.transient_freq_hz, cfg.transient_decay_ms / 1000.0, dt);
    if (cfg.enable_force && L.engaged && !L.fault && finite(click)) {
      out = add(out, click);
      const double mx = clamp(cfg.max_force_N, 0.0, kHardMaxForce_N), m = norm(out);
      if (m > mx) out = mul(mx / m, out);
    }
    device->setForceAndTorqueAndGripperForce(cv(out), kZero, 0.0);  // blocks until servo tick
    return out;
  }

  // 7. snapshot for ROS + graphics (try_lock: never wait).
  void publish_state(const Vec3& F_out, const Reading& r) {
    if (!shared.state_mtx.try_lock()) return;
    HapticState& s = shared.state;
    s.ticks = L.ticks;
    s.rate_hz = L.rate_hz;
    s.engaged = L.engaged;
    s.fault = L.fault;
    s.fault_reason = L.reason;
    s.follower_live = L.follower_live;
    s.clamped = L.clamped;
    s.mode = static_cast<FixtureMode>(shared.mode.load());
    s.filter_on = L.filter_on;
    s.tracking_on = shared.tracking_on;
    s.hand_in_wall = L.hand_depth > 0.0;
    s.at_floor = L.at_floor;
    s.cbf_removed = L.cbf_removed;
    s.obstacles = L.in.obstacles;
    s.temps = L.in.temps;
    s.temps_age = L.in.temps_stamp == Clock::time_point{} ? -1.0
        : std::chrono::duration<double>(Clock::now() - L.in.temps_stamp).count();
    s.n_obstacles = L.n_obstacles;
    s.n_active = L.n_active;
    s.obstacle_h = L.obstacle_h;
    s.obstacle_link = L.obstacle_link;
    s.obstacles_age = L.in.obstacles_stamp == Clock::time_point{} ? -1.0
        : std::chrono::duration<double>(Clock::now() - L.in.obstacles_stamp).count();
    s.cbf_gain = shared.cbf_gain.load();
    s.cbf_alpha = shared.cbf_alpha.load();
    s.f_wall = L.f_wall;
    s.f_cbf = L.f_cbf;
    s.f_track = L.f_track;
    s.force = F_out;
    s.pitch = stylus_pitch(r.axis);
    s.twist = L.twist;
    s.q_target = L.q_target;
    s.q_follower = L.in.q_follower;
    s.p_hand = L.p_hand;
    s.p_reached = L.p_reached;
    s.p_tool = L.p_tool;
    s.gripper_used = L.gripper < 100;
    s.gripper = s.gripper_used ? L.gripper : 0.0;
    s.gripper_closing = L.grip_closed;
    shared.state_mtx.unlock();
  }

  void latch(Fault f) {
    L.fault = true;
    L.reason = f;
    L.engaged = false;
  }

  // ================================================================ graphics
  void build_scene() {
    world = new cWorld();
    world->m_backgroundColor.set(0.12f, 0.13f, 0.15f);
    camera = new cCamera(world);
    world->addChild(camera);
    // from the operator's seat: behind the base, looking the way the arm faces
    camera->set(cVector3d(-0.45, 0.0, 0.40), cVector3d(0.20, 0.0, 0.10), cVector3d(0, 0, 1));
    camera->setClippingPlanes(0.01, 10.0);
    auto* light = new cDirectionalLight(world);
    world->addChild(light);
    light->setEnabled(true);
    light->setDir(-1.0, 0.5, -1.0);

    auto* table = new cMesh();  // z = 0
    cCreatePlane(table, 0.9, 0.9, cVector3d(0.2, 0, -0.001));
    table->m_material->setColorf(0.30f, 0.30f, 0.32f);
    table->setUseCulling(false);
    world->addChild(table);

    // wall: translucent square, +z along the normal
    const Vec3 n = cfg.wall.normal;
    Vec3 u = cross(std::fabs(n[2]) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0}, n);
    u = mul(1.0 / norm(u), u);
    cMatrix3d R;
    R.setCol(cv(u), cv(cross(n, u)), cv(n));
    wall_mesh = new cMesh();
    cCreatePlane(wall_mesh, 0.5, 0.5, cv(cfg.wall.point), R);
    wall_mesh->m_material->setColorf(0.9f, 0.3f, 0.3f);
    wall_mesh->setUseCulling(false);
    wall_mesh->setUseTransparency(true);
    wall_mesh->setTransparencyLevel(0.35f);
    world->addChild(wall_mesh);

    // camera obstacles: the object (orange) and the barrier around it (object + margin, faint)
    for (int i = 0; i < kMaxObstacles; ++i) {
      obstacle_shapes[i] = new cShapeCylinder(0.05, 0.05, 0.1);
      margin_shapes[i] = new cShapeCylinder(0.07, 0.07, 0.12);
      for (cShapeCylinder* c : {obstacle_shapes[i], margin_shapes[i]}) {
        c->setUseTransparency(true);
        c->setShowEnabled(false);
        world->addChild(c);
      }
      obstacle_shapes[i]->m_material->setColorf(1.0f, 0.55f, 0.1f);
      obstacle_shapes[i]->setTransparencyLevel(0.6f);
      margin_shapes[i]->m_material->setColorf(1.0f, 0.75f, 0.4f);
      margin_shapes[i]->setTransparencyLevel(0.15f);
    }

    // real arm: solid, URDF colors. ghost (target): see-through blue. Fallback: stick figures.
    static const float kBlue[3] = {0.35f, 0.75f, 1.0f};
    const int n_follower = follower_mesh.create(world, model, cfg.description_dir, nullptr, 1.0f);
    const int n_ghost = ghost_mesh.create(world, model, cfg.description_dir, kBlue, 0.35f);
    use_meshes = n_follower > 0 && n_ghost > 0;
    if (use_meshes) {
      std::printf("[touch] loaded %d SO-101 meshes from %s\n", n_ghost, cfg.description_dir.c_str());
    } else {
      std::printf("[touch] no meshes found in '%s' -> drawing stick figures\n", cfg.description_dir.c_str());
      follower.create(world, 0.95f, 0.60f, 0.20f, 7.0);  // orange: real arm
      ghost.create(world, 0.35f, 0.75f, 1.00f, 3.0);     // blue: target
    }
    hand = new cShapeSphere(0.007);                    // yellow: hand
    hand->m_material->setColorf(1.0f, 0.85f, 0.2f);
    world->addChild(hand);
    tool = new cShapeSphere(0.010);                    // tool tip (red in wall)
    world->addChild(tool);
    spring = new cShapeLine(kZero, kZero);             // hand -> reached wrist (stretched = wall/reach)
    spring->m_colorPointA.set(1.0f, 0.85f, 0.2f);
    spring->m_colorPointB.set(0.35f, 0.75f, 1.0f);
    spring->setLineWidth(2.0);
    world->addChild(spring);
    force_arrow = new cShapeLine(kZero, kZero);
    force_arrow->m_colorPointA.set(1.0f, 0.2f, 0.2f);
    force_arrow->m_colorPointB.set(1.0f, 0.2f, 0.2f);
    force_arrow->setLineWidth(4.0);
    world->addChild(force_arrow);

    font = NEW_CFONT_CONSOLAS_18();
    status = new cLabel(font);
    info = new cLabel(font);
    help = new cLabel(font);
    banner = new cLabel(font);
    for (cLabel* l : {status, info, help, banner}) {
      l->m_fontColor.set(0.92f, 0.92f, 0.92f);
      camera->m_frontLayer->addChild(l);
    }
    for (cLabel*& l : temp_labels) {
      l = new cLabel(font);
      camera->m_frontLayer->addChild(l);
    }
    temp_header = new cLabel(font);
    camera->m_frontLayer->addChild(temp_header);
    big_font = NEW_CFONT_CALIBRI_40();
    toast = new cLabel(big_font);
    toast->setShowEnabled(false);
    camera->m_frontLayer->addChild(toast);
    if (cfg.viewer) help->setText("leader arm view   [o] obstacles  [q] close the window");
    else help->setText(std::string("hold button 1 = drive") + (cfg.gripper_button ? "   button 2 = gripper" : "") + "   [F1]-[F4] C1-C4   [c] mode  [f] filter  [h] band  [o] obstacles  [v] click  [p] park  [1]-[5] K/alpha  [q] quit");
    help->m_fontColor.set(0.6f, 0.6f, 0.6f);
  }

  void update_scene() {
    HapticState s;
    {
      std::lock_guard<std::mutex> lk(shared.state_mtx);  // graphics may wait
      s = shared.state;
    }
    engaged_now = s.engaged;
    if (use_meshes) {
      ghost_mesh.update(s.q_target, true);
      follower_mesh.update(s.q_follower, s.follower_live);
    } else {
      ghost.update(arm, s.q_target, true);
      follower.update(arm, s.q_follower, s.follower_live);
    }
    // draw the hand at the TIP it commands: shift the wrist point by the arm's wrist->tip vector
    const Vec3 hand_tip = add(s.p_hand, sub(s.p_tool, s.p_reached));
    hand->setLocalPos(cv(hand_tip));
    hand->setShowEnabled(s.engaged);
    tool->setLocalPos(cv(s.p_tool));
    if (s.hand_in_wall || s.at_floor)
      tool->m_material->setColorf(1.0f, 0.3f, 0.3f);
    else
      tool->m_material->setColorf(0.35f, 0.75f, 1.0f);
    spring->m_pointA = cv(hand_tip);  // the "rubber band": hand -> arm
    spring->m_pointB = cv(s.p_tool);
    spring->setShowEnabled(s.engaged);
    force_arrow->m_pointA = cv(s.p_tool);  // arm frame, 10 cm/N
    force_arrow->m_pointB = cv(add(s.p_tool, mul(0.10, touch_dir_to_arm(cfg.map, s.force))));
    force_arrow->setShowEnabled(norm(s.force) > 1e-3);
    float rgb[3];  // the wall's color says the mode: grey = OFF, red = IMPEDANCE, blue = CBF
    mode_color(s.mode, rgb);
    wall_mesh->m_material->setColorf(rgb[0], rgb[1], rgb[2]);
    wall_mesh->setTransparencyLevel(s.mode == FixtureMode::kOff ? 0.12f : 0.35f);
    for (int i = 0; i < kMaxObstacles; ++i) {  // cylinders stand on the table (z = 0), +z up
      const bool show = i < s.n_obstacles;
      obstacle_shapes[i]->setShowEnabled(show);
      margin_shapes[i]->setShowEnabled(show);
      if (!show) continue;
      const Cylinder& c = s.obstacles[i];
      const double mg = cfg.obstacle_margin;
      obstacle_shapes[i]->setLocalPos(c.x, c.y, 0.0);
      obstacle_shapes[i]->setBaseRadius(c.r);
      obstacle_shapes[i]->setTopRadius(c.r);
      obstacle_shapes[i]->setHeight(c.z_top);
      margin_shapes[i]->setLocalPos(c.x, c.y, 0.0);
      margin_shapes[i]->setBaseRadius(c.r + mg);
      margin_shapes[i]->setTopRadius(c.r + mg);
      margin_shapes[i]->setHeight(c.z_top + mg);
    }

    // Three short lines, top left: mode / what's happening now / obstacles. Long explanations go to the pop-up.
    std::ostringstream md;
    md.setf(std::ios::fixed);
    md.precision(1);
    if (cfg.viewer) {
      md << "LEADER ARM   |   " << (s.mode == FixtureMode::kCbf ? "CBF on (joint space)" : "no safety filter")
         << "   |   no forces";
    } else {
      md << (cfg.enable_force ? "" : "FORCES OFF   ");
      if (shared.condition > 0) md << condition_name(shared.condition) << "   |   ";
      md << "MODE " << mode_name(s.mode);
      if (s.mode == FixtureMode::kCbf || shared.filter_always) md << "   K/alpha " << s.cbf_gain / s.cbf_alpha;
      if (shared.filter_always && s.mode != FixtureMode::kCbf) md << "   (filter on)";
    }
    banner->setText(md.str());
    banner->m_fontColor.set(std::min(1.0f, rgb[0] + 0.2f), std::min(1.0f, rgb[1] + 0.2f), std::min(1.0f, rgb[2] + 0.2f));

    std::ostringstream st;
    st.setf(std::ios::fixed);
    st.precision(1);
    if (cfg.viewer) {
      st << (s.engaged ? "ghost = the leader in your hand,  solid = the real arm" : "leader arm not heard");
    } else if (s.fault) {
      st << "FAULT: " << fault_name(s.fault_reason) << " - release button 1";
    } else if (s.engaged) {
      st << "DRIVING";
      if (s.at_floor) st << "  -  at the floor";
      else if (s.obstacle_h >= 0 && s.obstacle_h < 0.005) st << "  -  held by obstacle (" << s.obstacle_link << ")";
      else if (s.cbf_removed > 0.001) st << "  -  CBF holding back";
      else if (s.hand_in_wall) st << "  -  hand past the wall";
      if (s.clamped) st << "  -  at reach limit";
      if (cfg.gripper_button) st << "   gripper " << (!s.gripper_used ? "untouched" : s.gripper_closing ? "CLOSED" : "open");
      if (norm(s.force) > 0.05) st << "   force " << norm(s.force) << " N";
    } else {
      st << "free  -  hold button 1 to drive";
    }
    if (!s.follower_live) st << "   (real arm not heard)";
    if (!cfg.viewer && s.rate_hz > 0 && s.rate_hz < 800) st << "   haptics slow: " << static_cast<int>(s.rate_hz) << " Hz";
    status->setText(st.str());
    status->m_fontColor.set(0.92f, 0.92f, 0.92f);
    if (s.fault) status->m_fontColor.set(1.0f, 0.3f, 0.3f);

    std::ostringstream nf;
    nf.setf(std::ios::fixed);
    nf.precision(1);
    if (!shared.obstacles_on) nf << "obstacles off";
    else if (s.obstacles_age < 0) nf << "obstacles: no camera";
    else if (s.obstacles_age > 1.0) nf << "obstacles: camera stopped (" << static_cast<int>(s.obstacles_age) << " s)";
    else {
      nf << "obstacles " << s.n_obstacles;
      if (*s.obstacle_link) nf << "   nearest: " << s.obstacle_link << " " << s.obstacle_h * 100 << " cm";
      if (s.n_obstacles > 0 && !s.filter_on && !cfg.viewer) nf << "   (CBF mode or [f] to use them)";
    }
    info->setText(nf.str());
    info->m_fontColor.set(0.7f, 0.7f, 0.7f);

    const int h = viewport ? viewport->getDisplayHeight() : 600;
    const int wd = viewport ? viewport->getDisplayWidth() : 1100;
    banner->setLocalPos(15, h - 30);
    status->setLocalPos(15, h - 55);
    info->setLocalPos(15, h - 80);
    help->setLocalPos(15, 12);

    // Servo temperatures: their own column on the right, never under other text.
    // grey = fine, orange from 45 C, red from the warning (48 C), "STOP" at the cutoff (55 C).
    static const char* kName[6] = {"pan  ", "lift ", "elbow", "wrist", "roll ", "grip "};
    const bool temps_live = s.temps_age >= 0 && s.temps_age < 3.0;
    double hottest = 0;
    for (double t : s.temps) hottest = std::max(hottest, t);
    auto color = [](cLabel* l, double t) {
      if (t >= kTempWarnC) l->m_fontColor.set(1.0f, 0.25f, 0.25f);
      else if (t >= kTempWarnC - 3) l->m_fontColor.set(1.0f, 0.65f, 0.2f);
      else l->m_fontColor.set(0.6f, 0.85f, 0.6f);
    };
    std::ostringstream hd;
    if (!temps_live) hd << "servo temps: --";
    else if (hottest >= kTempStopC) hd << "SERVO OVERHEAT";
    else if (hottest >= kTempWarnC) hd << "servos HOT - ease off";
    else if (hottest >= kTempWarnC - 3) hd << "servos warm";
    else hd << "servos OK";
    temp_header->setText(hd.str());
    if (temps_live) color(temp_header, hottest);
    else temp_header->m_fontColor.set(0.6f, 0.6f, 0.6f);
    const int col = wd - 175;
    temp_header->setLocalPos(col, h - 30);
    for (int i = 0; i < 6; ++i) {
      std::ostringstream t;
      t << kName[i] << "  " << static_cast<int>(s.temps[i]) << " C" << (s.temps[i] >= kTempStopC ? "  STOP" : "");
      cLabel* l = temp_labels[i];
      l->setText(t.str());
      color(l, s.temps[i]);
      l->setLocalPos(col, h - 55 - 22 * i);
      l->setShowEnabled(temps_live);
    }
    toast->setShowEnabled(Clock::now() < toast_until);  // centered, a bit above the middle
    toast->setLocalPos(static_cast<int>((wd - toast->getWidth()) / 2), static_cast<int>(h * 0.62));
  }

  static void mode_color(FixtureMode m, float rgb[3]) {
    const float grey[3] = {0.6f, 0.6f, 0.6f}, red[3] = {0.9f, 0.3f, 0.3f}, blue[3] = {0.25f, 0.55f, 1.0f};
    const float* c = m == FixtureMode::kOff ? grey : m == FixtureMode::kImpedance ? red : blue;
    for (int i = 0; i < 3; ++i) rgb[i] = c[i];
  }

  // One wording for the banner, the pop-up and the terminal. "When the CBF force starts" is eq. 35.
  static std::string mode_text(FixtureMode m, double K, double alpha, bool filter_always) {
    std::ostringstream t;
    t.setf(std::ios::fixed);
    t.precision(1);
    t << "MODE: " << mode_name(m);
    if (m == FixtureMode::kOff) t << "  (no fixture: the arm can hit the table)";
    if (m == FixtureMode::kImpedance) t << "  (spring once your hand passes the wall; the arm is NOT stopped)";
    if (m == FixtureMode::kCbf || filter_always) {
      const double ratio = K / alpha;
      t << "   |  CBF filter: K " << K << "/s  alpha " << alpha << "/s  K/alpha " << ratio;
      if (m == FixtureMode::kCbf) {
        t << ": force ";
        if (ratio > 1.0 + 1e-6)
          t << "BEFORE the wall if you come in too fast";
        else if (ratio > 1.0 - 1e-6)
          t << "AT the wall";
        else
          t << "only PAST the wall";
      } else {
        t << " (filter always on)";
      }
    }
    return t.str();
  }

  // Big message for 2 s + the same line in the terminal.
  void announce(const std::string& text) {
    toast->setText(text);
    float rgb[3];
    mode_color(static_cast<FixtureMode>(shared.mode.load()), rgb);
    toast->m_fontColor.set(std::min(1.0f, rgb[0] + 0.2f), std::min(1.0f, rgb[1] + 0.2f), std::min(1.0f, rgb[2] + 0.2f));
    toast_until = Clock::now() + std::chrono::seconds(2);
    std::printf("[touch] %s\n", text.c_str());
  }
  void announce_mode() {
    announce(mode_text(static_cast<FixtureMode>(shared.mode.load()), shared.cbf_gain, shared.cbf_alpha,
                       shared.filter_always));
  }

  static void on_key(GLFWwindow* w, int key, int, int action, int) {
    if (action != GLFW_PRESS) return;
    auto* self = static_cast<Impl*>(glfwGetWindowUserPointer(w));
    if (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_Q) {
      glfwSetWindowShouldClose(w, GLFW_TRUE);
      return;
    }
    Shared& sh = self->shared;
    if (self->cfg.viewer) {  // no Touch: only the camera-obstacle display
      if (key == GLFW_KEY_O) {
        sh.obstacles_on = !sh.obstacles_on;
        self->announce(std::string("camera obstacles (display): ") + (sh.obstacles_on ? "ON" : "OFF"));
      }
      return;
    }

    // Anytime (even engaged): CBF parameters. They only change the filter's speed limit; the force
    // still goes through the slew limit, so it can't kick.
    //   Up/Down: K x/÷ 1.25.  Left/Right: alpha ÷/x 1.25.  [1]-[5]: K/alpha presets (alpha = K/ratio).
    static const double kRatio[5] = {0.5, 1.0, 2.0, 3.0, 5.0};
    const double K = sh.cbf_gain, a = sh.cbf_alpha;
    bool cbf_param = true;
    if (key == GLFW_KEY_UP) sh.cbf_gain = clamp(K * 1.25, 1.0, 30.0);
    else if (key == GLFW_KEY_DOWN) sh.cbf_gain = clamp(K / 1.25, 1.0, 30.0);
    else if (key == GLFW_KEY_RIGHT) sh.cbf_alpha = clamp(a * 1.25, 0.5, 100.0);  // alpha dt <= 1 keeps the guarantee
    else if (key == GLFW_KEY_LEFT) sh.cbf_alpha = clamp(a / 1.25, 0.5, 100.0);
    else if (key >= GLFW_KEY_1 && key <= GLFW_KEY_5) sh.cbf_alpha = clamp(K / kRatio[key - GLFW_KEY_1], 0.5, 100.0);
    else cbf_param = false;
    if (cbf_param) {
      self->announce_mode();
      return;
    }

    // Only while released (switching mid-contact could step the force).
    const bool preset = key >= GLFW_KEY_F1 && key <= GLFW_KEY_F4;
    if (!preset && key != GLFW_KEY_C && key != GLFW_KEY_F && key != GLFW_KEY_H && key != GLFW_KEY_P &&
        key != GLFW_KEY_O && key != GLFW_KEY_V)
      return;
    if (self->engaged_now) {
      self->announce("release button 1 first");
      return;
    }
    if (key == GLFW_KEY_C || key == GLFW_KEY_F || key == GLFW_KEY_H) sh.condition = 0;  // hand-made = custom
    if (preset) {  // F1-F4 = study condition C1-C4
      apply_condition(sh, self->cfg, key - GLFW_KEY_F1 + 1);
      self->announce(condition_name(sh.condition));
    } else if (key == GLFW_KEY_C) {  // OFF -> IMPEDANCE -> CBF -> OFF
      sh.mode = (sh.mode + 1) % 3;
      self->announce_mode();
    } else if (key == GLFW_KEY_P) {  // teleop walks the arm to its rest pose; button 1 cancels
      ++sh.park_requests;
      self->announce("parking the arm (press button 1 to cancel)");
    } else if (key == GLFW_KEY_V) {
      sh.transients_on = !sh.transients_on;
      self->announce(std::string("contact click (vibration on impact): ") + (sh.transients_on ? "ON" : "OFF"));
    } else if (key == GLFW_KEY_O) {
      sh.obstacles_on = !sh.obstacles_on;
      self->announce(std::string("camera obstacles: ") + (sh.obstacles_on ? "ON" : "OFF"));
    } else if (key == GLFW_KEY_F) {
      sh.filter_always = !sh.filter_always;
      self->announce(std::string("CBF filter in every mode: ") + (sh.filter_always ? "ON" : "OFF"));
    } else {
      sh.tracking_on = !sh.tracking_on;
      self->announce(std::string("rubber band (tracking force): ") + (sh.tracking_on ? "ON" : "OFF"));
    }
  }
  static void on_fb_size(GLFWwindow* w, int width, int height) {
    auto* self = static_cast<Impl*>(glfwGetWindowUserPointer(w));
    self->fb_w = width;
    self->fb_h = height;
  }

  bool open_window() {
    if (!glfwInit()) return false;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_DOUBLEBUFFER, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    window = glfwCreateWindow(1100, 700, "SO-101 teleop - Geomagic Touch", nullptr, nullptr);
    if (!window) {
      glfwTerminate();
      return false;
    }
    glfwSetWindowUserPointer(window, this);
    glfwSetKeyCallback(window, on_key);
    glfwSetFramebufferSizeCallback(window, on_fb_size);
    glfwGetFramebufferSize(window, &fb_w, &fb_h);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
#ifdef GLEW_VERSION
    if (glewInit() != GLEW_OK) return false;
#endif
    build_scene();
    float sx = 1, sy = 1;
    glfwGetWindowContentScale(window, &sx, &sy);
    viewport = new cViewport(camera, sx, sy);
    return true;
  }

  void stop_haptics() {
    if (!thread) return;
    running = false;
    for (int i = 0; i < 300 && !finished; ++i) cSleepMs(10);
    if (!finished) std::fprintf(stderr, "[touch] haptic thread did not stop in 3 s\n");
    delete thread;
    thread = nullptr;
  }
};

HapticApp::HapticApp(Shared& shared, const Config& cfg, const PlanarArm& arm, const RobotModel& model)
    : impl_(std::make_unique<Impl>(shared, cfg, arm, model)) {}

HapticApp::~HapticApp() {
  Impl& m = *impl_;
  m.stop_haptics();                      // zero force, stop loop
  if (m.device_open) m.device->close();  // then close
  delete m.handler;
  delete m.world;
  if (m.window) {
    glfwDestroyWindow(m.window);
    glfwTerminate();
  }
}

bool HapticApp::open(std::string& info) {
  Impl& m = *impl_;
  m.handler = new cHapticDeviceHandler();
  if (m.handler->getNumDevices() == 0) {
    info = "no haptic device found (is the Touch plugged in, and Touch Smart Setup closed?)";
    return false;
  }
  m.handler->getDevice(m.device, 0);
  if (!m.device || !m.device->open()) {
    info = "could not open the haptic device";
    return false;
  }
  m.device_open = true;
  m.device->setForceAndTorqueAndGripperForce(kZero, kZero, 0.0);  // hdPhantom enables force output on open
  const cHapticDeviceInfo spec = m.device->getSpecifications();
  std::ostringstream ss;
  ss << "device: " << spec.m_modelName << " (" << spec.m_manufacturerName << ")  max force " << spec.m_maxLinearForce
     << " N, max stiffness " << spec.m_maxLinearStiffness << " N/m, max damping " << spec.m_maxLinearDamping << " N/(m/s)";
  info = ss.str();
  return true;
}

void HapticApp::run(const std::function<bool()>& keep_running) {
  Impl& m = *impl_;
  m.shared.mode = static_cast<int>(m.cfg.mode);
  m.shared.filter_always = m.cfg.filter_always;
  m.shared.tracking_on = m.cfg.tracking_enabled;
  m.shared.obstacles_on = m.cfg.obstacles_enabled;
  m.shared.transients_on = m.cfg.transient_enabled;
  m.shared.cbf_gain = m.cfg.cbf_gain;
  m.shared.cbf_alpha = m.cfg.cbf_alpha;
  m.shared.max_joint_speed = m.cfg.max_joint_speed;
  m.shared.max_joint_accel = m.cfg.max_joint_accel;
  apply_condition(m.shared, m.cfg, m.cfg.condition);  // condition:=N at launch
  if (!m.open_window()) {
    std::fprintf(stderr, "[touch] could not open the window (OpenGL/GLFW)\n");
    return;
  }
  m.running = true;
  m.finished = false;
  m.thread = new cThread();
  m.thread->start(&Impl::trampoline, CTHREAD_PRIORITY_HAPTICS, &m);

  while (!glfwWindowShouldClose(m.window) && keep_running()) {
    m.update_scene();
    m.world->updateShadowMaps(false, false);
    m.viewport->renderView(m.fb_w, m.fb_h);
    glFinish();
    glfwSwapBuffers(m.window);
    glfwPollEvents();
    m.graphics_rate.signal(1);
  }
  m.stop_haptics();
}

}  // namespace touch
