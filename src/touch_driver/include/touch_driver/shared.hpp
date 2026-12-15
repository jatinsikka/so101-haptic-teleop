// Config + data shared by the three threads:
//   haptic   (~1 kHz, CHAI3D): reads Touch, computes target + force, commands Touch
//   graphics (main, ~60 Hz):   draws the window
//   ROS      (spin):           publishes target, receives follower states
// Haptic thread only try_lock()s; on a miss it reuses last tick's copy. It never waits.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>

#include "touch_driver/haptic_math.hpp"
#include "touch_driver/kinematics.hpp"

namespace touch {

using Clock = std::chrono::steady_clock;

constexpr int kMaxObstacles = 8;  // from the camera; more are ignored
constexpr double kTempWarnC = 48, kTempStopC = 55;  // servo temperatures, same as so101_teleop/arm.py

// Virtual fixture modes = the paper's three study conditions (Bloom et al., IEEE ToH 2026). Key [c] cycles.
enum class FixtureMode : int {
  kOff = 0,        // no fixture: nothing stops the arm (but the floor backstop)
  kImpedance = 1,  // eq. 9-10: spring on how far the HAND is past the wall; the arm is NOT stopped
  kCbf = 2,        // eq. 22-23: CBF filter stops the arm before the wall; force = D x speed removed
};
inline const char* mode_name(FixtureMode m) {
  switch (m) {
    case FixtureMode::kOff: return "OFF";
    case FixtureMode::kImpedance: return "IMPEDANCE";
    default: return "CBF";
  }
}

// Study conditions (paper C1-C4). F1-F4 in the window set one in a single press; any manual [c]/[f]/[h]
// change makes it "custom" (0). The rubber band is off in all four so only the fixture differs.
// C4 = C3 on the arm; its grip feedback comes from the Hapkit side.
inline const char* condition_name(int c) {
  switch (c) {
    case 1: return "C1 Unassisted";
    case 2: return "C2 Constraint (no force)";
    case 3: return "C3 Boundary feedback";
    case 4: return "C4 Full system (+ grip feedback)";
    default: return "custom";
  }
}

struct Config {
  bool viewer = false;         // no Touch: just the window, showing another leader (the SO-101 leader arm)
  bool enable_force = false;
  int condition = 0;           // start in this study condition (1-4), 0 = use the settings below   // false = only zero force is ever sent
  WorkspaceMap map;            // scale + axis signs (anchors set at runtime). The hand drives the wrist point
  double max_joint_speed = 2.0;  // rad/s, rate limit on the arm target
  double max_joint_accel = 12.0; // rad/s^2, keep below the servos' accel (100 = ~15 rad/s^2) so they never overshoot
  int stylus_axis = 0;         // column of the Touch rotation matrix along the stylus
  double pitch_gain = 1.0;     // stylus pitch -> tool pitch (0 = hold wrist)
  double roll_gain = 1.0;      // stylus twist -> wrist_roll
  double max_force_N = 0.8;
  double slew_N_per_s = 10.0;
  double engage_ramp_s = 0.5;
  double free_damping = 0.3;   // N/(m/s) while engaged
  double velocity_lpf_hz = 30.0;  // low-pass on the stylus velocity used by all damping

  // ---- virtual fixture (a plane on the tool tip)
  Wall wall;
  FixtureMode mode = FixtureMode::kImpedance;  // start mode
  bool filter_always = false;  // [f]: CBF filter on the arm in EVERY mode (the paper's user study)
  double floor_below = 0.015;  // m: hard floor this far below the wall (the table). The commanded tip never passes it
  double cbf_gain = 10.0;      // K [1/s]: the arm chases the hand at u = K x gap (eq. 7). Up/Down live
  double cbf_alpha = 3.33;     // alpha [1/s]: approach at most alpha x height (eq. 14). Left/Right live
  double cbf_damping = 40.0;   // D [N s/m at the stylus]: CBF force = D x speed removed (eq. 23)

  // ---- contact transient: a short decaying vibration when the hand hits a barrier (harder-feeling walls).
  // IMPEDANCE and CBF only (never in OFF, so C1/C2 stay force-free). [v] toggles
  bool transient_enabled = true;
  double transient_gain = 8.0;        // N per m/s of impact speed at the stylus
  double transient_max_N = 1.2;       // amplitude cap (hard cap 1.5 N)
  double transient_freq_hz = 120.0;   // ring frequency
  double transient_decay_ms = 15.0;   // e-folding time: gone after ~75 ms
  double transient_lockout_s = 0.15;  // no new hit within this time (no chaining into a buzz)

  // ---- gripper stand-in until the Hapkit is in ROS: stylus button 2 toggles open/closed, published on
  // /hapkit/gripper_cmd (the topic the Hapkit bridge will use). false when the Hapkit drives it
  bool gripper_button = true;
  double gripper_open = 1.2;     // rad (hapkit.py's convention: 0 = closed)
  double gripper_closed = 0.0;   // rad. Raise it so a closed gripper just holds the cup, not crushes it
  double gripper_speed = 1.5;    // rad/s, so it closes smoothly

  // ---- other forces
  bool tracking_enabled = true;      // [h]: eq. 8 "rubber band" from the hand to the robot
  double tracking_stiffness = 15.0;  // N/m at the stylus (the paper's Kp)

  // ---- obstacles from the camera (/perception/obstacles): extra CBF barriers, wherever the filter runs
  bool obstacles_enabled = true;     // [o]
  double obstacle_margin = 0.02;     // m: extra gap kept between the gripper and each cylinder
  double gripper_radius = 0.03;      // m: half the gripper's width around its wrist -> tip line (jaws included)
  bool whole_arm = true;             // also forearm + upper arm vs obstacles, gripper body + elbow vs the wall
  double forearm_radius = 0.03;      // m: half the forearm's thickness (elbow -> wrist)
  double upper_arm_radius = 0.03;    // m: half the upper arm's thickness (shoulder -> elbow)
  bool reach_enabled = true;   // spring toward what the arm can reach
  double reach_stiffness = 100.0;

  double watchdog_s = 0.1;     // follower states older than this are ignored
  Arm5 home{0.0, -0.8, 0.8, 0.0, 0.0};  // ghost pose until the follower is heard
  std::string description_dir;          // so101_description share dir (meshes for the window)
};

enum class Fault : int { kNone = 0, kBadReading, kBadForce };
inline const char* fault_name(Fault f) {
  switch (f) {
    case Fault::kBadReading: return "non-finite reading from the Touch";
    case Fault::kBadForce: return "non-finite force computed";
    default: return "none";
  }
}

// ROS -> haptic
struct FromRos {
  Arm5 q_follower{};
  Clock::time_point stamp{};
  bool have_follower = false;
  bool clear_fault = false;
  std::array<Cylinder, kMaxObstacles> obstacles{};
  int n_obstacles = 0;
  Clock::time_point obstacles_stamp{};  // last /perception/obstacles
  std::array<double, 6> temps{};        // servo temperatures [C], JOINTS order (6 = gripper)
  Clock::time_point temps_stamp{};
  Arm5 q_leader{};                      // viewer mode: the leader arm's joints (drawn as the ghost)
  Clock::time_point leader_stamp{};
};

// haptic -> ROS + graphics (one tick's snapshot)
struct HapticState {
  std::uint64_t ticks = 0;
  double rate_hz = 0;
  bool engaged = false, fault = false, follower_live = false, clamped = false;
  FixtureMode mode = FixtureMode::kImpedance;
  bool filter_on = false;      // CBF filter acting on the arm this tick (CBF mode, or [f])
  bool tracking_on = false;
  bool hand_in_wall = false;   // the hand is past the wall (impedance force zone)
  bool at_floor = false;       // the floor backstop is holding the arm
  double cbf_removed = 0;      // speed the filter removed [m/s, arm side]; > 0 = active
  std::array<Cylinder, kMaxObstacles> obstacles{};  // as used this tick (for drawing)
  int n_obstacles = 0, n_active = 0;   // obstacles in use; barriers holding the arm back
  double obstacles_age = -1;           // s since the last /perception/obstacles, -1 = never
  double obstacle_h = -1;              // arm's distance to the nearest obstacle (margin included) [m], -1 = none
  const char* obstacle_link = "";      // which part of the arm is nearest
  std::array<double, 6> temps{};       // servo temperatures [C]
  double temps_age = -1;               // s since the last reading, -1 = never
  double cbf_gain = 0, cbf_alpha = 0;  // live K and alpha [1/s]
  double f_wall = 0, f_cbf = 0, f_track = 0;  // force components [N], before the safety filter
  Fault fault_reason = Fault::kNone;
  Vec3 force{};              // sent to the Touch (touch frame)
  double pitch = 0, twist = 0;
  Arm5 q_target{};           // ghost
  Arm5 q_follower{};
  Vec3 p_hand{}, p_reached{};  // arm frame, wrist points: where the hand maps, where the arm is sent
  Vec3 p_tool{};               // arm frame: tool tip
  double gripper = 0;          // gripper command [rad] (button 2 stand-in)
  bool gripper_closing = false;
  bool gripper_used = false;   // false until button 2 is first pressed: nothing published
};

struct Shared {
  std::mutex from_ros_mtx, state_mtx;
  FromRos from_ros;
  HapticState state;
  // window keys. Mode/filter/tracking only while button 1 is released; K and alpha anytime.
  std::atomic<int> mode{static_cast<int>(FixtureMode::kImpedance)};  // [c]
  std::atomic<bool> filter_always{false};  // [f]
  std::atomic<bool> tracking_on{true};     // [h]
  std::atomic<double> cbf_gain{10.0};      // Up/Down
  std::atomic<double> cbf_alpha{3.33};     // Left/Right, [1]-[5] = K/alpha presets
  std::atomic<int> park_requests{0};       // [p]: +1 per press; touch_node sends /leader/park
  std::atomic<bool> obstacles_on{true};    // [o]
  std::atomic<double> max_joint_speed{2.0};  // rad/s   live: ros2 param set / the tune window
  std::atomic<double> max_joint_accel{12.0}; // rad/s^2 live: same
  std::atomic<int> condition{0};             // F1-F4 = C1-C4, 0 = custom
  std::atomic<bool> transients_on{true};     // [v]
};

// Set mode, filter, rubber band and K/alpha for study condition c (1-4). K/alpha go back to the config
// values so every participant gets the same fixture.
inline void apply_condition(Shared& sh, const Config& cfg, int c) {
  if (c < 1 || c > 4) return;
  sh.mode = static_cast<int>(c >= 3 ? FixtureMode::kCbf : FixtureMode::kOff);
  sh.filter_always = (c == 2);
  sh.tracking_on = false;
  sh.obstacles_on = true;
  sh.cbf_gain = cfg.cbf_gain;
  sh.cbf_alpha = cfg.cbf_alpha;
  sh.condition = c;
}

}  // namespace touch
