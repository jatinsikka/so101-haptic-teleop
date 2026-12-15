// ROS side of the Touch leader (no CHAI3D here). Params -> capped Config, URDF -> kinematics.
//   pub  /leader/joint_states  arm target, 5 joints, 100 Hz
//        /leader/engaged       deadman: teleop moves the follower only while true
//        /touch/force          [fx, fy, fz] sent to the Touch [N] (touch frame)
//                              (Float64MultiArray: Smart App Control blocks geometry_msgs' DLL)
//        /touch/metrics        per follower state (100 Hz), for wall_metrics.py and trial_logger:
//                              [t s, mode 0 OFF/1 IMPEDANCE/2 CBF, engaged 0/1, cmd tip h m, real tip h m,
//                               |F| N, K 1/s, alpha 1/s, CBF filter on 0/1, study condition 0-4,
//                               obstacle clearance m (commanded arm, margin included, -1 = none)]
//                              h = height of the tool tip above the wall (< 0 = inside)
//   sub  /follower/joint_states
//        /perception/obstacles   [id, x, y, r, z_top] per obstacle (so101_perception): extra CBF barriers
//        /follower/temperatures  6 servo temperatures [C] (shown in the window)
//   srv  /touch/clear_fault
// Threads: main = window, ROS spin thread, CHAI3D haptic thread. Shared via shared.hpp.
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <thread>

#ifdef _WIN32
#include <windows.h>
#include <timeapi.h>  // timeBeginPeriod: 1 ms timers (default 15.6 ms makes 100 Hz run at 64 Hz)
#endif

#include "touch_driver/haptics.hpp"
#include "touch_driver/kinematics.hpp"
#include "touch_driver/shared.hpp"

using namespace std::chrono_literals;
using touch::Arm5;
using touch::Vec3;

static const char* kJoints[5] = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"};

class TouchRos : public rclcpp::Node {
 public:
  explicit TouchRos(touch::Shared& shared) : Node("touch_driver"), shared_(shared) {
    load_config();
    const std::string urdf = declare_parameter<std::string>("robot_description", "");
    std::string err = "robot_description is empty";
    if (urdf.empty() || !touch::planar_from_urdf(urdf, arm_, err)) throw std::runtime_error("SO-101 kinematics: " + err);
    if (!touch::robot_from_urdf(urdf, model_, err)) throw std::runtime_error("SO-101 model: " + err);

    if (cfg_.viewer) {  // window only: draw another leader, publish nothing the arm listens to
      const std::string src = declare_parameter<std::string>("viewer_source", "/leader_arm/joint_states");
      sub_leader_ = create_subscription<sensor_msgs::msg::JointState>(
          src, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
            Arm5 q{};
            if (!joints_from(*m, q)) return;
            std::lock_guard<std::mutex> lk(shared_.from_ros_mtx);
            shared_.from_ros.q_leader = q;
            shared_.from_ros.leader_stamp = touch::Clock::now();
          });
    } else {
      pub_q_ = create_publisher<sensor_msgs::msg::JointState>("/leader/joint_states", 10);
      pub_engaged_ = create_publisher<std_msgs::msg::Bool>("/leader/engaged", 10);
      pub_park_ = create_publisher<std_msgs::msg::Empty>("/leader/park", 10);
      pub_force_ = create_publisher<std_msgs::msg::Float64MultiArray>("/touch/force", 10);
      pub_metrics_ = create_publisher<std_msgs::msg::Float64MultiArray>("/touch/metrics", 100);
      if (cfg_.gripper_button) pub_grip_ = create_publisher<std_msgs::msg::Float64>("/hapkit/gripper_cmd", 10);
    }
    sub_follower_ = create_subscription<sensor_msgs::msg::JointState>(
        "/follower/joint_states", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { on_follower(*m); });
    sub_obstacles_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/perception/obstacles", 10, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) { on_obstacles(*m); });
    sub_temps_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/follower/temperatures", 10, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
          if (m->data.size() < 6) return;
          std::lock_guard<std::mutex> lk(shared_.from_ros_mtx);
          for (int i = 0; i < 6; ++i) shared_.from_ros.temps[i] = m->data[i];
          shared_.from_ros.temps_stamp = touch::Clock::now();
        });
    srv_clear_ = create_service<std_srvs::srv::Trigger>(
        "/touch/clear_fault", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
          std::lock_guard<std::mutex> lk(shared_.from_ros_mtx);
          shared_.from_ros.clear_fault = true;
          res->success = true;
          res->message = "clear requested (takes effect while button 1 is released)";
        });
    if (!cfg_.viewer) timer_pub_ = create_wall_timer(10ms, [this] { publish(); });
    timer_log_ = create_wall_timer(2s, [this] { log_status(); });
    // live: ros2 param set /touch_driver max_joint_speed 3.0  (or the tune window)
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto& p : ps) {
        const bool speed = p.get_name() == "max_joint_speed", accel = p.get_name() == "max_joint_accel";
        if (!speed && !accel) continue;
        const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? p.as_int() : p.as_double();
        const double lo = speed ? 0.1 : 1.0, hi = speed ? 4.0 : 60.0;
        if (!(v >= lo && v <= hi)) {
          r.successful = false;
          r.reason = p.get_name() + " must be in [" + std::to_string(lo) + ", " + std::to_string(hi) + "]";
          return r;
        }
        (speed ? shared_.max_joint_speed : shared_.max_joint_accel) = v;
        RCLCPP_INFO(get_logger(), "%s = %.2f (live)", p.get_name().c_str(), v);
      }
      return r;
    });
  }

  const touch::Config& config() const { return cfg_; }
  const touch::PlanarArm& arm() const { return arm_; }
  const touch::RobotModel& model() const { return model_; }

 private:
  // declare + clamp to [lo, hi], warn if clamped
  double num(const std::string& name, double def, double lo, double hi) {
    const double v = declare_parameter(name, def);
    const double c = touch::clamp(v, lo, hi);
    if (c != v) RCLCPP_WARN(get_logger(), "%s = %g outside [%g, %g] -> using %g", name.c_str(), v, lo, hi, c);
    return c;
  }
  std::vector<double> list(const std::string& name, const std::vector<double>& def) {
    const auto v = declare_parameter(name, def);
    if (v.size() != def.size()) throw std::runtime_error(name + " must have " + std::to_string(def.size()) + " numbers");
    return v;
  }

  void load_config() {
    using namespace touch;
    Config& c = cfg_;
    c.viewer = declare_parameter("viewer", false);
    c.enable_force = declare_parameter("enable_force", false) && !c.viewer;
    c.map.scale = num("map.scale", c.map.scale, 0.25, 5.0);
    const auto sg = list("map.axis_signs", {c.map.sign[0], c.map.sign[1], c.map.sign[2]});
    for (int i = 0; i < 3; ++i) {
      if (std::fabs(std::fabs(sg[i]) - 1.0) > 1e-9) throw std::runtime_error("map.axis_signs must be +1 or -1");
      c.map.sign[i] = sg[i];
    }
    c.max_joint_speed = num("max_joint_speed", c.max_joint_speed, 0.1, 4.0);
    c.max_joint_accel = num("max_joint_accel", c.max_joint_accel, 1.0, 60.0);
    c.stylus_axis = static_cast<int>(std::min<int64_t>(std::max<int64_t>(declare_parameter("map.stylus_axis", 0), 0), 2));
    c.pitch_gain = num("map.pitch_gain", c.pitch_gain, -2.0, 2.0);
    c.roll_gain = num("map.roll_gain", c.roll_gain, -2.0, 2.0);

    c.max_force_N = num("max_force_N", c.max_force_N, 0.0, kHardMaxForce_N);
    c.slew_N_per_s = num("slew_N_per_s", c.slew_N_per_s, 0.0, kHardMaxSlew_N_per_s);
    c.engage_ramp_s = num("engage_ramp_s", c.engage_ramp_s, 0.1, 5.0);
    c.free_damping = num("free_damping", c.free_damping, 0.0, kHardMaxDamping_Ns_per_m);
    c.velocity_lpf_hz = num("velocity_lpf_hz", c.velocity_lpf_hz, 5.0, 200.0);

    auto p = list("wall.point", {c.wall.point[0], c.wall.point[1], c.wall.point[2]});
    auto n = list("wall.normal", {c.wall.normal[0], c.wall.normal[1], c.wall.normal[2]});
    c.wall.point = {p[0], p[1], p[2]};
    const Vec3 nv{n[0], n[1], n[2]};
    if (norm(nv) < 1e-6) throw std::runtime_error("wall.normal must not be zero");
    c.wall.normal = mul(1.0 / norm(nv), nv);
    c.wall.stiffness = num("wall.stiffness", c.wall.stiffness, 0.0, kHardMaxStiffness_N_per_m);
    c.wall.damping = num("wall.damping", c.wall.damping, 0.0, kHardMaxDamping_Ns_per_m);
    const std::string mode = declare_parameter<std::string>("wall.mode", "impedance");
    if (mode == "off") c.mode = FixtureMode::kOff;
    else if (mode == "impedance") c.mode = FixtureMode::kImpedance;
    else if (mode == "cbf") c.mode = FixtureMode::kCbf;
    else throw std::runtime_error("wall.mode must be 'off', 'impedance' or 'cbf'");
    c.filter_always = declare_parameter("wall.filter_always", c.filter_always);
    c.condition = static_cast<int>(std::min<int64_t>(std::max<int64_t>(declare_parameter("study.condition", 0), 0), 4));
    c.floor_below = num("wall.floor_below", c.floor_below, 0.0, 0.05);
    c.cbf_gain = num("wall.cbf_gain", c.cbf_gain, 1.0, 30.0);       // same range as the live keys
    c.cbf_alpha = num("wall.cbf_alpha", c.cbf_alpha, 0.5, 100.0);   // alpha * dt <= 1 keeps the guarantee
    c.cbf_damping = num("wall.cbf_damping", c.cbf_damping, 0.0, kHardMaxStiffness_N_per_m);  // D x K capped live

    c.gripper_button = declare_parameter("gripper.button2", c.gripper_button);
    c.gripper_open = num("gripper.open", c.gripper_open, -0.175, 1.745);
    c.gripper_closed = num("gripper.closed", c.gripper_closed, -0.175, 1.745);
    c.gripper_speed = num("gripper.speed", c.gripper_speed, 0.1, 5.0);
    c.transient_enabled = declare_parameter("transient.enabled", c.transient_enabled);
    c.transient_gain = num("transient.gain", c.transient_gain, 0.0, 30.0);
    c.transient_max_N = num("transient.max_N", c.transient_max_N, 0.0, touch::kHardMaxTransient_N);
    c.transient_freq_hz = num("transient.freq_hz", c.transient_freq_hz, 20.0, 300.0);
    c.transient_decay_ms = num("transient.decay_ms", c.transient_decay_ms, 2.0, 60.0);
    c.transient_lockout_s = num("transient.lockout_s", c.transient_lockout_s, 0.05, 2.0);
    c.tracking_enabled = declare_parameter("tracking.enabled", c.tracking_enabled);
    c.tracking_stiffness = num("tracking.stiffness", c.tracking_stiffness, 0.0, kHardMaxStiffness_N_per_m);
    c.obstacles_enabled = declare_parameter("obstacles.enabled", c.obstacles_enabled);
    c.obstacle_margin = num("obstacles.margin", c.obstacle_margin, 0.0, 0.10);
    c.gripper_radius = num("obstacles.gripper_radius", c.gripper_radius, 0.0, 0.08);
    c.whole_arm = declare_parameter("obstacles.whole_arm", c.whole_arm);
    c.forearm_radius = num("obstacles.forearm_radius", c.forearm_radius, 0.0, 0.08);
    c.upper_arm_radius = num("obstacles.upper_arm_radius", c.upper_arm_radius, 0.0, 0.08);
    c.reach_enabled = declare_parameter("reach.enabled", c.reach_enabled);
    c.reach_stiffness = num("reach.stiffness", c.reach_stiffness, 0.0, kHardMaxStiffness_N_per_m);
    c.watchdog_s = num("follower_watchdog_s", c.watchdog_s, 0.02, 1.0);

    const auto h = list("home", std::vector<double>(c.home.begin(), c.home.end()));
    for (int i = 0; i < 5; ++i) c.home[i] = h[i];
    c.description_dir = declare_parameter<std::string>("description_dir", "");

    RCLCPP_INFO(get_logger(), "forces %s | max %.2f N | scale %.2f, signs [%+.0f %+.0f %+.0f] | "
                "fixture %s (K %.1f, alpha %.1f, filter always %s) | rubber band %s",
                c.enable_force ? "ENABLED" : "DISABLED (zero force only)", c.max_force_N, c.map.scale, c.map.sign[0],
                c.map.sign[1], c.map.sign[2], mode_name(c.mode), c.cbf_gain, c.cbf_alpha,
                c.filter_always ? "on" : "off", c.tracking_enabled ? "on" : "off");
  }

  // 5 numbers per obstacle. Anything odd (NaN, huge, below the table) is skipped, not trusted.
  void on_obstacles(const std_msgs::msg::Float64MultiArray& m) {
    std::array<touch::Cylinder, touch::kMaxObstacles> obs{};
    int n = 0;
    for (size_t k = 0; k + 5 <= m.data.size() && n < touch::kMaxObstacles; k += 5) {
      const touch::Cylinder c{m.data[k + 1], m.data[k + 2], m.data[k + 3], m.data[k + 4]};
      const bool ok = std::isfinite(c.x) && std::isfinite(c.y) && std::isfinite(c.r) && std::isfinite(c.z_top) &&
                      c.r > 0.0 && c.r < 0.3 && c.z_top > 0.0 && c.z_top < 0.5 && std::hypot(c.x, c.y) < 1.0;
      if (ok) obs[n++] = c;
    }
    std::lock_guard<std::mutex> lk(shared_.from_ros_mtx);
    shared_.from_ros.obstacles = obs;
    shared_.from_ros.n_obstacles = n;
    shared_.from_ros.obstacles_stamp = touch::Clock::now();
  }

  void on_follower(const sensor_msgs::msg::JointState& m) {
    Arm5 q{};
    int found = 0;
    for (int i = 0; i < 5; ++i)
      for (size_t k = 0; k < m.name.size() && k < m.position.size(); ++k)
        if (m.name[k] == kJoints[i] && std::isfinite(m.position[k])) {
          q[i] = m.position[k];
          ++found;
          break;
        }
    if (found != 5) return;  // incomplete: ignore
    {
      std::lock_guard<std::mutex> lk(shared_.from_ros_mtx);
      shared_.from_ros.q_follower = q;
      shared_.from_ros.stamp = touch::Clock::now();
      shared_.from_ros.have_follower = true;
    }
    if (!cfg_.viewer) publish_metrics(q);
  }

  // The 5 arm joints from a JointState, by name. false if any is missing.
  static bool joints_from(const sensor_msgs::msg::JointState& m, Arm5& q) {
    int found = 0;
    for (int i = 0; i < 5; ++i)
      for (size_t k = 0; k < m.name.size() && k < m.position.size(); ++k)
        if (m.name[k] == kJoints[i] && std::isfinite(m.position[k])) {
          q[i] = m.position[k];
          ++found;
          break;
        }
    return found == 5;
  }

  // Tip heights above the wall: commanded (ghost) and real (FK of the follower's joints).
  void publish_metrics(const Arm5& q_real) {
    const touch::HapticState s = snapshot();
    const auto height = [this](const Vec3& tip) { return touch::dot(touch::sub(tip, cfg_.wall.point), cfg_.wall.normal); };
    std_msgs::msg::Float64MultiArray m;
    m.data = {now().seconds(), static_cast<double>(s.mode), s.engaged ? 1.0 : 0.0, height(s.p_tool),
              height(touch::forward(arm_, q_real).T), touch::norm(s.force), s.cbf_gain, s.cbf_alpha,
              s.filter_on ? 1.0 : 0.0, static_cast<double>(shared_.condition.load()), s.obstacle_h};
    pub_metrics_->publish(m);
  }

  touch::HapticState snapshot() {
    std::lock_guard<std::mutex> lk(shared_.state_mtx);
    return shared_.state;
  }

  void publish() {
    const touch::HapticState s = snapshot();
    if (s.ticks == 0) return;  // loop not running yet

    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    for (int i = 0; i < 5; ++i) {
      js.name.emplace_back(kJoints[i]);
      js.position.push_back(s.q_target[i]);
    }
    pub_q_->publish(js);

    std_msgs::msg::Bool b;
    b.data = s.engaged && !s.fault;
    pub_engaged_->publish(b);

    std_msgs::msg::Float64MultiArray f;
    f.data.assign(s.force.begin(), s.force.end());
    pub_force_->publish(f);

    if (pub_grip_ && s.gripper_used) {  // button 2 stand-in for the Hapkit
      std_msgs::msg::Float64 g;
      g.data = s.gripper;
      pub_grip_->publish(g);
    }

    const int park = shared_.park_requests.load();  // [p] pressed since the last tick
    if (park != park_sent_) {
      park_sent_ = park;
      pub_park_->publish(std_msgs::msg::Empty());
    }
  }

  void log_status() {
    if (cfg_.viewer) return;  // nothing to report without the Touch
    const touch::HapticState s = snapshot();
    if (s.ticks == 0) {
      RCLCPP_WARN(get_logger(), "haptic loop not running yet");
      return;
    }
    if (s.fault)
      RCLCPP_ERROR(get_logger(), "FAULT: %s (release button 1, then ros2 service call /touch/clear_fault std_srvs/srv/Trigger)",
                   touch::fault_name(s.fault_reason));
    else
      RCLCPP_INFO(get_logger(), "%s | %.0f Hz | |F| %.2f N | follower %s", s.engaged ? "ENGAGED" : "free", s.rate_hz,
                  touch::norm(s.force), s.follower_live ? "live" : "not heard");
    if (s.rate_hz > 0 && s.rate_hz < 800) RCLCPP_WARN(get_logger(), "haptic rate %.0f Hz is below ~1 kHz", s.rate_hz);
  }

  touch::Shared& shared_;
  touch::Config cfg_;
  touch::PlanarArm arm_;
  touch::RobotModel model_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_q_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_engaged_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_park_;
  int park_sent_ = 0;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_force_, pub_metrics_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_leader_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_grip_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_follower_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_obstacles_, sub_temps_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_;
  rclcpp::TimerBase::SharedPtr timer_pub_, timer_log_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char** argv) {
#ifdef _WIN32
  timeBeginPeriod(1);
#endif
  rclcpp::init(argc, argv);
  touch::Shared shared;
  int code = 0;
  try {
    auto node = std::make_shared<TouchRos>(shared);
    touch::HapticApp app(shared, node->config(), node->arm(), node->model());
    std::string info = "viewer mode: no Touch, window only";
    if (!node->config().viewer && !app.open(info)) {
      RCLCPP_FATAL(node->get_logger(), "%s", info.c_str());
      code = 1;
    } else {
      RCLCPP_INFO(node->get_logger(), "%s", info.c_str());
      std::thread ros([node] { rclcpp::spin(node); });
      app.run([] { return rclcpp::ok(); });  // returns on window close or Ctrl+C
      rclcpp::shutdown();                    // stops spin
      ros.join();
    }
  } catch (const std::exception& e) {  // ~HapticApp already ran: zero force, loop stopped, device closed
    std::fprintf(stderr, "[touch_driver] %s\n", e.what());
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  std::printf("[touch_driver] Touch released.\n");
  return code;
}
