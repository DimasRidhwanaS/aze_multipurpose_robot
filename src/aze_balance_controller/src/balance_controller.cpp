#include "aze_balance_controller/balance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "pluginlib/class_list_macros.hpp"

namespace aze_balance_controller
{

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;

// state interface order (see state_interface_configuration)
enum { LEFT_VEL, RIGHT_VEL, QX, QY, QZ, QW, GX, GY, GZ, AX, AY, AZ, N_STATE };   // then the hip positions

CallbackReturn BalanceController::on_init()
{
  auto node = get_node();
  node->declare_parameter("left_wheel_joint", "left_wheel_joint");
  node->declare_parameter("right_wheel_joint", "right_wheel_joint");
  node->declare_parameter("imu_sensor", "imu_sensor");
  node->declare_parameter("wheel_radius", 0.05);
  declare_slider(node, "max_wheel_torque", 0.8, 0.05, 1.5, "N m, wheel torque limit");
  node->declare_parameter("wheel_motor.kt", 0.354);          // N m/A (GM4108H-120T: ~27 rpm/V)
  node->declare_parameter("wheel_motor.resistance", 11.1);   // ohm, phase to phase
  node->declare_parameter("wheel_motor.voltage", 24.0);      // V, battery; 0 = no speed limit
  node->declare_parameter("cmd_vel_topic", "/cmd_vel");
  declare_slider(node, "cmd_vel_timeout", 0.5, 0.05, 2.0, "s without /cmd_vel before stopping");
  declare_slider(node, "max_speed", 0.5, 0.05, 2.0, "m/s");
  declare_slider(node, "max_yaw_rate", 2.0, 0.1, 5.0, "rad/s");
  declare_slider(node, "max_accel", 0.5, 0.05, 3.0, "m/s^2, speed command ramp");
  declare_slider(node, "fall_angle", 0.6, 0.1, 1.5, "rad, past this it counts as fallen: wheels off");
  declare_slider(node, "rearm_angle", 0.1, 0.01, 0.5, "rad, upright enough to start balancing");
  declare_slider(node, "rearm_time", 0.5, 0.0, 3.0, "s upright before balancing again after a fall");
  declare_slider(node, "rearm_rate", 0.5, 0.05, 3.0, "rad/s, still enough to start balancing");
  node->declare_parameter("debug_rate", 50.0);
  node->declare_parameter("law", "pid");
  node->declare_parameter("start_powered", true);
  node->declare_parameter("lift.enabled", true);
  declare_slider(node, "jump.crouch_bend", 1.2, 0.2, 1.85, "rad, how deep it crouches before the push");
  declare_slider(node, "jump.crouch_rate", 3.0, 0.5, 10.0, "rad/s, how fast it crouches");
  declare_slider(node, "jump.push_target", -0.4, -0.8, 0.5, "rad, where the hips are told to go: further past 0 = harder push");
  declare_slider(node, "jump.push_end", 0.05, -0.3, 0.6, "rad, legs this straight = take-off");
  declare_slider(node, "jump.push_timeout", 0.5, 0.05, 2.0, "s, give up pushing after this");
  declare_slider(node, "jump.tuck_bend", 0.6, 0.0, 1.85, "rad, legs pulled up right after take-off");
  declare_slider(node, "jump.tuck_time", 0.06, 0.0, 0.5, "s tucked before reaching out to land");
  declare_slider(node, "jump.land_bend", 0.3, 0.0, 1.5, "rad, legs ready for landing");
  declare_slider(node, "jump.touch_error", 0.15, 0.02, 0.8, "rad the legs get pushed in = touch-down");
  declare_slider(node, "jump.flight_timeout", 1.0, 0.1, 3.0, "s, counts as landed after this");
  declare_slider(node, "jump.land_time", 0.5, 0.0, 3.0, "s at land_bend before rising to standing");
  declare_slider(node, "flip.crouch_bend", 1.2, 0.2, 1.85, "rad, crouch before the flip");
  declare_slider(node, "flip.lean", 0.1, 0.0, 0.8, "rad the body tips back before the push");
  declare_slider(node, "flip.lean_timeout", 1.0, 0.1, 3.0, "s, push anyway after this");
  declare_slider(node, "flip.push_target", -0.6, -0.8, 0.5, "rad, where the hips are told to go");
  declare_slider(node, "flip.push_wheel", 0.4, -0.8, 0.8, "N m forward on the wheels during the push: more backspin");
  declare_slider(node, "flip.tuck_bend", 1.85, 0.0, 1.85, "rad, legs tucked while turning");
  declare_slider(node, "flip.air_wheel", 0.0, -0.8, 0.8, "N m on the wheels in the air (+ = more backspin)");
  declare_slider(node, "flip.extend_angle", 4.7, 1.0, 6.3, "rad turned when the legs reach out to land");
  declare_slider(node, "flip.land_bend", 0.3, 0.0, 1.5, "rad, legs ready for landing");
  declare_slider(node, "flip.flight_timeout", 1.2, 0.1, 3.0, "s, counts as landed after this");
  declare_slider(node, "lift.speed", 1.2, 0.3, 5.0, "m/s of one wheel that counts as off the ground");
  declare_slider(node, "lift.time", 0.1, 0.0, 1.0, "s above lift.speed before it counts");
  declare_slider(node, "lift.brake", 0.02, 0.0, 0.2, "N m per rad/s, wheel brake while lifted");
  declare_slider(node, "lift.rearm_time", 0.5, 0.0, 3.0, "s with both wheels under 0.3 m/s before full balancing again");
  node->declare_parameter("legs.enabled", false);
  node->declare_parameter("legs.hip_joints", std::vector<std::string>{
    "left_front_hip_joint", "left_rear_hip_joint", "right_front_hip_joint", "right_rear_hip_joint"});
  node->declare_parameter("legs.bend_signs", std::vector<double>{-1.0, 1.0, -1.0, 1.0});
  declare_slider(node, "legs.rest_bend", 1.85, 0.0, 2.0, "rad, legs folded when resting off");
  declare_slider(node, "legs.start_bend", 0.6, 0.0, 2.0, "rad, crouch at the start and after a fall");
  declare_slider(node, "legs.stand_bend", 0.0, 0.0, 2.0, "rad, standing height (0 = full)");
  declare_slider(node, "legs.rise_delay", 1.0, 0.0, 5.0, "s balancing before rising");
  declare_slider(node, "legs.rise_rate", 0.3, 0.01, 2.0, "rad/s, how fast the legs rise");
  // every known law declares its parameters, so any of them can be picked in the config
  for (const auto & name : {"pid"}) {
    make_law(name)->declare(node, std::string(name) + ".");
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration BalanceController::command_interface_configuration() const
{
  std::vector<std::string> names{left_wheel_ + "/effort", right_wheel_ + "/effort"};
  if (legs_enabled_) {
    for (const auto & j : hip_joints_) {
      names.push_back(j + "/position");
    }
  }
  return {interface_configuration_type::INDIVIDUAL, names};
}

InterfaceConfiguration BalanceController::state_interface_configuration() const
{
  std::vector<std::string> names{
    left_wheel_ + "/velocity", right_wheel_ + "/velocity",
    imu_ + "/orientation.x", imu_ + "/orientation.y", imu_ + "/orientation.z", imu_ + "/orientation.w",
    imu_ + "/angular_velocity.x", imu_ + "/angular_velocity.y", imu_ + "/angular_velocity.z",
    imu_ + "/linear_acceleration.x", imu_ + "/linear_acceleration.y", imu_ + "/linear_acceleration.z"};
  if (legs_enabled_) {
    for (const auto & j : hip_joints_) {
      names.push_back(j + "/position");   // to let the hips go limp when powered off
    }
  }
  return {interface_configuration_type::INDIVIDUAL, names};
}

namespace
{
// parameters that can change while running (ros2 param set), besides the law's own
const std::vector<std::string> LIVE_PARAMS{
  "max_wheel_torque", "cmd_vel_timeout", "max_speed", "max_yaw_rate", "max_accel",
  "fall_angle", "rearm_angle", "rearm_time", "rearm_rate",
  "legs.rest_bend", "legs.start_bend", "legs.stand_bend", "legs.rise_delay", "legs.rise_rate",
  "lift.speed", "lift.time", "lift.brake", "lift.rearm_time",
  "jump.crouch_bend", "jump.crouch_rate", "jump.push_target", "jump.push_end", "jump.push_timeout",
  "jump.tuck_bend", "jump.tuck_time", "jump.land_bend", "jump.touch_error", "jump.flight_timeout",
  "jump.land_time",
  "flip.crouch_bend", "flip.lean", "flip.lean_timeout", "flip.push_target", "flip.push_wheel",
  "flip.tuck_bend", "flip.air_wheel", "flip.extend_angle", "flip.land_bend", "flip.flight_timeout"};
}

void BalanceController::load_live_params()
{
  auto node = get_node();
  max_torque_ = node->get_parameter("max_wheel_torque").as_double();
  cmd_timeout_ = node->get_parameter("cmd_vel_timeout").as_double();
  max_speed_ = node->get_parameter("max_speed").as_double();
  max_yaw_rate_ = node->get_parameter("max_yaw_rate").as_double();
  max_accel_ = node->get_parameter("max_accel").as_double();
  fall_angle_ = node->get_parameter("fall_angle").as_double();
  rearm_angle_ = node->get_parameter("rearm_angle").as_double();
  rearm_time_ = node->get_parameter("rearm_time").as_double();
  rearm_rate_ = node->get_parameter("rearm_rate").as_double();
  rest_bend_ = node->get_parameter("legs.rest_bend").as_double();
  start_bend_ = node->get_parameter("legs.start_bend").as_double();
  stand_bend_ = node->get_parameter("legs.stand_bend").as_double();
  rise_delay_ = node->get_parameter("legs.rise_delay").as_double();
  rise_rate_ = node->get_parameter("legs.rise_rate").as_double();
  lift_speed_ = node->get_parameter("lift.speed").as_double();
  lift_time_ = node->get_parameter("lift.time").as_double();
  lift_brake_ = node->get_parameter("lift.brake").as_double();
  lift_rearm_time_ = node->get_parameter("lift.rearm_time").as_double();
  jump_crouch_bend_ = node->get_parameter("jump.crouch_bend").as_double();
  jump_crouch_rate_ = node->get_parameter("jump.crouch_rate").as_double();
  jump_push_target_ = node->get_parameter("jump.push_target").as_double();
  jump_push_end_ = node->get_parameter("jump.push_end").as_double();
  jump_push_timeout_ = node->get_parameter("jump.push_timeout").as_double();
  jump_tuck_bend_ = node->get_parameter("jump.tuck_bend").as_double();
  jump_tuck_time_ = node->get_parameter("jump.tuck_time").as_double();
  jump_land_bend_ = node->get_parameter("jump.land_bend").as_double();
  jump_touch_error_ = node->get_parameter("jump.touch_error").as_double();
  jump_flight_timeout_ = node->get_parameter("jump.flight_timeout").as_double();
  jump_land_time_ = node->get_parameter("jump.land_time").as_double();
  flip_crouch_bend_ = node->get_parameter("flip.crouch_bend").as_double();
  flip_lean_ = node->get_parameter("flip.lean").as_double();
  flip_lean_timeout_ = node->get_parameter("flip.lean_timeout").as_double();
  flip_push_target_ = node->get_parameter("flip.push_target").as_double();
  flip_push_wheel_ = node->get_parameter("flip.push_wheel").as_double();
  flip_tuck_bend_ = node->get_parameter("flip.tuck_bend").as_double();
  flip_air_wheel_ = node->get_parameter("flip.air_wheel").as_double();
  flip_extend_angle_ = node->get_parameter("flip.extend_angle").as_double();
  flip_land_bend_ = node->get_parameter("flip.land_bend").as_double();
  flip_flight_timeout_ = node->get_parameter("flip.flight_timeout").as_double();
}

std::string BalanceController::check_param(const rclcpp::Parameter & p) const
{
  const std::string & name = p.get_name();
  const std::string law_prefix = law_name_ + ".";
  if (name.rfind(law_prefix, 0) == 0) {
    std::string why = law_ ? law_->check(p, law_prefix) : "";
    if (why.empty() && name == law_prefix + "speed.max_lean" && p.as_double() >= fall_angle_) {
      why = "must be below fall_angle (" + std::to_string(fall_angle_) + ")";
    }
    return why;
  }
  if (std::find(LIVE_PARAMS.begin(), LIVE_PARAMS.end(), name) == LIVE_PARAMS.end()) {
    // other laws' parameters can be set freely: they are only read when that law is picked
    if (name.find('.') != std::string::npos && name.rfind("legs.", 0) != 0) {
      return "";
    }
    return "fixed at startup: change it in the config and relaunch";
  }
  if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return "must be a decimal number (e.g. 1.0, not 1)";
  }
  const double v = p.as_double();
  if (name.rfind("jump.", 0) == 0 || name.rfind("flip.", 0) == 0) {
    return "";   // the slider range is the check
  }
  if (name.rfind("legs.", 0) == 0 && name.find("bend") != std::string::npos) {
    return (v >= 0.0 && v <= 2.0) ? "" : "must be between 0 and 2.0 rad";
  }
  if (name == "rearm_time" || name == "legs.rise_delay" || name == "lift.time" || name == "lift.brake" ||
      name == "lift.rearm_time") {
    return v >= 0.0 ? "" : "must not be negative";
  }
  if (v <= 0.0) {
    return "must be above 0";
  }
  if (name == "fall_angle") {
    const double lean = get_node()->get_parameter(law_prefix + "speed.max_lean").as_double();
    if (v <= lean || v > 1.5) {
      return "must be above speed.max_lean (" + std::to_string(lean) + ") and at most 1.5 rad";
    }
  }
  return "";
}

CallbackReturn BalanceController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  left_wheel_ = node->get_parameter("left_wheel_joint").as_string();
  right_wheel_ = node->get_parameter("right_wheel_joint").as_string();
  imu_ = node->get_parameter("imu_sensor").as_string();
  wheel_radius_ = node->get_parameter("wheel_radius").as_double();
  wheel_kt_ = node->get_parameter("wheel_motor.kt").as_double();
  wheel_resistance_ = node->get_parameter("wheel_motor.resistance").as_double();
  battery_voltage_ = node->get_parameter("wheel_motor.voltage").as_double();
  debug_rate_ = node->get_parameter("debug_rate").as_double();
  law_name_ = node->get_parameter("law").as_string();
  start_powered_ = node->get_parameter("start_powered").as_bool();
  lift_enabled_ = node->get_parameter("lift.enabled").as_bool();
  legs_enabled_ = node->get_parameter("legs.enabled").as_bool();
  hip_joints_ = node->get_parameter("legs.hip_joints").as_string_array();
  bend_signs_ = node->get_parameter("legs.bend_signs").as_double_array();
  load_live_params();
  if (legs_enabled_ && hip_joints_.size() != bend_signs_.size()) {
    RCLCPP_ERROR(node->get_logger(), "legs.hip_joints and legs.bend_signs must have the same length");
    return CallbackReturn::ERROR;
  }

  law_ = make_law(law_name_);
  if (!law_) {
    RCLCPP_ERROR(node->get_logger(), "Unknown balance law '%s' (known: pid)", law_name_.c_str());
    return CallbackReturn::ERROR;
  }
  law_->load(node, law_name_ + ".");

  // live tuning
  param_check_cb_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & p : params) {
        const std::string why = check_param(p);
        if (!why.empty()) {
          result.successful = false;
          result.reason = p.get_name() + ": " + why;
          break;
        }
      }
      return result;
    });
  param_done_cb_ = node->add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> &) { params_dirty_ = true; });

  cmd_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
    node->get_parameter("cmd_vel_topic").as_string(), rclcpp::SystemDefaultsQoS(),
    [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
      Command c;
      c.speed = msg->twist.linear.x;
      c.yaw_rate = msg->twist.angular.z;
      c.seq = ++cmd_seq_;
      cmd_buffer_.writeFromNonRT(c);
    });

  power_srv_ = node->create_service<std_srvs::srv::SetBool>(
    "~/power", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                      std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
      power_request_ = req->data ? 1 : 0;
      res->success = true;
      res->message = req->data ? "powering on" : "powering off";
    });
  jump_srv_ = node->create_service<std_srvs::srv::Trigger>(
    "~/jump", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      jump_request_ = true;
      res->success = true;
      res->message = "jump requested (watch ~/state: it only jumps while balancing at standing height)";
    });
  flip_srv_ = node->create_service<std_srvs::srv::Trigger>(
    "~/flip", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      flip_request_ = true;
      res->success = true;
      res->message = "backflip requested (watch ~/state: only while balancing at standing height)";
    });
  park_srv_ = node->create_service<std_srvs::srv::Trigger>(
    "~/park", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      power_request_ = 2;
      res->success = true;
      res->message = "parking: wheels off, legs folding";
    });

  state_pub_raw_ = node->create_publisher<std_msgs::msg::String>(
    "~/state", rclcpp::QoS(1).transient_local());
  state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::String>>(state_pub_raw_);
  debug_pub_raw_ = node->create_publisher<std_msgs::msg::Float64MultiArray>("~/debug", rclcpp::SystemDefaultsQoS());
  debug_pub_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(debug_pub_raw_);

  RCLCPP_INFO(node->get_logger(), "Balance law: %s", law_name_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn BalanceController::on_activate(const rclcpp_lifecycle::State &)
{
  const size_t hips = legs_enabled_ ? hip_joints_.size() : 0;
  if (command_interfaces_.size() != 2 + hips || state_interfaces_.size() != N_STATE + hips) {
    RCLCPP_ERROR(get_node()->get_logger(), "Wrong number of interfaces");
    return CallbackReturn::ERROR;
  }
  cmd_buffer_.writeFromNonRT(Command{});
  last_seq_ = 0;
  speed_ref_ = 0.0;
  upright_time_ = 0.0;
  has_fallen_ = false;
  power_request_ = -1;
  mode_ = Mode::FALLEN;   // so the message below is published
  if (start_powered_ || !legs_enabled_) {
    set_mode(Mode::WAITING, "waiting for the robot to be upright");
  } else {
    set_mode(Mode::PARK, "parking: legs folded, waiting to rest level");
  }
  write_torques(0.0, 0.0);
  bend_ = mode_ == Mode::PARK ? rest_bend_ : start_bend_;
  balancing_time_ = 0.0;
  write_legs(bend_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn BalanceController::on_deactivate(const rclcpp_lifecycle::State &)
{
  write_torques(0.0, 0.0);
  return CallbackReturn::SUCCESS;
}

void BalanceController::report(const std::string & text)
{
  RCLCPP_INFO(get_node()->get_logger(), "%s", text.c_str());
  if (pending_states_.size() < 16) {
    pending_states_.push_back(text);
  }
}

void BalanceController::set_mode(Mode mode, const std::string & why)
{
  if (mode == mode_) {
    return;
  }
  mode_ = mode;
  jump_ = Jump::NONE;   // any mode change ends a jump
  const char * names[] = {"WAITING", "BALANCING", "FALLEN", "OFF", "PARK", "LIFTED"};
  const std::string text = std::string(names[static_cast<int>(mode)]) + ": " + why;
  RCLCPP_INFO(get_node()->get_logger(), "%s", text.c_str());
  if (pending_states_.size() < 16) {
    pending_states_.push_back(text);
  }
}

double BalanceController::measured_bend() const
{
  double sum = 0.0;
  for (size_t i = 0; i < hip_joints_.size(); ++i) {
    sum += bend_signs_[i] * state_interfaces_[N_STATE + i].get_optional<double>().value_or(bend_signs_[i] * bend_);
  }
  return hip_joints_.empty() ? bend_ : sum / hip_joints_.size();
}

void BalanceController::write_legs(double bend)
{
  if (!legs_enabled_) {
    return;
  }
  for (size_t i = 0; i < hip_joints_.size(); ++i) {
    (void)command_interfaces_[2 + i].set_value(bend_signs_[i] * bend);
  }
}

double BalanceController::wheel_limit(double torque, double omega) const
{
  double cap = max_torque_;
  if (battery_voltage_ > 0.0 && wheel_resistance_ > 0.0) {
    // driving with the spin: the back-EMF eats the voltage, torque drops to 0 at top speed.
    // against the spin (braking): the back-EMF helps, capped by max_wheel_torque
    const double emf = wheel_kt_ * std::abs(omega);
    const double volts = torque * omega > 0.0 ? battery_voltage_ - emf : battery_voltage_ + emf;
    cap = std::min(cap, std::max(0.0, wheel_kt_ * volts / wheel_resistance_));
  }
  return std::clamp(torque, -cap, cap);
}

void BalanceController::write_torques(double left, double right)
{
  (void)command_interfaces_[0].set_value(wheel_limit(left, wheel_vel_[0]));
  (void)command_interfaces_[1].set_value(wheel_limit(right, wheel_vel_[1]));
}

controller_interface::return_type BalanceController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const double dt = std::max(period.seconds(), 1e-4);
  double s[N_STATE];
  for (size_t i = 0; i < N_STATE; ++i) {
    const auto v = state_interfaces_[i].get_optional<double>();
    if (!v) {
      return controller_interface::return_type::OK;   // no fresh data this cycle: keep the last torques
    }
    s[i] = *v;
  }
  wheel_vel_[0] = s[LEFT_VEL];
  wheel_vel_[1] = s[RIGHT_VEL];
  // pitch about y, + = nose down (REP 103)
  const double pitch = std::asin(std::clamp(2.0 * (s[QW] * s[QY] - s[QZ] * s[QX]), -1.0, 1.0));
  const double pitch_rate = s[GY];
  const double yaw_rate = s[GZ];
  // ground speed: wheel spin relative to the body, plus the body's own rotation
  const double speed = wheel_radius_ * (0.5 * (s[LEFT_VEL] + s[RIGHT_VEL]) + pitch_rate);

  // latest /cmd_vel; zero after cmd_vel_timeout without a new one
  const Command cmd = *cmd_buffer_.readFromRT();
  if (cmd.seq != last_seq_) {
    last_seq_ = cmd.seq;
    last_cmd_time_ = time;
  }
  const bool fresh = last_seq_ != 0 && (time - last_cmd_time_).seconds() < cmd_timeout_;
  const double speed_cmd = fresh ? std::clamp(cmd.speed, -max_speed_, max_speed_) : 0.0;
  const double yaw_cmd = fresh ? std::clamp(cmd.yaw_rate, -max_yaw_rate_, max_yaw_rate_) : 0.0;
  speed_ref_ += std::clamp(speed_cmd - speed_ref_, -max_accel_ * dt, max_accel_ * dt);

  // live tuning: a ros2 param set was accepted
  if (params_dirty_.exchange(false)) {
    load_live_params();
    law_->load(get_node(), law_name_ + ".");
    RCLCPP_INFO(get_node()->get_logger(), "parameters updated");
  }

  // power switch
  const int power = power_request_.exchange(-1);
  if (power == 2 && legs_enabled_) {
    upright_time_ = 0.0;
    has_fallen_ = false;
    set_mode(Mode::PARK, "parking: wheels off, legs folded, waiting to rest level");
  } else if (power == 0 && mode_ != Mode::OFF) {
    set_mode(Mode::OFF, "powered off");
  } else if (power == 1 && (mode_ == Mode::OFF || mode_ == Mode::PARK)) {
    upright_time_ = 0.0;
    has_fallen_ = false;
    if (legs_enabled_) {
      bend_ = measured_bend();   // the legs stiffen where they are, then rise from there
    }
    set_mode(Mode::WAITING, "powered on, waiting for the robot to be upright");
  }

  BalanceOutput out;
  switch (mode_) {
    case Mode::OFF:
      break;
    case Mode::LIFTED: {
      if (std::abs(pitch) > fall_angle_) {
        lift_timer_ = 0.0;
        has_fallen_ = true;
        set_mode(Mode::FALLEN, "lifted and tilted past fall_angle, wheels off");
        break;
      }
      // tilt balance only: speed and its command held at 0, so the speed loop adds nothing
      out = law_->update({pitch, pitch_rate, 0.0, yaw_rate, 0.0, 0.0, dt});
      // back on the ground: the wheels can no longer spin freely
      const bool slow = std::max(std::abs(s[LEFT_VEL]), std::abs(s[RIGHT_VEL])) * wheel_radius_ < 0.3;
      lift_timer_ = slow ? lift_timer_ + dt : 0.0;
      if (lift_timer_ >= lift_rearm_time_) {
        lift_timer_ = 0.0;
        law_->reset();
        speed_ref_ = 0.0;
        set_mode(Mode::BALANCING, "back on the ground, balancing");
      }
      break;
    }
    case Mode::PARK: {
      // resting level on wheels and rest feet (start_low.py put it there): let go
      const bool still = std::abs(pitch) < rearm_angle_ && std::abs(pitch_rate) < rearm_rate_;
      upright_time_ = still ? upright_time_ + dt : 0.0;
      if (upright_time_ > 0.5) {
        upright_time_ = 0.0;
        set_mode(Mode::OFF, "powered off, resting (call ~/power to switch on)");
      }
      break;
    }
    case Mode::WAITING:
    case Mode::FALLEN: {
      // upright and still: not just swinging through upright while tumbling
      const bool upright = std::abs(pitch) < rearm_angle_ && std::abs(pitch_rate) < rearm_rate_;
      upright_time_ = upright ? upright_time_ + dt : 0.0;
      if (upright && upright_time_ >= (has_fallen_ ? rearm_time_ : 0.0)) {
        law_->reset();
        speed_ref_ = 0.0;
        set_mode(Mode::BALANCING, "upright, balancing");
      } else if (mode_ == Mode::FALLEN && std::abs(pitch) < fall_angle_) {
        set_mode(Mode::WAITING, "waiting for the robot to be upright");
      }
      break;
    }
    case Mode::BALANCING:
      if (std::abs(pitch) > fall_angle_ &&
          !(flip_ && (jump_ == Jump::LEAN || jump_ == Jump::PUSH || jump_ == Jump::FLIGHT))) {
        upright_time_ = 0.0;
        has_fallen_ = true;
        set_mode(Mode::FALLEN, "tilted past fall_angle, wheels off");
        break;
      }
      // off the ground: a wheel spins faster than the robot can drive (not during a jump)
      if (lift_enabled_ && jump_ == Jump::NONE) {
        const bool fast = std::max(std::abs(s[LEFT_VEL]), std::abs(s[RIGHT_VEL])) * wheel_radius_ > lift_speed_;
        lift_timer_ = fast ? lift_timer_ + dt : 0.0;
        if (lift_timer_ > lift_time_) {
          lift_timer_ = 0.0;
          law_->reset();
          speed_ref_ = 0.0;
          set_mode(Mode::LIFTED, "wheels off the ground: braking, waiting to be set down");
          break;
        }
      }
      if (flip_ && jump_ == Jump::LEAN) {
        // aim for a backwards lean: the law sees the robot as further forward than it is
        out = law_->update({pitch + flip_lean_, pitch_rate, 0.0, yaw_rate, 0.0, 0.0, dt});
      } else if (jump_ == Jump::FLIGHT || jump_ == Jump::LAND) {
        // in the air / just landed: tilt only (no speed loop to wind up while the wheels are free)
        out = law_->update({pitch, pitch_rate, 0.0, yaw_rate, 0.0, 0.0, dt});
      } else {
        out = law_->update({pitch, pitch_rate, speed, yaw_rate, speed_ref_, yaw_cmd, dt});
      }
      break;
  }
  if (mode_ == Mode::BALANCING) {
    write_torques(out.left_torque, out.right_torque);
    balancing_time_ += dt;
    jump_clock_ += dt;
    const bool want_jump = jump_request_.exchange(false), want_flip = flip_request_.exchange(false);
    if (want_jump || want_flip) {
      const char * what = want_flip ? "flip" : "jump";
      if (!legs_enabled_ || jump_ != Jump::NONE || balancing_time_ < rise_delay_ ||
          std::abs(measured_bend() - stand_bend_) > 0.1) {
        report(std::string("BALANCING: ") + what + " refused: only while balancing at standing height");
      } else {
        flip_ = want_flip;
        jump_ = Jump::CROUCH;
        jump_time_ = 0.0;
        turned_ = 0.0;
        report(std::string("BALANCING: ") + what + ": crouch");
      }
    }
    if (jump_ == Jump::NONE) {
      // legs: stay low for rise_delay, then straighten towards stand_bend
      if (balancing_time_ > rise_delay_) {
        bend_ += std::clamp(stand_bend_ - bend_, -rise_rate_ * dt, rise_rate_ * dt);
      }
    } else {
      jump_time_ += dt;
      const double q = measured_bend();
      switch (jump_) {
        case Jump::CROUCH: {
          const double target = flip_ ? flip_crouch_bend_ : jump_crouch_bend_;
          bend_ += std::clamp(target - bend_, -jump_crouch_rate_ * dt, jump_crouch_rate_ * dt);
          if ((std::abs(bend_ - target) < 1e-6 && std::abs(q - target) < 0.08) || jump_time_ > 2.0) {
            jump_ = flip_ ? Jump::LEAN : Jump::PUSH;
            jump_time_ = 0.0;
            report(flip_ ? "BALANCING: flip: lean back" : "BALANCING: jump: push");
          }
          break;
        }
        case Jump::LEAN:
          turned_ += pitch_rate * dt;
          if (pitch < -flip_lean_ + 0.03 || jump_time_ > flip_lean_timeout_) {
            jump_ = Jump::PUSH;
            jump_time_ = 0.0;
            report("BALANCING: flip: push");
          }
          break;
        case Jump::PUSH:
          if (flip_) {
            turned_ += pitch_rate * dt;
            write_torques(flip_push_wheel_, flip_push_wheel_);
          }
          bend_ = flip_ ? flip_push_target_ : jump_push_target_;
          if (q <= jump_push_end_ || jump_time_ > jump_push_timeout_) {
            jump_ = Jump::FLIGHT;
            jump_time_ = 0.0;
            flight_start_ = jump_clock_;
            free_fall_ = 0.0;
            land_armed_ = false;
            law_->reset();
            report(flip_ ? "BALANCING: flip: take-off" : "BALANCING: jump: take-off");
          }
          break;
        case Jump::FLIGHT: {
          // truly airborne: the accelerometer reads about 0 g in free fall
          if (std::sqrt(s[AX] * s[AX] + s[AY] * s[AY] + s[AZ] * s[AZ]) < 3.0) {
            free_fall_ += dt;
          }
          double land_bend = jump_land_bend_;
          bool reach_out = jump_time_ >= jump_tuck_time_;
          if (flip_) {
            turned_ += pitch_rate * dt;
            write_torques(flip_air_wheel_, flip_air_wheel_);
            land_bend = flip_land_bend_;
            reach_out = std::abs(turned_) >= flip_extend_angle_;
            bend_ = reach_out ? flip_land_bend_ : flip_tuck_bend_;
          } else {
            bend_ = reach_out ? jump_land_bend_ : jump_tuck_bend_;
          }
          if (reach_out && std::abs(q - land_bend) < 0.08) {
            land_armed_ = true;   // legs out and ready: from now on a push-in is the ground
          }
          const bool touch = land_armed_ && q - land_bend > jump_touch_error_;
          if (touch || jump_time_ > (flip_ ? flip_flight_timeout_ : jump_flight_timeout_)) {
            // height from the time in free fall: up and down take equal time, h = g t^2 / 8
            const double t = free_fall_;
            char text[200];
            if (flip_) {
              std::snprintf(text, sizeof(text), "BALANCING: flip: landed%s, %.0f ms in the air, turned %.0f deg",
                            touch ? "" : " (flight_timeout)", t * 1000.0, -turned_ * 180.0 / M_PI);
            } else {
              std::snprintf(text, sizeof(text), "BALANCING: jump: landed%s, %.0f ms in the air, about %.1f cm up",
                            touch ? "" : " (flight_timeout)", t * 1000.0, 9.81 * t * t / 8.0 * 100.0);
            }
            report(text);
            jump_ = Jump::LAND;
            jump_time_ = 0.0;
          }
          break;
        }
        case Jump::LAND:
          bend_ = flip_ ? flip_land_bend_ : jump_land_bend_;
          if (jump_time_ > jump_land_time_) {
            law_->reset();
            speed_ref_ = 0.0;
            jump_ = Jump::NONE;
            report(flip_ ? "BALANCING: flip done, rising" : "BALANCING: jump done, rising");
          }
          break;
        case Jump::NONE:
          break;
      }
    }
  } else {
    write_torques(0.0, 0.0);
    balancing_time_ = 0.0;
    if (mode_ == Mode::PARK) {
      bend_ = rest_bend_;
    } else if (has_fallen_) {
      bend_ = start_bend_;   // crouch: safer after a fall
    }                        // else: hold where the legs were (start, or just powered on)
  }
  if (mode_ == Mode::LIFTED) {
    // tilt balance, plus a brake against the wheels' spin (like shorting a motor)
    write_torques(out.left_torque - lift_brake_ * s[LEFT_VEL], out.right_torque - lift_brake_ * s[RIGHT_VEL]);
  }
  if (mode_ == Mode::OFF) {
    // limp: each hip is told to stay where it is, so the motor only damps (like a switched-off
    // motor being back-driven)
    for (size_t i = 0; legs_enabled_ && i < hip_joints_.size(); ++i) {
      const auto q = state_interfaces_[N_STATE + i].get_optional<double>();
      if (q) {
        (void)command_interfaces_[2 + i].set_value(*q);
      }
    }
  } else {
    write_legs(bend_);
  }

  if (!pending_states_.empty() && state_pub_->trylock()) {
    state_pub_->msg_.data = pending_states_.front();
    state_pub_->unlockAndPublish();
    pending_states_.pop_front();
  }
  debug_elapsed_ += dt;
  if (debug_rate_ > 0.0 && debug_elapsed_ >= 1.0 / debug_rate_ && debug_pub_->trylock()) {
    debug_elapsed_ = 0.0;
    debug_pub_->msg_.data = {pitch, out.pitch_target, speed, speed_ref_, yaw_rate, yaw_cmd,
                             out.left_torque, out.right_torque, bend_};
    debug_pub_->unlockAndPublish();
  }
  return controller_interface::return_type::OK;
}

}  // namespace aze_balance_controller

PLUGINLIB_EXPORT_CLASS(aze_balance_controller::BalanceController, controller_interface::ControllerInterface)
