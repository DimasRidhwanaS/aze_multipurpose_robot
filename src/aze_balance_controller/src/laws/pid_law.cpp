#include "aze_balance_controller/laws/pid_law.hpp"

#include <algorithm>
#include <cmath>

namespace aze_balance_controller
{

namespace
{
double clamp(double v, double limit) { return std::clamp(v, -limit, limit); }
}

void PidLaw::declare(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & p)
{
  // slider ranges in rqt_reconfigure (values outside are refused)
  declare_slider(node, p + "speed.kp", 0.0, 0.0, 1.0, "rad of lean per m/s of speed error");
  declare_slider(node, p + "speed.ki", 0.0, 0.0, 1.0, "rad of lean per m of accumulated speed error");
  declare_slider(node, p + "speed.i_max", 0.1, 0.0, 0.3, "rad, limit of the integral part");
  declare_slider(node, p + "speed.max_lean", 0.15, 0.01, 0.5, "rad, most the speed loop may lean the robot");
  declare_slider(node, p + "speed.filter", 0.05, 0.0, 0.5, "s, low-pass on the measured speed");
  declare_slider(node, p + "tilt.kp", 0.0, 0.0, 20.0, "N m per rad of tilt error");
  declare_slider(node, p + "tilt.kd", 0.0, 0.0, 2.0, "N m per rad/s of tilt rate");
  declare_slider(node, p + "tilt.balance_pitch", 0.0, -0.3, 0.3, "rad, pitch where it balances (centre of mass offset)");
  declare_slider(node, p + "yaw.kp", 0.0, 0.0, 0.5, "N m per rad/s of turn error");
  declare_slider(node, p + "yaw.ki", 0.0, 0.0, 0.5, "N m per rad of accumulated turn error");
  declare_slider(node, p + "yaw.i_max", 0.2, 0.0, 0.5, "N m, limit of the integral part");
}

std::string PidLaw::check(const rclcpp::Parameter & param, const std::string & p) const
{
  if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return "must be a decimal number (e.g. 6.0, not 6)";
  }
  const std::string name = param.get_name().substr(p.size());
  const double v = param.as_double();
  if (name == "tilt.balance_pitch") {
    return std::abs(v) <= 0.3 ? "" : "must be within +-0.3 rad";
  }
  if (v < 0.0) {
    return "must not be negative";
  }
  if (name == "speed.max_lean" && (v <= 0.0 || v > 0.5)) {
    return "must be above 0 and at most 0.5 rad";
  }
  if (name == "speed.filter" && v > 1.0) {
    return "must be at most 1.0 s";
  }
  return "";
}

void PidLaw::load(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & p)
{
  speed_kp_ = node->get_parameter(p + "speed.kp").as_double();
  speed_ki_ = node->get_parameter(p + "speed.ki").as_double();
  speed_i_max_ = node->get_parameter(p + "speed.i_max").as_double();
  max_lean_ = node->get_parameter(p + "speed.max_lean").as_double();
  speed_filter_ = node->get_parameter(p + "speed.filter").as_double();
  tilt_kp_ = node->get_parameter(p + "tilt.kp").as_double();
  tilt_kd_ = node->get_parameter(p + "tilt.kd").as_double();
  balance_pitch_ = node->get_parameter(p + "tilt.balance_pitch").as_double();
  yaw_kp_ = node->get_parameter(p + "yaw.kp").as_double();
  yaw_ki_ = node->get_parameter(p + "yaw.ki").as_double();
  yaw_i_max_ = node->get_parameter(p + "yaw.i_max").as_double();
}

void PidLaw::reset()
{
  speed_i_ = 0.0;
  yaw_i_ = 0.0;
  speed_filtered_ = 0.0;
}

BalanceOutput PidLaw::update(const BalanceInput & in)
{
  BalanceOutput out;
  // wheel speed is noisy (it moves with every balancing correction): low-pass it
  const double a = speed_filter_ > 0.0 ? std::min(1.0, in.dt / speed_filter_) : 1.0;
  speed_filtered_ += a * (in.speed - speed_filtered_);

  // speed loop: too slow -> lean forward
  const double speed_err = in.speed_cmd - speed_filtered_;
  speed_i_ = clamp(speed_i_ + speed_ki_ * speed_err * in.dt, speed_i_max_);
  out.pitch_target = balance_pitch_ + clamp(speed_kp_ * speed_err + speed_i_, max_lean_);

  // tilt loop: leaning forward of the target -> drive the wheels forward, under the body
  const double drive = tilt_kp_ * (in.pitch - out.pitch_target) + tilt_kd_ * in.pitch_rate;

  // yaw loop: turning too slowly to the left -> right wheel forward, left wheel back
  const double yaw_err = in.yaw_rate_cmd - in.yaw_rate;
  yaw_i_ = clamp(yaw_i_ + yaw_ki_ * yaw_err * in.dt, yaw_i_max_);
  const double turn = yaw_kp_ * yaw_err + yaw_i_;

  out.left_torque = drive - turn;
  out.right_torque = drive + turn;
  return out;
}

}  // namespace aze_balance_controller
