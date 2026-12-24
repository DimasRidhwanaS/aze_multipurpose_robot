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
  node->declare_parameter(p + "speed.kp", 0.0);
  node->declare_parameter(p + "speed.ki", 0.0);
  node->declare_parameter(p + "speed.i_max", 0.1);
  node->declare_parameter(p + "speed.max_lean", 0.15);
  node->declare_parameter(p + "speed.filter", 0.05);
  node->declare_parameter(p + "tilt.kp", 0.0);
  node->declare_parameter(p + "tilt.kd", 0.0);
  node->declare_parameter(p + "tilt.balance_pitch", 0.0);
  node->declare_parameter(p + "yaw.kp", 0.0);
  node->declare_parameter(p + "yaw.ki", 0.0);
  node->declare_parameter(p + "yaw.i_max", 0.2);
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
