// A balance law: turns the robot's tilt and speed into wheel torques.
//
// To add a law (e.g. LQR):
//   1. write laws/<name>_law.hpp/.cpp, a class derived from BalanceLaw
//   2. add it to make_law() in src/laws/law_factory.cpp
//   3. select it with `law: <name>` and put its gains under `<name>:` in the config
// The controller around it (interfaces, /cmd_vel, fall detection) stays the same.
#pragma once

#include <memory>
#include <string>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace aze_balance_controller
{

struct BalanceInput
{
  double pitch;       // rad, + = leaning forward (nose down)
  double pitch_rate;  // rad/s
  double speed;       // m/s forward, over the ground
  double yaw_rate;    // rad/s, + = turning left
  double speed_cmd;   // m/s, from /cmd_vel
  double yaw_rate_cmd;  // rad/s, from /cmd_vel
  double dt;          // s since the last update
};

struct BalanceOutput
{
  double left_torque = 0.0;   // N m, + rolls the robot forward
  double right_torque = 0.0;
  double pitch_target = 0.0;  // rad, for plotting (laws without one leave it 0)
};

// Declare a tunable number with a range: rqt_reconfigure shows it as a slider, and values
// outside [lo, hi] are refused.
inline void declare_slider(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & name,
  double value, double lo, double hi, const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = description;
  rcl_interfaces::msg::FloatingPointRange range;
  range.from_value = lo;
  range.to_value = hi;
  range.step = 0.0;
  d.floating_point_range.push_back(range);
  node->declare_parameter(name, value, d);
}

class BalanceLaw
{
public:
  virtual ~BalanceLaw() = default;
  // declare this law's parameters under `prefix` (e.g. "pid."), called once at init
  virtual void declare(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & prefix) = 0;
  // is this new value for one of the law's parameters acceptable? "" = yes, else why not.
  // Called before a live change (ros2 param set) is applied.
  virtual std::string check(const rclcpp::Parameter & param, const std::string & prefix) const
  {
    (void)param;
    (void)prefix;
    return "";
  }
  // read the parameters, called on configure and after every accepted live change
  // (only gains change: integrators and filters keep their state)
  virtual void load(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & prefix) = 0;
  // clear integrators etc., called whenever balancing (re)starts
  virtual void reset() = 0;
  virtual BalanceOutput update(const BalanceInput & in) = 0;
};

// the known laws; returns nullptr for an unknown name
std::unique_ptr<BalanceLaw> make_law(const std::string & name);

}  // namespace aze_balance_controller
