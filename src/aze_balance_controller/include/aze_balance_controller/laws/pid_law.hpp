// Cascaded PID balance law.
//
//   speed loop (PI):  speed error      -> target lean      (lean forward to speed up)
//   tilt loop  (PD):  lean - target    -> wheel torque     (drive under the body)
//   yaw loop   (PI):  turn-rate error  -> torque difference between the wheels
#pragma once

#include "aze_balance_controller/laws/balance_law.hpp"

namespace aze_balance_controller
{

class PidLaw : public BalanceLaw
{
public:
  void declare(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & prefix) override;
  std::string check(const rclcpp::Parameter & param, const std::string & prefix) const override;
  void load(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & prefix) override;
  void reset() override;
  BalanceOutput update(const BalanceInput & in) override;

private:
  // gains (see config/balance_controller.yaml)
  double speed_kp_ = 0.0, speed_ki_ = 0.0, speed_i_max_ = 0.0, max_lean_ = 0.0, speed_filter_ = 0.0;
  double tilt_kp_ = 0.0, tilt_kd_ = 0.0, balance_pitch_ = 0.0;
  double yaw_kp_ = 0.0, yaw_ki_ = 0.0, yaw_i_max_ = 0.0;
  // state
  double speed_i_ = 0.0, yaw_i_ = 0.0, speed_filtered_ = 0.0;
};

}  // namespace aze_balance_controller
