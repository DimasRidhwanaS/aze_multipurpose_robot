// BalanceController: keeps a two-wheeled robot upright and drives it from /cmd_vel.
//
// Runs inside ros2_control (1 kHz in MuJoCo). Reads the IMU and the wheel speeds, commands
// the wheel torques. With legs.enabled it also sets the leg bend (all four hips, position):
// crouched (start_bend) while not balancing, then after rise_delay of balancing it straightens
// to stand_bend at rise_rate. So the robot starts low and rises while it balances.
//
//   WAITING   torque off, until the robot is upright and still (|pitch| < rearm_angle,
//             |pitch rate| < rearm_rate): at once on start,
//             held there for rearm_time after a fall
//   BALANCING the balance law runs
//   FALLEN    |pitch| > fall_angle: torque off at once, then back to WAITING
//   OFF       powered off: wheels off, hips limp (they follow where the legs are pushed)
//   LIFTED    a wheel spins faster than lift.speed for lift.time (off the ground: nothing to push
//             against). Keeps balancing the tilt, so it lands balancing, but without the speed
//             loop (no stored-up correction to shoot off with) and with the wheels braked.
//             Back to BALANCING once both wheels are under 0.3 m/s for lift.rearm_time
//   PARK      start with start_powered: false: legs held folded at legs.rest_bend until the robot
//             rests level (on wheels and rest feet), then OFF
//   Power on from OFF/PARK: balancing starts and the legs rise from where they are.
//
// Jump: service ~/jump (std_srvs/Trigger), only while BALANCING at standing height. Stays in
// BALANCING (balance never stops) and runs a sequence driven by what the legs feel:
//   CROUCH  legs fold to jump.crouch_bend at jump.crouch_rate
//   PUSH    hips told to go past straight (jump.push_target): full motor torque, until the legs
//           are straight (jump.push_end) = take-off
//   FLIGHT  legs tuck (jump.tuck_bend) for jump.tuck_time, then reach out to jump.land_bend;
//           wheels keep the body level (tilt only, no speed loop). Touch-down = the legs get
//           pushed jump.touch_error further in than commanded
//   LAND    hold jump.land_bend for jump.land_time (soft: the hip spring), then rise to standing
// Each step is reported on ~/state ("BALANCING: jump: ...") with the flight time and height.
// Backflip: service ~/flip (std_srvs/Trigger), same rules as the jump. The same sequence with:
//   LEAN    after the crouch, the wheels tip the body back by flip.lean (balance aims there)
//   PUSH    the push passes in front of the centre of weight, plus flip.push_wheel N m forward
//           on the wheels: it leaves the ground spinning backwards
//   FLIGHT  legs tucked (flip.tuck_bend); the turn is counted from the gyro (the tilt reading
//           breaks upside down). At flip.extend_angle turned, the legs reach out to land
//   The fall check is off from LEAN to touch-down. Reported: degrees turned in the air.
// Power: service ~/power (std_srvs/SetBool). ~/park (std_srvs/Trigger): wheels off, legs fold to
// rest_bend, PARK (for a restart: then start_low.py puts it back on the floor).
// Power: start_powered: false starts OFF, like a robot
// that has just been switched on at the wall but not energized.
//
// Topics: <cmd_vel_topic> (TwistStamped in), ~/state (String), ~/debug (Float64MultiArray:
//   pitch, pitch_target, speed, speed_cmd, yaw_rate, yaw_rate_cmd, left_torque, right_torque, leg_bend)
#pragma once

#include <atomic>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "aze_balance_controller/laws/balance_law.hpp"
#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace aze_balance_controller
{

class BalanceController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class Mode { WAITING, BALANCING, FALLEN, OFF, PARK, LIFTED };
  enum class Jump { NONE, CROUCH, LEAN, PUSH, FLIGHT, LAND };
  struct Command { double speed = 0.0, yaw_rate = 0.0; unsigned long seq = 0; };

  void set_mode(Mode mode, const std::string & why);
  void write_torques(double left, double right);
  void write_legs(double bend);
  double measured_bend() const;

  // parameters
  std::string left_wheel_, right_wheel_, imu_;
  double wheel_radius_ = 0.05, max_torque_ = 0.8;
  double cmd_timeout_ = 0.5, max_speed_ = 0.5, max_yaw_rate_ = 2.0, max_accel_ = 0.5;
  double fall_angle_ = 0.6, rearm_angle_ = 0.1, rearm_time_ = 0.5, rearm_rate_ = 0.5, debug_rate_ = 50.0;
  std::string law_name_;
  // legs
  bool legs_enabled_ = false;
  std::vector<std::string> hip_joints_;
  std::vector<double> bend_signs_;
  double rest_bend_ = 1.85, start_bend_ = 0.6, stand_bend_ = 0.0, rise_delay_ = 1.0, rise_rate_ = 0.3;
  double bend_ = 0.0, balancing_time_ = 0.0;
  // power
  bool start_powered_ = true;
  std::atomic<int> power_request_{-1};   // -1 none, 0 off, 1 on, 2 park (from the service threads)
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr park_srv_;
  // jump
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr jump_srv_;
  std::atomic<bool> jump_request_{false};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr flip_srv_;
  std::atomic<bool> flip_request_{false};
  bool flip_ = false;
  double turned_ = 0.0;   // rad, gyro-integrated since the lean started (- = backwards)
  double flip_crouch_bend_ = 1.2, flip_lean_ = 0.1, flip_lean_timeout_ = 1.0, flip_push_target_ = -0.6,
    flip_push_wheel_ = 0.4, flip_tuck_bend_ = 1.85, flip_air_wheel_ = 0.0, flip_extend_angle_ = 4.7,
    flip_land_bend_ = 0.3, flip_flight_timeout_ = 1.2;
  Jump jump_ = Jump::NONE;
  double jump_time_ = 0.0, flight_start_ = 0.0, jump_clock_ = 0.0, free_fall_ = 0.0;
  bool land_armed_ = false;
  double jump_crouch_bend_ = 1.2, jump_crouch_rate_ = 3.0, jump_push_target_ = -0.4, jump_push_end_ = 0.05,
    jump_push_timeout_ = 0.5, jump_tuck_bend_ = 0.6, jump_tuck_time_ = 0.06, jump_land_bend_ = 0.3,
    jump_touch_error_ = 0.15, jump_flight_timeout_ = 1.0, jump_land_time_ = 0.5;
  void report(const std::string & text);
  // wheel motor: what it can deliver at this speed (battery voltage minus back-EMF)
  double wheel_kt_ = 0.354, wheel_resistance_ = 11.1, battery_voltage_ = 24.0;
  double wheel_vel_[2] = {0.0, 0.0};
  double wheel_limit(double torque, double omega) const;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr power_srv_;
  // live tuning: ros2 param set checks the value (check_param), then update() reloads
  std::atomic<bool> params_dirty_{false};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_check_cb_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr param_done_cb_;
  void load_live_params();
  std::string check_param(const rclcpp::Parameter & param) const;
  std::unique_ptr<BalanceLaw> law_;

  // /cmd_vel from a normal thread to the control loop
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  realtime_tools::RealtimeBuffer<Command> cmd_buffer_;
  std::atomic<unsigned long> cmd_seq_{0};
  unsigned long last_seq_ = 0;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  double speed_ref_ = 0.0;   // ramped speed command

  // outputs
  std::shared_ptr<rclcpp::Publisher<std_msgs::msg::String>> state_pub_raw_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::String>> state_pub_;
  std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>> debug_pub_raw_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>> debug_pub_;
  double debug_elapsed_ = 0.0;

  Mode mode_ = Mode::WAITING;
  double upright_time_ = 0.0;
  // lifted (wheels off the ground)
  bool lift_enabled_ = true;
  double lift_speed_ = 1.2, lift_time_ = 0.1, lift_brake_ = 0.02, lift_rearm_time_ = 0.5, lift_timer_ = 0.0;
  bool has_fallen_ = false;   // since activation: then rearming needs rearm_time upright
  std::deque<std::string> pending_states_;   // every mode change, published in order
};

}  // namespace aze_balance_controller
