#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "brainco_hand_driver/brainco_hand_api.hpp"
#include "logger_macros.hpp"

namespace brainco_hand_driver
{

/// A Revo 2 hand as a ros2_control system.
///
/// A damaged or missing answer of the hand never stops it: the question is asked again, and until an
/// answer comes the last values stay. Besides position and velocity each joint has the state
/// interfaces `current` (A, positive closing) and `motor_state` (0 idle, 1 running, 2 stalled, 3 turbo).
///
/// On a hand with capacitive touch sensors every reading of them is a message on `touch`, stamped with
/// the time of the reading. Each fingertip is an entry `<side>_<finger>_touch` with `normal_force` and
/// `tangential_force` (N), `tangential_direction` (rad, clockwise from the direction towards the
/// fingertip, NaN without one), `proximity` (no unit) and `status` (high byte: counts the sensor's
/// updates, low byte: its error flags).
class BraincoHandHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(BraincoHandHardware)

  auto on_init(const hardware_interface::HardwareInfo & info)
    -> hardware_interface::CallbackReturn override;
  auto on_configure(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_cleanup(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_activate(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_deactivate(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto export_state_interfaces() -> std::vector<hardware_interface::StateInterface> override;
  auto export_command_interfaces() -> std::vector<hardware_interface::CommandInterface> override;
  auto read(const rclcpp::Time & time, const rclcpp::Duration & period)
    -> hardware_interface::return_type override;
  auto write(const rclcpp::Time & time, const rclcpp::Duration & period)
    -> hardware_interface::return_type override;

private:
  struct DriverConfig
  {
    static constexpr uint16_t kDefaultDurationMs{10};
    static constexpr double kDefaultPositionMin{0.0};
    static constexpr double kDefaultPositionMax{1000.0};

    BraincoHandApi::DriverConfig transport{};
    uint16_t ctrl_param_duration_ms{kDefaultDurationMs};
    double position_command_scale{1.0};
    double position_state_scale{1.0};
    double velocity_state_scale{1.0};
    double position_device_min{kDefaultPositionMin};
    double position_device_max{kDefaultPositionMax};
  };

  auto init_parameters(const hardware_interface::HardwareInfo & info)
    -> hardware_interface::CallbackReturn;
  auto close_connection() -> void;
  auto open_connection() -> bool;
  auto ensure_physical_unit_mode() -> bool;
  auto read_motor_state() -> hardware_interface::return_type;
  auto open_touch_topic() -> void;
  /// Reads and publishes the touch sensors when their next reading is due.
  auto read_touch_state() -> void;
  /// Takes the hand back once it answers again. Its fingers stay where they are unless a command came
  /// after the hand was lost.
  auto recover() -> void;
  auto report_damaged_answers() -> void;
  /// Calls `request` again while it gives nothing, unless the hand did not answer at all.
  template <typename Request>
  auto ask(Request request) -> decltype(request());
  auto validate_joints() const -> hardware_interface::CallbackReturn;
  static auto parse_log_level(const std::string & level_str) -> BraincoLogLevel;
  static auto parse_bool(const std::string & value, bool default_value) -> bool;
  auto get_parameter(const std::string & key, const std::string & default_value) const
    -> std::string;

  DriverConfig config_{};
  std::optional<BraincoHandApi::ConnectionInfo> resolved_connection_;
  BraincoHandApi api_{};
  bool is_active_{false};

  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_commands_;
  std::vector<double> hw_currents_;
  std::vector<double> hw_motor_states_;
  std::vector<std::string> joint_names_;

  using Clock = std::chrono::steady_clock;
  using TouchMessage = control_msgs::msg::DynamicJointState;
  rclcpp::Node::SharedPtr touch_node_;
  std::unique_ptr<realtime_tools::RealtimePublisher<TouchMessage>> touch_publisher_;
  bool reads_touch_{false};
  int touch_timeouts_{0};
  Clock::time_point touch_due_{};

  bool is_lost_{false};
  Clock::time_point last_answer_{};
  /// The command in force when the hand was lost, and the positions sent in its place.
  std::optional<std::vector<double>> stale_command_;
  std::vector<double> held_positions_;

  uint32_t asked_{0};
  uint32_t asked_again_{0};
  Clock::time_point report_due_{};
};

}  // namespace brainco_hand_driver
