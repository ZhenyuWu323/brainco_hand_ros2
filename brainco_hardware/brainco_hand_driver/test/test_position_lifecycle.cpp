// Copyright (c) 2026 BrainCo
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "brainco_hand_driver/brainco_hand_hardware.hpp"

namespace brainco_hand_driver
{
namespace
{
struct TestTransport
{
  bool opened{false};
  bool physical_mode{true};
  bool feedback_ready{true};
  int damaged_answers{0};  // This many of the next answers are lost.
  size_t reads{0};
  bool touch_ready{true};
  std::array<uint16_t, BraincoHandApi::kFingerCount> feedback{{12, 34, 56, 78, 90, 23}};
  std::array<uint16_t, BraincoHandApi::kFingerCount> last_command{};
  size_t writes{0};
};

TestTransport transport;
}  // namespace

// Link the production lifecycle implementation against an in-memory transport.
struct BraincoHandApi::Impl {};
BraincoHandApi::BraincoHandApi() = default;
BraincoHandApi::~BraincoHandApi() = default;
void BraincoHandApi::configure(const DriverConfig &) {}
bool BraincoHandApi::open() { transport.opened = true; return true; }
bool BraincoHandApi::is_open() const { return transport.opened; }
void BraincoHandApi::close() { transport.opened = false; }
std::string brainco_log_level_to_string(BraincoLogLevel) { return "info"; }
std::optional<BraincoHandApi::ConnectionInfo> BraincoHandApi::resolved_connection() const
{
  return std::nullopt;
}
bool BraincoHandApi::fetch_device_info(uint8_t, DeviceInfoData & info) const
{
  info.has_touch = true;
  return true;
}
std::optional<BraincoHandApi::TouchStatus> BraincoHandApi::get_touch_status(uint8_t) const
{
  if (!transport.touch_ready) {
    return std::nullopt;
  }
  TouchStatus status{};
  status.normal_forces = {0, 345, 0, 0, 12};
  status.tangential_directions = {65535, 90, 65535, 65535, 0};
  status.proximities[1] = 4830000;
  status.states[1] = 0x2A00;
  return status;
}
bool BraincoHandApi::ensure_physical_unit_mode(uint8_t) { return transport.physical_mode; }
std::optional<BraincoHandApi::MotorStatus> BraincoHandApi::get_motor_status(uint8_t) const
{
  ++transport.reads;
  if (!transport.feedback_ready || transport.damaged_answers-- > 0) {
    return std::nullopt;
  }
  MotorStatus status{};
  status.positions = transport.feedback;
  status.currents[1] = -99;
  status.states[1] = 2;
  return status;
}

bool BraincoHandApi::set_finger_positions_and_durations(
  uint8_t, const uint16_t * positions, const uint16_t *, size_t count)
{
  if (count != transport.last_command.size()) {
    return false;
  }
  std::copy_n(positions, count, transport.last_command.begin());
  ++transport.writes;
  return true;
}

namespace
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class PositionLifecycle : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    transport = TestTransport{};
    info.hardware_parameters["position_state_scale"] = "0.01";
    info.hardware_parameters["position_command_scale"] = "100";
    for (size_t i = 0; i < BraincoHandApi::kFingerCount; ++i) {
      hardware_interface::ComponentInfo joint;
      joint.name = "finger_" + std::to_string(i);
      hardware_interface::InterfaceInfo position;
      position.name = hardware_interface::HW_IF_POSITION;
      hardware_interface::InterfaceInfo velocity;
      velocity.name = hardware_interface::HW_IF_VELOCITY;
      joint.state_interfaces = {position, velocity};
      joint.command_interfaces = {position};
      info.joints.push_back(joint);
    }
  }

  void configure()
  {
    ASSERT_EQ(hand.on_init(info), CallbackReturn::SUCCESS);
    ASSERT_EQ(hand.on_configure(lifecycle_state), CallbackReturn::SUCCESS);
  }

  return_type read()
  {
    return hand.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
  }

  return_type write()
  {
    return hand.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
  }

  hardware_interface::HardwareInfo info;
  BraincoHandHardware hand;
  rclcpp_lifecycle::State lifecycle_state;
};

TEST_F(PositionLifecycle, RechecksModeAndFeedbackAfterFailedActivation)
{
  configure();
  transport.physical_mode = false;
  EXPECT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::ERROR);
  write();
  transport.physical_mode = true;
  transport.feedback_ready = false;
  EXPECT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::ERROR);
  write();
  EXPECT_EQ(transport.writes, 0u);

  transport.feedback_ready = true;
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command, transport.feedback);
  EXPECT_EQ(hand.on_deactivate(lifecycle_state), CallbackReturn::SUCCESS);
  transport.feedback.fill(350);
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command, transport.feedback);
}

TEST_F(PositionLifecycle, KeepsExplicitUnitOverrideAndSkipsNonFiniteCommands)
{
  info.hardware_parameters["ensure_physical_mode"] = "false";
  configure();
  transport.physical_mode = false;
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  auto commands = hand.export_command_interfaces();
  commands[2].set_value(std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.writes, 0u);
  commands[2].set_value(0.75);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command[2], 75u);
}

TEST_F(PositionLifecycle, AsksAgainAfterDamagedAnswers)
{
  configure();
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  auto states = hand.export_state_interfaces();
  transport.feedback.fill(500);
  transport.damaged_answers = 2;
  transport.reads = 0;
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_EQ(transport.reads, 3u);
  EXPECT_DOUBLE_EQ(states[0].get_value(), 5.0);

  // Every attempt of one cycle fails: the last values stay and the hand is still driven.
  transport.feedback.fill(600);
  transport.damaged_answers = 3;
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(states[0].get_value(), 5.0);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.writes, 1u);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(states[0].get_value(), 6.0);
}

TEST_F(PositionLifecycle, HoldsTheFingersAfterTheHandComesBack)
{
  configure();
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  auto commands = hand.export_command_interfaces();
  for (auto & command : commands) {
    command.set_value(9.0);
  }
  EXPECT_EQ(read(), return_type::OK);

  transport.feedback_ready = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.writes, 0u);

  transport.feedback_ready = true;
  transport.feedback.fill(100);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command, transport.feedback);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command, transport.feedback);

  commands[2].set_value(3.0);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command[2], 300u);
  EXPECT_EQ(transport.last_command[0], 900u);

  // A command given while the hand is away counts as new.
  transport.feedback_ready = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  EXPECT_EQ(read(), return_type::OK);
  commands[2].set_value(4.0);
  transport.feedback_ready = true;
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_EQ(write(), return_type::OK);
  EXPECT_EQ(transport.last_command[2], 400u);
}

TEST_F(PositionLifecycle, ExportsCurrentAndMotorState)
{
  configure();
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  auto states = hand.export_state_interfaces();
  ASSERT_EQ(states.size(), 24u);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_EQ(states[6].get_name(), "finger_1/current");
  EXPECT_DOUBLE_EQ(states[6].get_value(), -0.099);
  EXPECT_EQ(states[7].get_name(), "finger_1/motor_state");
  EXPECT_DOUBLE_EQ(states[7].get_value(), 2.0);
}

TEST_F(PositionLifecycle, PublishesTouchOfEachFingertip)
{
  for (size_t i = 0; i < info.joints.size(); ++i) {
    info.joints[i].name = "left_finger_" + std::to_string(i);
  }
  using Message = control_msgs::msg::DynamicJointState;
  auto node = rclcpp::Node::make_shared("test");
  std::vector<Message> messages;
  const auto subscription = node->create_subscription<Message>(
    "touch", 10, [&messages](const Message & message) { messages.push_back(message); });
  const auto receive = [&node] {
      for (int i = 0; i < 20; ++i) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    };
  configure();
  ASSERT_EQ(hand.on_activate(lifecycle_state), CallbackReturn::SUCCESS);
  receive();
  EXPECT_EQ(read(), return_type::OK);
  receive();
  ASSERT_EQ(messages.size(), 1u);
  const auto & message = messages[0];
  ASSERT_EQ(message.joint_names.size(), 5u);
  EXPECT_EQ(message.joint_names[1], "left_index_touch");
  const auto & index = message.interface_values[1];
  EXPECT_EQ(index.interface_names[0], "normal_force");
  EXPECT_DOUBLE_EQ(index.values[0], 3.45);
  EXPECT_NEAR(index.values[2], 1.5708, 1e-4);
  EXPECT_DOUBLE_EQ(index.values[3], 4830000.0);
  EXPECT_DOUBLE_EQ(index.values[4], 0x2A00);
  EXPECT_TRUE(std::isnan(message.interface_values[0].values[2]));

  // Without touch data there is no message, and the fingers are read and driven as before.
  transport.touch_ready = false;
  EXPECT_EQ(read(), return_type::OK);
  receive();
  EXPECT_EQ(messages.size(), 1u);
  EXPECT_EQ(write(), return_type::OK);
}

TEST_F(PositionLifecycle, RejectsWrongJointCount)
{
  info.joints.push_back(info.joints.back());
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
  info.joints.resize(5);
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
}

TEST_F(PositionLifecycle, RejectsInvalidScalesAndLimits)
{
  info.hardware_parameters["position_command_scale"] = "nan";
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
  info.hardware_parameters["position_command_scale"] = "100";
  info.hardware_parameters["position_device_max"] = "99999";
  EXPECT_EQ(hand.on_init(info), CallbackReturn::ERROR);
}
}  // namespace
}  // namespace brainco_hand_driver
