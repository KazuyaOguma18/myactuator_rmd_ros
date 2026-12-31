/**
 * \file initial_command_test.cpp
 * \mainpage
 *    Checks the setpoints sent to the actuator and the states read from it
*/

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <string>
#include <unordered_map>
#include <vector>

#include <gtest/gtest.h>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <myactuator_rmd/can/node.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "myactuator_rmd_hardware/conversions.hpp"
#include "myactuator_rmd_hardware/myactuator_rmd_hardware_interface.hpp"


namespace {
  using CanData = std::array<std::uint8_t,8>;

  constexpr double torque_constant {1.9};

  // Simulated actuator
  std::mutex mutex {};
  std::condition_variable frame_written {};
  CanData last_request {};
  std::int16_t shaft_angle {};
  constexpr std::int16_t shaft_speed {17};
  constexpr std::int16_t current {123};  // 1.23 A
  std::vector<double> setpoints {};
  std::uint16_t max_speed {};
  std::size_t num_status_requests {};
}

// These definitions take precedence over the ones in the shared library and replace the CAN bus
namespace myactuator_rmd {
  namespace can {
    Node::Node(std::string const& ifname, std::chrono::microseconds const&, std::chrono::microseconds const&, bool const)
    : ifname_{ifname}, socket_{-1} {
      return;
    }

    Node::~Node() {
      return;
    }

    void Node::setRecvFilter(std::vector<std::uint32_t> const&, bool const) {
      return;
    }

    void Node::write(std::uint32_t const, CanData const& data) {
      std::lock_guard<std::mutex> const lock {mutex};
      last_request = data;
      if (data[0] == 0xA1) {
        std::int16_t setpoint {};
        std::memcpy(&setpoint, &data[4], sizeof(setpoint));
        setpoints.push_back(0.01*setpoint*torque_constant);
      } else if (data[0] == 0xA2 || data[0] == 0xA4) {
        std::int32_t setpoint {};
        std::memcpy(&setpoint, &data[4], sizeof(setpoint));
        setpoints.push_back(0.01*setpoint);
        if (data[0] == 0xA4) {
          std::memcpy(&max_speed, &data[2], sizeof(max_speed));
        }
      } else if (data[0] == 0x9C) {
        ++num_status_requests;
      }
      frame_written.notify_all();
      return;
    }

    Frame Node::read() const {
      std::lock_guard<std::mutex> const lock {mutex};
      CanData response {};
      response[0] = last_request[0];
      std::memcpy(&response[2], &current, sizeof(current));
      std::memcpy(&response[4], &shaft_speed, sizeof(shaft_speed));
      std::memcpy(&response[6], &shaft_angle, sizeof(shaft_angle));
      return Frame{0x241, response};
    }
  }
}

namespace {
  // Mechanical reduction of the transmission, none without a value
  using Reduction = std::optional<double>;
  using Parameters = std::unordered_map<std::string,std::string>;

  struct Mode {
    std::string interface;
    std::size_t index;
    bool holds_position;
    double half;  // Setpoint for a command of 0.5 in deg, deg/s or Nm
    Parameters parameters {};
    Reduction reduction {};
    std::string suffix {};
  };

  std::ostream& operator << (std::ostream& os, Mode const& mode) {
    return os << mode.interface << mode.suffix;
  }

  class SimulatedActuatorTest: public ::testing::Test {
    protected:
      using CallbackReturn = myactuator_rmd_hardware::MyActuatorRmdHardwareInterface::CallbackReturn;

      CallbackReturn configure(Parameters const& parameters, Reduction const& reduction = {}, double const offset = 0.0) {
        moveShaft(30);
        hardware_interface::HardwareInfo info {};
        info.name = "actuator";
        info.type = "actuator";
        info.hardware_parameters = {
          {"ifname", "simulated"}, {"actuator_id", "1"}, {"torque_constant", std::to_string(torque_constant)}
        };
        info.hardware_parameters.insert(parameters.begin(), parameters.end());
        hardware_interface::ComponentInfo joint {};
        joint.name = "joint";
        for (auto const& name: {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
                                hardware_interface::HW_IF_EFFORT}) {
          hardware_interface::InterfaceInfo interface {};
          interface.name = name;
          joint.command_interfaces.push_back(interface);
          joint.state_interfaces.push_back(interface);
        }
        info.joints = {joint};
        if (reduction) {
          hardware_interface::JointInfo transmission_joint {};
          transmission_joint.name = joint.name;
          transmission_joint.mechanical_reduction = *reduction;
          transmission_joint.offset = offset;
          hardware_interface::TransmissionInfo transmission {};
          transmission.joints = {transmission_joint};
          info.transmissions = {transmission};
        }

        // Default-initialised like in class_loader: 'std::make_unique' would zero uninitialised members
        hardware_.reset(new myactuator_rmd_hardware::MyActuatorRmdHardwareInterface);
        if (hardware_->on_init(info) != CallbackReturn::SUCCESS) {
          return CallbackReturn::FAILURE;
        }
        return hardware_->on_configure(state_);
      }

      void moveShaft(std::int16_t const angle) {
        std::lock_guard<std::mutex> const lock {mutex};
        shaft_angle = angle;
      }

      // The state from the first status request is stored once the second one is sent
      void waitForState() {
        clear();
        std::unique_lock<std::mutex> lock {mutex};
        ASSERT_TRUE(frame_written.wait_for(lock, timeout_, []() { return num_status_requests >= 2; }));
      }

      void clear() {
        std::lock_guard<std::mutex> const lock {mutex};
        setpoints.clear();
        num_status_requests = 0;
      }

      double waitForSetpoint(std::size_t const count) {
        std::unique_lock<std::mutex> lock {mutex};
        if (!frame_written.wait_for(lock, timeout_, [count]() { return setpoints.size() >= count; })) {
          return std::numeric_limits<double>::quiet_NaN();
        }
        return setpoints.at(count - 1);
      }

      static constexpr std::chrono::seconds timeout_ {5};
      static constexpr double tolerance_ {0.02};
      rclcpp_lifecycle::State state_ {};
      std::unique_ptr<myactuator_rmd_hardware::MyActuatorRmdHardwareInterface> hardware_ {};
  };

  class InitialCommandTest: public SimulatedActuatorTest, public ::testing::WithParamInterface<Mode> {
    protected:
      void SetUp() override {
        ASSERT_EQ(configure(GetParam().parameters, GetParam().reduction), CallbackReturn::SUCCESS);
        command_interfaces_ = hardware_->export_command_interfaces();
        ASSERT_EQ(hardware_->on_activate(state_), CallbackReturn::SUCCESS);
      }

      // First setpoint sent after starting the interface, before any call to write()
      double start() {
        clear();
        hardware_->perform_command_mode_switch({"joint/" + GetParam().interface}, {});
        return waitForSetpoint(1);
      }

      // The first setpoint might have been read by the asynchronous thread before the call to write()
      double write() {
        hardware_->write(rclcpp::Time{}, rclcpp::Duration{0, 0});
        clear();
        return waitForSetpoint(2);
      }

      void stop() {
        hardware_->perform_command_mode_switch({}, {"joint/" + GetParam().interface});
        waitForState();
      }

      std::vector<hardware_interface::CommandInterface> command_interfaces_ {};
  };

  TEST_P(InitialCommandTest, startsWithSafeSetpoint) {
    Mode const& mode {GetParam()};

    double const initial {mode.holds_position ? 30.0 : 0.0};
    EXPECT_NEAR(start(), initial, tolerance_) << "First start, before write()";
    EXPECT_NEAR(write(), initial, tolerance_) << "First start, write() without a new command";

    (void) command_interfaces_.at(mode.index).set_value(0.5);
    EXPECT_NEAR(write(), mode.half, tolerance_) << "New command";
    if (mode.holds_position) {
      std::lock_guard<std::mutex> const lock {mutex};
      EXPECT_EQ(max_speed, 720) << "Speed limit";
    }

    moveShaft(40);
    stop();
    double const restart {mode.holds_position ? 40.0 : 0.0};
    EXPECT_NEAR(start(), restart, tolerance_) << "Restart, before write()";
    EXPECT_NEAR(write(), restart, tolerance_) << "Restart, write() without a new command";
  }

  INSTANTIATE_TEST_SUITE_P(AllInterfaces, InitialCommandTest, ::testing::Values(
    Mode{hardware_interface::HW_IF_POSITION, 0, true, 28.65},
    Mode{hardware_interface::HW_IF_VELOCITY, 1, false, 28.65},
    Mode{hardware_interface::HW_IF_EFFORT, 2, false, 0.5},
    Mode{hardware_interface::HW_IF_POSITION, 0, true, -28.65, {}, -1.0, "_reversed"},
    Mode{hardware_interface::HW_IF_VELOCITY, 1, false, -28.65, {}, -1.0, "_reversed"},
    Mode{hardware_interface::HW_IF_EFFORT, 2, false, -0.5, {}, -1.0, "_reversed"},
    Mode{hardware_interface::HW_IF_VELOCITY, 1, false, -24.28,
      {{"velocity_scale", "1.18"}}, -1.0, "_reversed_and_scaled"}
  ), [](auto const& info) { return info.param.interface + info.param.suffix; });

  struct States {
    std::string name;
    Parameters parameters;
    Reduction reduction;
    double position;  // In deg
    double velocity;  // In deg/s
    double effort;  // In Nm
  };

  std::ostream& operator << (std::ostream& os, States const& states) {
    return os << states.name;
  }

  class StateTest: public SimulatedActuatorTest, public ::testing::WithParamInterface<States> {
  };

  TEST_P(StateTest, readsStates) {
    ASSERT_EQ(configure(GetParam().parameters, GetParam().reduction), CallbackReturn::SUCCESS);
    auto const state_interfaces {hardware_->export_state_interfaces()};
    waitForState();
    hardware_->read(rclcpp::Time{}, rclcpp::Duration{0, 0});
    EXPECT_NEAR(myactuator_rmd_hardware::radToDeg(state_interfaces.at(0).get_value()), GetParam().position, tolerance_);
    EXPECT_NEAR(myactuator_rmd_hardware::radToDeg(state_interfaces.at(1).get_value()), GetParam().velocity, tolerance_);
    EXPECT_NEAR(state_interfaces.at(2).get_value(), GetParam().effort, tolerance_);
  }

  INSTANTIATE_TEST_SUITE_P(Directions, StateTest, ::testing::Values(
    States{"unset", {}, {}, 30.0, 17.0, 2.337},
    States{"forward", {}, 1.0, 30.0, 17.0, 2.337},
    States{"reversed", {}, -1.0, -30.0, -17.0, -2.337},
    States{"reversed_and_scaled", {{"velocity_scale", "1.18"}}, -1.0, -30.0, -20.06, -2.337}
  ), [](auto const& info) { return info.param.name; });

  TEST_F(SimulatedActuatorTest, rejectsUnsupportedTransmission) {
    for (double const reduction: {0.0, 2.0, std::numeric_limits<double>::quiet_NaN()}) {
      EXPECT_EQ(configure({}, reduction), CallbackReturn::ERROR) << "Mechanical reduction " << reduction;
    }
    EXPECT_EQ(configure({}, 1.0, 0.1), CallbackReturn::ERROR) << "Offset";
  }
}
