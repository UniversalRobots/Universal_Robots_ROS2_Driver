// Copyright 2026, Arthur Haffemayer
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the {copyright_holder} nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/*!\file
 *
 * \author  Arthur Haffemayer <arthur.haffemayer@gmail.com>
 * \date    2026-08-03
 *
 */

#include "ur_controllers/ur_robot_mode_broadcaster.hpp"

#include <cmath>
#include <string>
#include <type_traits>

#include <ur_msgs/msg/control_mode.hpp>

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rcpputils/split.hpp"
#include "rcutils/logging_macros.h"

namespace ur_controllers
{
URRobotModeBroadcaster::URRobotModeBroadcaster()
{
}

controller_interface::CallbackReturn URRobotModeBroadcaster::on_init()
{
  try {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<ur_robot_mode_broadcaster::ParamListener>(get_node());
    params_ = param_listener_->get_params();

    RCLCPP_INFO(get_node()->get_logger(), "Loading UR URRobotModeBroadcaster with tf_prefix: %s",
                params_.tf_prefix.c_str());
  } catch (std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration URRobotModeBroadcaster::command_interface_configuration() const
{
  return controller_interface::InterfaceConfiguration{ controller_interface::interface_configuration_type::NONE };
}

controller_interface::InterfaceConfiguration URRobotModeBroadcaster::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // The sequence must agree with the StateInterfaces enum.
  const std::string prefix = params_.tf_prefix + "robot_mode_data/";
  config.names.push_back(prefix + "timestamp");
  config.names.push_back(prefix + "is_robot_connected");
  config.names.push_back(prefix + "is_real_robot_enabled");
  config.names.push_back(prefix + "is_power_on_robot");
  config.names.push_back(prefix + "is_emergency_stopped");
  config.names.push_back(prefix + "is_protective_stopped");
  config.names.push_back(prefix + "is_program_running");
  config.names.push_back(prefix + "is_program_paused");
  config.names.push_back(prefix + "robot_mode");
  config.names.push_back(prefix + "control_mode");
  config.names.push_back(prefix + "target_speed_fraction");
  config.names.push_back(prefix + "speed_scaling");
  config.names.push_back(prefix + "target_speed_fraction_limit");
  return config;
}

controller_interface::CallbackReturn
URRobotModeBroadcaster::on_configure(const rclcpp_lifecycle::State& /*previous_state*/)
{
  if (!param_listener_) {
    RCLCPP_ERROR(get_node()->get_logger(), "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }

  // update the dynamic map parameters
  param_listener_->refresh_dynamic_parameters();

  // get parameters from the listener in case they were updated
  params_ = param_listener_->get_params();

  try {
    robot_mode_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<ur_msgs::msg::RobotModeDataMsg>>(
        get_node()->create_publisher<ur_msgs::msg::RobotModeDataMsg>("~/robot_mode_data", rclcpp::SystemDefaultsQoS()));
  } catch (const std::exception& e) {
    // get_node() may throw, logging raw here
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
URRobotModeBroadcaster::on_activate(const rclcpp_lifecycle::State& /*previous_state*/)
{
  // Start from an empty message, so that no field keeps a value from an earlier activation.
  robot_mode_msg_ = ur_msgs::msg::RobotModeDataMsg();
  robot_mode_msg_.control_mode = ur_msgs::msg::ControlMode::UNKNOWN;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type URRobotModeBroadcaster::update(const rclcpp::Time& /*time*/,
                                                                 const rclcpp::Duration& /*period*/)
{
  // A field keeps its last value if the state interface gives no value or a value that is not finite.
  auto read_into = [this](const StateInterfaces index, auto& field) {
    const auto value = state_interfaces_[index].get_optional();
    if (value.has_value() && std::isfinite(*value)) {
      field = static_cast<std::decay_t<decltype(field)>>(*value);
    }
  };

  read_into(TIMESTAMP, robot_mode_msg_.timestamp);
  read_into(IS_ROBOT_CONNECTED, robot_mode_msg_.is_robot_connected);
  read_into(IS_REAL_ROBOT_ENABLED, robot_mode_msg_.is_real_robot_enabled);
  read_into(IS_POWER_ON_ROBOT, robot_mode_msg_.is_power_on_robot);
  read_into(IS_EMERGENCY_STOPPED, robot_mode_msg_.is_emergency_stopped);
  read_into(IS_PROTECTIVE_STOPPED, robot_mode_msg_.is_protective_stopped);
  read_into(IS_PROGRAM_RUNNING, robot_mode_msg_.is_program_running);
  read_into(IS_PROGRAM_PAUSED, robot_mode_msg_.is_program_paused);
  read_into(ROBOT_MODE, robot_mode_msg_.robot_mode);
  read_into(CONTROL_MODE, robot_mode_msg_.control_mode);
  read_into(TARGET_SPEED_FRACTION, robot_mode_msg_.target_speed_fraction);
  read_into(SPEED_SCALING, robot_mode_msg_.speed_scaling);
  read_into(TARGET_SPEED_FRACTION_LIMIT, robot_mode_msg_.target_speed_fraction_limit);

  // publish
  robot_mode_publisher_->try_publish(robot_mode_msg_);

  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn
URRobotModeBroadcaster::on_cleanup(const rclcpp_lifecycle::State& /*previous_state*/)
{
  robot_mode_publisher_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace ur_controllers

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(ur_controllers::URRobotModeBroadcaster, controller_interface::ControllerInterface)
