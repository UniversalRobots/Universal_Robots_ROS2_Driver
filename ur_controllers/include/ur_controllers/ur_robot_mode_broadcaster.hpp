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

#ifndef UR_CONTROLLERS__UR_ROBOT_MODE_BROADCASTER_HPP_
#define UR_CONTROLLERS__UR_ROBOT_MODE_BROADCASTER_HPP_

#include <cstddef>
#include <memory>

#include <realtime_tools/realtime_publisher.hpp>
#include <controller_interface/controller_interface.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/duration.hpp>
#include <ur_msgs/msg/robot_mode_data_msg.hpp>
#include "ur_controllers/ur_robot_mode_broadcaster_parameters.hpp"

namespace ur_controllers
{
class URRobotModeBroadcaster : public controller_interface::ControllerInterface
{
public:
  URRobotModeBroadcaster();
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

protected:
  // The sequence is that of the fields in ur_msgs/msg/RobotModeDataMsg.
  enum StateInterfaces : size_t
  {
    TIMESTAMP = 0,
    IS_ROBOT_CONNECTED,
    IS_REAL_ROBOT_ENABLED,
    IS_POWER_ON_ROBOT,
    IS_EMERGENCY_STOPPED,
    IS_PROTECTIVE_STOPPED,
    IS_PROGRAM_RUNNING,
    IS_PROGRAM_PAUSED,
    ROBOT_MODE,
    CONTROL_MODE,
    TARGET_SPEED_FRACTION,
    SPEED_SCALING,
    TARGET_SPEED_FRACTION_LIMIT,
  };

  std::shared_ptr<realtime_tools::RealtimePublisher<ur_msgs::msg::RobotModeDataMsg>> robot_mode_publisher_;
  ur_msgs::msg::RobotModeDataMsg robot_mode_msg_;
  // Parameters from ROS for URRobotModeBroadcaster
  std::shared_ptr<ur_robot_mode_broadcaster::ParamListener> param_listener_;
  ur_robot_mode_broadcaster::Params params_;
};
}  // namespace ur_controllers
#endif  // UR_CONTROLLERS__UR_ROBOT_MODE_BROADCASTER_HPP_
