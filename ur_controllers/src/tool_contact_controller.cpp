// Copyright 2025, Universal Robots A/S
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

//----------------------------------------------------------------------
/*!\file
 *
 * \author  Jacob Larsen jala@universal-robots.com
 * \date    2025-01-07
 *
 *
 *
 *
 */
//----------------------------------------------------------------------

#include <optional>
#include <ur_controllers/tool_contact_controller.hpp>
#include "controller_interface/helpers.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/logging.hpp>
#include "std_msgs/msg/bool.hpp"
#include <lifecycle_msgs/msg/state.hpp>

namespace ur_controllers
{

controller_interface::CallbackReturn ToolContactController::on_init()
{
  tool_contact_param_listener_ = std::make_shared<tool_contact_controller::ParamListener>(get_node());
  tool_contact_params_ = tool_contact_param_listener_->get_params();
  feedback_ = std::make_shared<ur_msgs::action::ToolContact::Feedback>();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
ToolContactController::on_configure(const rclcpp_lifecycle::State& /* previous_state */)
{
  tool_contact_action_server_ = rclcpp_action::create_server<ur_msgs::action::ToolContact>(
      get_node(), std::string(get_node()->get_name()) + "/detect_tool_contact",
      std::bind(&ToolContactController::goal_received_callback, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ToolContactController::goal_canceled_callback, this, std::placeholders::_1),
      std::bind(&ToolContactController::goal_accepted_callback, this, std::placeholders::_1));

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration ToolContactController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  const std::string tf_prefix = tool_contact_params_.tf_prefix;

  config.names.emplace_back(tf_prefix + "tool_contact/tool_contact_set_state");
  return config;
}

controller_interface::InterfaceConfiguration ToolContactController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  const std::string tf_prefix = tool_contact_params_.tf_prefix;
  config.names.emplace_back(tf_prefix + "tool_contact/tool_contact_result");
  config.names.emplace_back(tf_prefix + "get_robot_software_version/get_version_major");
  config.names.emplace_back(tf_prefix + "tool_contact/tool_contact_state");
  return config;
}

controller_interface::CallbackReturn
ToolContactController::on_activate(const rclcpp_lifecycle::State& /* previous_state */)
{
  std::optional<double> val;
  {
    const std::string interface_name = tool_contact_params_.tf_prefix + "tool_contact/tool_contact_state";
    auto it = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                           [&](auto& interface) { return (interface.get_name() == interface_name); });
    if (it != state_interfaces_.end()) {
      tool_contact_state_interface_ = *it;
      val = tool_contact_state_interface_->get().get_optional();
      if (!val) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to read '%s' state interface, aborting activation of controller.", interface_name.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
    } else {
      RCLCPP_ERROR(get_node()->get_logger(), "Did not find '%s' in state interfaces.", interface_name.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  {
    const std::string interface_name = tool_contact_params_.tf_prefix + "tool_contact/tool_contact_set_state";
    auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
                           [&](auto& interface) { return (interface.get_name() == interface_name); });
    if (it != command_interfaces_.end()) {
      tool_contact_set_state_interface_ = *it;
      if (!tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_STANDBY)) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to set '%s' command interface, aborting activation of controller.",
                     interface_name.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
    } else {
      RCLCPP_ERROR(get_node()->get_logger(), "Did not find '%s' in command interfaces.", interface_name.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  {
    const std::string interface_name = tool_contact_params_.tf_prefix + "tool_contact/tool_contact_result";
    auto it = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                           [&](auto& interface) { return (interface.get_name() == interface_name); });
    if (it != state_interfaces_.end()) {
      tool_contact_result_interface_ = *it;
      val = tool_contact_result_interface_->get().get_optional();
      if (!val) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to read '%s' state interface, aborting activation of controller.", interface_name.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
    } else {
      RCLCPP_ERROR(get_node()->get_logger(), "Did not find '%s' in state interfaces.", interface_name.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  {
    const std::string interface_name = tool_contact_params_.tf_prefix + "get_robot_software_version/get_version_major";
    auto it = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                           [&](auto& interface) { return (interface.get_name() == interface_name); });
    if (it != state_interfaces_.end()) {
      major_version_state_interface_ = *it;
      std::optional<double> major_version = major_version_state_interface_->get().get_optional();
      if (!major_version) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to read '%s' state interface, aborting activation of controller.", interface_name.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
      if (major_version.value() < 5) {
        RCLCPP_ERROR(get_node()->get_logger(), "This feature is not supported on CB3 robots, controller will not be "
                                               "started.");
        return controller_interface::CallbackReturn::ERROR;
      }
    } else {
      RCLCPP_ERROR(get_node()->get_logger(), "Did not find '%s' in state interfaces.", interface_name.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  action_monitor_period_ = rclcpp::Duration(rclcpp::Rate(tool_contact_params_.action_monitor_rate).period());
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
ToolContactController::on_deactivate(const rclcpp_lifecycle::State& /* previous_state */)
{
  // Abort active goal (if any)
  RealtimeGoalHandlePtr active_goal;
  if (!rt_active_goal_.try_get([&active_goal](const RealtimeGoalHandlePtr& goal) { active_goal = goal; })) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to read active goal, deactivation of controller failed.");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (active_goal) {
    RCLCPP_INFO(get_node()->get_logger(), "Aborting tool contact, as controller has been deactivated.");
    // Mark the current goal as abort
    auto result = std::make_shared<ur_msgs::action::ToolContact::Result>();
    active_goal->setAborted(result);
  }
  if (tool_contact_active_) {
    tool_contact_active_ = false;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ToolContactController::on_shutdown(const rclcpp_lifecycle::State&
                                                                        /* previous_state */)
{
  tool_contact_action_server_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

rclcpp_action::GoalResponse ToolContactController::goal_received_callback(
    const rclcpp_action::GoalUUID& /*uuid*/, std::shared_ptr<const ur_msgs::action::ToolContact::Goal> /* goal */)
{
  RCLCPP_INFO(get_node()->get_logger(), "New goal received.");

  if (get_lifecycle_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    RCLCPP_ERROR(get_node()->get_logger(), "Tool contact controller is not in active state, can not accept action "
                                           "goals.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  const auto active_goal = get_rt_goal_from_non_rt();

  if (!active_goal.has_value()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to read if active goal is present, rejecting goal.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (active_goal.value()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Tool contact already active, rejecting goal.");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void ToolContactController::goal_accepted_callback(
    std::shared_ptr<rclcpp_action::ServerGoalHandle<ur_msgs::action::ToolContact>> goal_handle)
{
  RCLCPP_INFO(get_node()->get_logger(), "Goal accepted.");
  tool_contact_enable_ = true;
  tool_contact_abort_ = false;

  RealtimeGoalHandlePtr rt_goal = std::make_shared<RealtimeGoalHandle>(goal_handle);
  if (!set_rt_goal_from_non_rt(rt_goal)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to set active goal in realtime box, aborting goal.");
    goal_handle->abort(std::make_shared<ur_msgs::action::ToolContact::Result>());
    return;
  }

  rt_goal->execute();
  goal_handle_timer_.reset();
  auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::nanoseconds(action_monitor_period_.nanoseconds()));
  goal_handle_timer_ = get_node()->create_wall_timer(period, std::bind(&ToolContactController::action_handler, this));
  return;
}

void ToolContactController::action_handler()
{
  const auto active_goal = get_rt_goal_from_non_rt();
  if (!active_goal.has_value()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to read active goal, aborting action handler.");
    return;
  }
  if (active_goal.value()) {
    // Allow the goal to handle any actions it needs to perform
    active_goal.value()->runNonRealtime();
    // Release only once the goal is terminal: destroying an active ServerGoalHandle cancels it.
    // A canceling goal is released anyway, since a succeed that raced the cancel can never be
    // delivered and the goal would otherwise hold the slot.
    const auto& goal_handle = active_goal.value()->gh_;
    if (!goal_handle || !goal_handle->is_active() || goal_handle->is_canceling()) {
      set_rt_goal_from_non_rt(RealtimeGoalHandlePtr());
    }
  }
}

rclcpp_action::CancelResponse ToolContactController::goal_canceled_callback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ur_msgs::action::ToolContact>> goal_handle)
{
  // Check that cancel request refers to currently active goal (if any)
  const auto active_goal = get_rt_goal_from_non_rt();
  if (!active_goal.has_value()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to read active goal, rejecting cancel.");
    return rclcpp_action::CancelResponse::REJECT;
  }

  if (active_goal.value() && active_goal.value()->gh_ == goal_handle) {
    RCLCPP_INFO(get_node()->get_logger(), "Cancel tool contact requested.");

    // Mark the current goal as canceled
    auto result = std::make_shared<ur_msgs::action::ToolContact::Result>();
    active_goal.value()->setCanceled(result);
    tool_contact_abort_ = true;
    tool_contact_enable_ = false;
  }

  return rclcpp_action::CancelResponse::ACCEPT;
}

controller_interface::return_type ToolContactController::update(const rclcpp::Time& /* time */,
                                                                const rclcpp::Duration& /* period */)
{
  bool write_success = true;

  auto exit_success_if_write_success = [&write_success](const char* msg) {
    if (!write_success) {
      RCLCPP_FATAL(rclcpp::get_logger("ToolContactController"), "%s", msg);
      return controller_interface::return_type::ERROR;
    }
    return controller_interface::return_type::OK;
  };

  RealtimeGoalHandlePtr active_goal;
  const bool goal_read_success =
      rt_active_goal_.try_get([&active_goal](const RealtimeGoalHandlePtr& goal) { active_goal = goal; });

  const auto command = tool_contact_set_state_interface_->get().get_optional();
  if (!command) {
    RCLCPP_FATAL(get_node()->get_logger(), "Controller failed to read command interface, aborting.");
    return controller_interface::return_type::ERROR;
  }
  // A failed mode switch can leave the controller active after the robot was told to stop.
  if (command.value() == TOOL_CONTACT_ABORT) {
    if (!goal_read_success) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to read active goal, deferring hardware abort acknowledgement.");
      return controller_interface::return_type::OK;
    }
    if (active_goal) {
      auto result = std::make_shared<ur_msgs::action::ToolContact::Result>();
      active_goal->setAborted(result);
    }
    tool_contact_active_ = false;
    tool_contact_abort_ = false;
    tool_contact_enable_ = false;
    write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_STANDBY);
    return exit_success_if_write_success("Controller failed to update command interface.");
  }

  // Abort takes priority
  if (tool_contact_abort_) {
    tool_contact_abort_ = false;
    tool_contact_enable_ = false;
    write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_WAITING_END);
    return exit_success_if_write_success("Controller failed to update command interface.");
  } else if (tool_contact_enable_) {
    tool_contact_enable_ = false;
    write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_WAITING_BEGIN);
    return exit_success_if_write_success("Controller failed to update command interface.");
  }

  // Acknowledge the start handshake even if reading the goal failed due to contention.
  std::optional<double> state_optional = tool_contact_state_interface_->get().get_optional();
  if (!state_optional) {
    RCLCPP_FATAL(get_node()->get_logger(), "Controller failed to read state interface, aborting.");
    return controller_interface::return_type::ERROR;
  }
  const int state = static_cast<int>(state_optional.value());

  if (!goal_read_success) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to read active goal, skipping goal handling this cycle.");

    // Still acknowledge EXECUTING so startToolContact is not retriggered.
    // Terminal result handling is deferred until a cycle where the goal is available.
    if (state == static_cast<int>(TOOL_CONTACT_EXECUTING)) {
      std::optional<double> result = tool_contact_result_interface_->get().get_optional();
      if (!result) {
        RCLCPP_FATAL(get_node()->get_logger(), "Controller failed to read result interface, aborting.");
        return controller_interface::return_type::ERROR;
      }
      if (result.value() != 0.0 && result.value() != 1.0) {
        tool_contact_active_ = true;
        if (!logged_once_) {
          RCLCPP_INFO(get_node()->get_logger(), "Tool contact enabled successfully.");
          logged_once_ = true;
        }
      }
      write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_EXECUTING);
    }
    return exit_success_if_write_success("Controller failed to update command interface.");
  }

  switch (state) {
    case static_cast<int>(TOOL_CONTACT_EXECUTING):
    {
      tool_contact_active_ = true;
      if (!logged_once_) {
        RCLCPP_INFO(get_node()->get_logger(), "Tool contact enabled successfully.");
        logged_once_ = true;
      }
      std::optional<double> result = tool_contact_result_interface_->get().get_optional();
      if (!result) {
        RCLCPP_FATAL(get_node()->get_logger(), "Controller failed to read result interface, aborting.");
        return controller_interface::return_type::ERROR;
      }
      if (result.value() == 0.0) {
        tool_contact_active_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "Tool contact finished successfully.");

        write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_WAITING_END);
        if (active_goal) {
          auto result = std::make_shared<ur_msgs::action::ToolContact::Result>();
          active_goal->setSucceeded(result);
        }
      } else if (result.value() == 1.0) {
        tool_contact_active_ = false;
        RCLCPP_ERROR(get_node()->get_logger(), "Tool contact aborted by hardware.");

        write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_STANDBY);
        if (active_goal) {
          auto result = std::make_shared<ur_msgs::action::ToolContact::Result>();
          active_goal->setAborted(result);
        }
      } else {
        // Set command interface, so "startToolContact" is only sent once in the hardware interface
        write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_EXECUTING);
      }
    } break;

    case static_cast<int>(TOOL_CONTACT_FAILURE_BEGIN):
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Tool contact could not be enabled.");
      tool_contact_active_ = false;
      write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_STANDBY);

      if (active_goal) {
        auto result = std::make_shared<ur_msgs::action::ToolContact::Result>();
        active_goal->setAborted(result);
      }
    } break;

    case static_cast<int>(TOOL_CONTACT_SUCCESS_END):
    {
      if (tool_contact_active_) {
        RCLCPP_INFO(get_node()->get_logger(), "Tool contact disabled successfully.");
        tool_contact_active_ = false;
      }
      write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_STANDBY);
    } break;

    case static_cast<int>(TOOL_CONTACT_FAILURE_END):
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Tool contact could not be disabled.");

      write_success &= tool_contact_set_state_interface_->get().set_value(TOOL_CONTACT_STANDBY);

      if (active_goal) {
        auto result = std::make_shared<ur_msgs::action::ToolContact::Result>();
        active_goal->setAborted(result);
      }
    } break;
    case static_cast<int>(TOOL_CONTACT_STANDBY):
      logged_once_ = false;
      break;
    default:
      break;
  }

  if (active_goal) {
    active_goal->setFeedback(feedback_);
  }

  return exit_success_if_write_success("Controller failed to update or read command/state interface.");
}

std::optional<ToolContactController::RealtimeGoalHandlePtr> ToolContactController::get_rt_goal_from_non_rt()
{
  RealtimeGoalHandlePtr active_goal = nullptr;
  int tries = 0;
  while (!rt_active_goal_.try_get([&active_goal](const RealtimeGoalHandlePtr& goal) { active_goal = goal; })) {
    if (tries > 9) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to read active goal.");
      return std::nullopt;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(50));
    tries++;
  }
  return active_goal;
}

bool ToolContactController::set_rt_goal_from_non_rt(const RealtimeGoalHandlePtr& goal_handle)
{
  int tries = 0;
  while (!rt_active_goal_.try_set([&goal_handle](RealtimeGoalHandlePtr& goal) { goal = goal_handle; })) {
    if (tries > 9) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to set active goal.");
      return false;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(50));
    tries++;
  }
  return true;
}

}  // namespace ur_controllers

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(ur_controllers::ToolContactController, controller_interface::ControllerInterface)
