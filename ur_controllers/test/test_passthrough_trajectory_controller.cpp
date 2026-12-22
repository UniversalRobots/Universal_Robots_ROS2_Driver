// Copyright 2026 Universal Robots A/S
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

#include <gtest/gtest.h>
#include <rcutils/logging.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "action_msgs/srv/cancel_goal.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_interface/controller_interface_params.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ur_controllers/passthrough_trajectory_controller.hpp"

using CancelResponse = action_msgs::srv::CancelGoal::Response;
using ur_controllers::TRANSFER_STATE_DONE;
using ur_controllers::TRANSFER_STATE_IDLE;
using ur_controllers::TRANSFER_STATE_IN_MOTION;
using ur_controllers::TRANSFER_STATE_NEW_TRAJECTORY;
using ur_controllers::TRANSFER_STATE_TRANSFER_DONE;
using ur_controllers::TRANSFER_STATE_TRANSFERRING;
using ur_controllers::TRANSFER_STATE_WAITING_FOR_POINT;

// Calls a function once, when a message with the given text is logged, e.g. in the middle of update().
class LogHook
{
public:
  LogHook(const std::string& text, const std::function<void()>& function)
  {
    text_ = text;
    function_ = function;
    previous_handler_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler([](const rcutils_log_location_t* location, int severity, const char* name,
                                          rcutils_time_point_value_t timestamp, const char* format, va_list* args) {
      va_list args_copy;
      va_copy(args_copy, *args);
      char message[256];
      std::vsnprintf(message, sizeof(message), format, args_copy);
      va_end(args_copy);
      previous_handler_(location, severity, name, timestamp, format, args);
      if (function_ && std::string(message).find(text_) != std::string::npos) {
        std::exchange(function_, nullptr)();
      }
    });
  }

  ~LogHook()
  {
    rcutils_logging_set_output_handler(previous_handler_);
    EXPECT_EQ(function_, nullptr) << "Nothing has logged '" << text_ << "'";
    function_ = nullptr;
  }

private:
  inline static std::string text_;
  inline static std::function<void()> function_;
  inline static rcutils_logging_output_handler_t previous_handler_;
};

// Runs the controller with an action client. The tests play the part of the hardware interface.
class PassthroughTrajectoryControllerTest : public ::testing::Test
{
protected:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;

  // A trajectory that has been sent, and what the action reported about it.
  struct Goal
  {
    GoalHandle::SharedPtr handle;
    GoalHandle::WrappedResult result;
  };

  void SetUp() override
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "passthrough_trajectory_controller_test";
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = controller_.define_custom_node_options();
    params.node_options.parameter_overrides(
        { { "joints", JOINTS }, { "state_interfaces", std::vector<std::string>{ "position" } } });
    ASSERT_EQ(controller_.init(params), controller_interface::return_type::OK);
    ASSERT_EQ(controller_.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    for (const auto& name : controller_.command_interface_configuration().names) {
      const auto separator = name.find('/');
      const auto interface =
          std::make_shared<hardware_interface::CommandInterface>(name.substr(0, separator), name.substr(separator + 1));
      ASSERT_TRUE(interface->set_value(0.0));
      commands_[interface->get_interface_name()] = interface;
      loaned_commands.emplace_back(interface);
    }
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    for (const auto& name : controller_.state_interface_configuration().names) {
      const auto separator = name.find('/');
      const auto interface =
          std::make_shared<hardware_interface::StateInterface>(name.substr(0, separator), name.substr(separator + 1));
      ASSERT_TRUE(interface->set_value(1.0));
      loaned_states.emplace_back(hardware_interface::StateInterface::ConstSharedPtr(interface));
    }
    controller_.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));
    ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    client_node_ = std::make_shared<rclcpp::Node>("passthrough_trajectory_controller_test_client");
    client_ =
        rclcpp_action::create_client<FollowJointTrajectory>(client_node_, "passthrough_trajectory_controller_test/"
                                                                          "follow_joint_trajectory");
    executor_.add_node(controller_.get_node()->get_node_base_interface());
    executor_.add_node(client_node_);
    spin_until("the action server", [this]() { return client_->action_server_is_ready(); });
  }

  void TearDown() override
  {
    if (controller_.get_node()) {
      controller_.get_node()->shutdown();
    }
    controller_.release_interfaces();
  }

  // The timeout only ends a failing test.
  void spin_until(const std::string& event, const std::function<bool()>& condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (!condition()) {
      if (std::chrono::steady_clock::now() > deadline) {
        throw std::runtime_error("Timeout while waiting for " + event);
      }
      executor_.spin_once(std::chrono::milliseconds(10));
    }
  }

  template <class FutureT>
  auto wait_for(const std::string& event, FutureT future)
  {
    spin_until(event, [&future]() { return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; });
    return future.get();
  }

  // Every joint of every point has another position. base tells the goals apart.
  static double position(const double base, const int point, const size_t joint)
  {
    return base + 0.1 * point + 0.01 * joint;
  }

  static FollowJointTrajectory::Goal make_goal(const double base = 0.0, const bool reversed_joints = false)
  {
    FollowJointTrajectory::Goal goal;
    goal.trajectory.joint_names = JOINTS;
    for (int i = 1; i <= 3; ++i) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      for (size_t j = 0; j < JOINTS.size(); ++j) {
        point.positions.push_back(position(base, i, j));
      }
      point.time_from_start.sec = i;
      goal.trajectory.points.push_back(point);
    }
    if (reversed_joints) {
      std::reverse(goal.trajectory.joint_names.begin(), goal.trajectory.joint_names.end());
      for (auto& point : goal.trajectory.points) {
        std::reverse(point.positions.begin(), point.positions.end());
      }
    }
    return goal;
  }

  // The hardware interface gets the positions in the order of the robot's joints, whatever order the goal has.
  void expect_point(const double base, const int point)
  {
    for (size_t j = 0; j < JOINTS.size(); ++j) {
      EXPECT_DOUBLE_EQ(commands_.at("setpoint_positions_" + std::to_string(j))->get_optional().value(),
                       position(base, point, j));
    }
  }

  std::shared_ptr<Goal> send_goal(const FollowJointTrajectory::Goal& message = make_goal())
  {
    auto goal = std::make_shared<Goal>();
    rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
    options.result_callback = [goal](const GoalHandle::WrappedResult& result) { goal->result = result; };
    goal->handle = wait_for("the goal response", client_->async_send_goal(message, options));
    if (!goal->handle) {
      throw std::runtime_error("The goal was rejected");
    }
    return goal;
  }

  int cancel(const std::shared_ptr<Goal>& goal)
  {
    const auto response = wait_for("the cancel response", client_->async_cancel_goal(goal->handle));
    return response->return_code;
  }

  // The controller reports results from a timer. Without it, they wait until the timers are reset.
  std::vector<rclcpp::TimerBase::SharedPtr> stop_timers()
  {
    std::vector<rclcpp::TimerBase::SharedPtr> timers;
    controller_.get_node()->get_node_base_interface()->for_each_callback_group(
        [&timers](const rclcpp::CallbackGroup::SharedPtr& group) {
          group->find_timer_ptrs_if([&timers](const rclcpp::TimerBase::SharedPtr& timer) {
            timer->cancel();
            timers.push_back(timer);
            return false;
          });
        });
    return timers;
  }

  rclcpp_action::ResultCode wait_for_result(const std::shared_ptr<Goal>& goal)
  {
    spin_until("the result", [&goal]() { return goal->result.code != rclcpp_action::ResultCode::UNKNOWN; });
    return goal->result.code;
  }

  // The goal has to be aborted, with an error code and a message.
  void expect_aborted(const std::shared_ptr<Goal>& goal)
  {
    EXPECT_EQ(wait_for_result(goal), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(goal->result.result->error_code, FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED);
    EXPECT_FALSE(goal->result.result->error_string.empty());
  }

  void update(const int cycles = 1)
  {
    for (int i = 0; i < cycles; ++i) {
      ASSERT_EQ(controller_.update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.002)),
                controller_interface::return_type::OK);
    }
  }

  // Runs one cycle while the hardware interface holds the lock of a command interface.
  void update_while_locked(const std::string& command)
  {
    std::unique_lock<std::shared_mutex> lock(commands_.at(command)->get_mutex());
    std::async(std::launch::async, [this]() { update(); }).get();
  }

  // Takes the points from the controller, as the hardware interface does. Returns how many it got.
  int receive_trajectory()
  {
    int points = 0;
    for (int i = 0; i < 100 && transfer_state() != TRANSFER_STATE_IN_MOTION; ++i) {
      update();
      if (transfer_state() == TRANSFER_STATE_NEW_TRAJECTORY) {
        set_transfer_state(TRANSFER_STATE_WAITING_FOR_POINT);
      } else if (transfer_state() == TRANSFER_STATE_TRANSFERRING) {
        ++points;
        set_transfer_state(TRANSFER_STATE_WAITING_FOR_POINT);
      } else if (transfer_state() == TRANSFER_STATE_TRANSFER_DONE) {
        set_transfer_state(TRANSFER_STATE_IN_MOTION);
      }
    }
    return points;
  }

  // The robot has stopped, and the goal runs from its first point to its last.
  void expect_executed_after_stop(const std::shared_ptr<Goal>& goal)
  {
    set_transfer_state(TRANSFER_STATE_DONE);
    update();
    EXPECT_EQ(transfer_state(), TRANSFER_STATE_IDLE);
    EXPECT_EQ(abort(), 0.0);
    EXPECT_EQ(receive_trajectory(), 3);
    set_transfer_state(TRANSFER_STATE_DONE);
    update();
    EXPECT_EQ(wait_for_result(goal), rclcpp_action::ResultCode::SUCCEEDED);
  }

  double transfer_state() const
  {
    return commands_.at("transfer_state")->get_optional().value();
  }

  void set_transfer_state(const double state)
  {
    ASSERT_TRUE(commands_.at("transfer_state")->set_value(state));
  }

  double abort() const
  {
    return commands_.at("abort")->get_optional().value();
  }

  void set_abort(const double abort)
  {
    ASSERT_TRUE(commands_.at("abort")->set_value(abort));
  }

  inline static const std::vector<std::string> JOINTS{
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };

  ur_controllers::PassthroughTrajectoryController controller_;
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> commands_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

// The end of the canceled trajectory used to be taken for the end of the new one, which was then reported as succeeded
// without any of its points having been sent.
TEST_F(PassthroughTrajectoryControllerTest, GoalSentRightAfterACancelWaitsForTheStop)
{
  const auto canceled_goal = send_goal();
  EXPECT_EQ(receive_trajectory(), 3);
  stop_timers();  // The new goal comes before the result of the canceled one was reported.
  cancel(canceled_goal);
  const auto new_goal = send_goal();

  // The robot is still moving
  update(10);
  EXPECT_EQ(transfer_state(), TRANSFER_STATE_IN_MOTION);
  EXPECT_EQ(abort(), 1.0);

  expect_executed_after_stop(new_goal);
  EXPECT_EQ(wait_for_result(canceled_goal), rclcpp_action::ResultCode::CANCELED);
}

// Waiting for the stop must not make the new goal impossible to get rid of.
TEST_F(PassthroughTrajectoryControllerTest, GoalWaitingForTheStopCanBeCanceled)
{
  const auto canceled_goal = send_goal();
  receive_trajectory();
  cancel(canceled_goal);
  const auto waiting_goal = send_goal();
  update(10);
  cancel(waiting_goal);
  EXPECT_EQ(wait_for_result(waiting_goal), rclcpp_action::ResultCode::CANCELED);
}

// The robot may still have points of an aborted trajectory, so the next goal has to wait for the stop there, too.
TEST_F(PassthroughTrajectoryControllerTest, GoalSentAfterAHardwareAbortWaitsForTheStop)
{
  const auto aborted_goal = send_goal();
  receive_trajectory();
  set_abort(1.0);
  update();
  expect_aborted(aborted_goal);

  const auto new_goal = send_goal();
  update(10);
  EXPECT_EQ(transfer_state(), TRANSFER_STATE_IN_MOTION);
  EXPECT_EQ(abort(), 1.0);
  expect_executed_after_stop(new_goal);
}

// The action callbacks run in another thread than update(). Here, a cancel and the next goal arrive while update() is
// writing a point of the first goal. The next goal lists its joints in another order.
TEST_F(PassthroughTrajectoryControllerTest, GoalReplacedWhileAPointIsWrittenIsExecuted)
{
  const auto canceled_goal = send_goal(make_goal(1.0));
  std::shared_ptr<Goal> new_goal;
  commands_.at("time_from_start")->set_on_set_command_limiter([&](const double value, bool&) {
    if (!new_goal) {
      cancel(canceled_goal);
      new_goal = send_goal(make_goal(2.0, true));
    }
    return value;
  });
  update();
  set_transfer_state(TRANSFER_STATE_WAITING_FOR_POINT);
  update();
  ASSERT_NE(new_goal, nullptr);
  expect_point(1.0, 1);

  update(10);
  EXPECT_EQ(abort(), 1.0);
  expect_executed_after_stop(new_goal);
  expect_point(2.0, 3);
  EXPECT_EQ(wait_for_result(canceled_goal), rclcpp_action::ResultCode::CANCELED);
}

// The same while update() is aborting the first goal.
TEST_F(PassthroughTrajectoryControllerTest, GoalReplacedWhileItIsAbortedIsExecuted)
{
  const auto first_goal = send_goal();
  std::shared_ptr<Goal> new_goal;
  receive_trajectory();
  set_abort(1.0);
  {
    const LogHook hook("aborting action", [&]() {
      cancel(first_goal);
      new_goal = send_goal();
    });
    update();
  }
  ASSERT_NE(new_goal, nullptr);

  update(10);
  expect_executed_after_stop(new_goal);
  EXPECT_EQ(wait_for_result(first_goal), rclcpp_action::ResultCode::CANCELED);
}

// A cancel that arrives after the end of the trajectory, but before its result was reported, used to be accepted. The
// client then never got a result.
TEST_F(PassthroughTrajectoryControllerTest, CancelAfterTheSuccessIsRejected)
{
  const auto goal = send_goal();
  receive_trajectory();
  const auto timers = stop_timers();
  ASSERT_FALSE(timers.empty());
  set_transfer_state(TRANSFER_STATE_DONE);
  update();
  EXPECT_EQ(cancel(goal), CancelResponse::ERROR_REJECTED);

  for (const auto& timer : timers) {
    timer->reset();
  }
  EXPECT_EQ(wait_for_result(goal), rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(PassthroughTrajectoryControllerTest, CancelAfterTheAbortIsRejected)
{
  const auto goal = send_goal();
  receive_trajectory();
  const auto timers = stop_timers();
  ASSERT_FALSE(timers.empty());
  set_abort(1.0);
  update();
  EXPECT_EQ(cancel(goal), CancelResponse::ERROR_REJECTED);

  for (const auto& timer : timers) {
    timer->reset();
  }
  expect_aborted(goal);
}

// The trajectory ends while the cancel callback runs. The client gets a result, and it matches the cancel response.
TEST_F(PassthroughTrajectoryControllerTest, TrajectoryThatEndsDuringACancelReportsAResult)
{
  const auto goal = send_goal();
  receive_trajectory();
  set_transfer_state(TRANSFER_STATE_DONE);
  int response = 0;
  {
    const LogHook hook("Cancelling active trajectory", [this]() { update(); });
    response = cancel(goal);
  }
  EXPECT_EQ(wait_for_result(goal), response == CancelResponse::ERROR_NONE ? rclcpp_action::ResultCode::CANCELED :
                                                                            rclcpp_action::ResultCode::SUCCEEDED);
}

// A transfer state that cannot be read does not say that the robot has stopped.
TEST_F(PassthroughTrajectoryControllerTest, UnreadableTransferStateDoesNotStartTheNextGoal)
{
  const auto canceled_goal = send_goal();
  receive_trajectory();
  cancel(canceled_goal);
  const auto new_goal = send_goal();
  update();
  update_while_locked("transfer_state");
  EXPECT_EQ(transfer_state(), TRANSFER_STATE_IN_MOTION);
  EXPECT_EQ(abort(), 1.0);
  expect_executed_after_stop(new_goal);
}

TEST_F(PassthroughTrajectoryControllerTest, UnreadableAbortFlagIsNoSuccess)
{
  const auto goal = send_goal();
  receive_trajectory();
  set_abort(1.0);
  set_transfer_state(TRANSFER_STATE_DONE);
  update_while_locked("abort");
  update();
  expect_aborted(goal);
}

// A late answer of the robot to an earlier cancel can end a trajectory that it has not received.
TEST_F(PassthroughTrajectoryControllerTest, GoalThatEndsBeforeItsPointsWereSentIsAborted)
{
  const auto goal = send_goal();
  update();
  EXPECT_EQ(transfer_state(), TRANSFER_STATE_NEW_TRAJECTORY);
  set_abort(1.0);
  update();
  expect_aborted(goal);
}

// An abort that is left over from an earlier trajectory does not belong to the next one.
TEST_F(PassthroughTrajectoryControllerTest, AbortRaisedBeforeTheGoalIsIgnored)
{
  set_abort(1.0);
  const auto goal = send_goal();
  update();
  EXPECT_EQ(abort(), 0.0);
  EXPECT_EQ(receive_trajectory(), 3);
}

TEST_F(PassthroughTrajectoryControllerTest, PositionThatIsNotANumberIsRejected)
{
  auto goal = make_goal();
  goal.trajectory.points[1].positions[2] = std::nan("");
  EXPECT_EQ(wait_for("the goal response", client_->async_send_goal(goal)), nullptr);
}

// A goal belongs to the activation that has accepted it. It used to stay without a result while the controller was off,
// and the robot moved as soon as the controller was on again.
TEST_F(PassthroughTrajectoryControllerTest, GoalAcceptedDuringADeactivationIsAborted)
{
  std::shared_ptr<Goal> goal;
  {
    const LogHook hook("Accepted new trajectory", [this]() { controller_.get_node()->deactivate(); });
    goal = send_goal();
  }
  EXPECT_EQ(wait_for_result(goal), rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(goal->result.result->error_code, FollowJointTrajectory::Result::INVALID_GOAL);

  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(receive_trajectory(), 0);
  send_goal();
  EXPECT_EQ(receive_trajectory(), 3);
}

TEST_F(PassthroughTrajectoryControllerTest, GoalAcceptedDuringARestartIsAborted)
{
  std::shared_ptr<Goal> goal;
  {
    const LogHook hook("Accepted new trajectory", [this]() {
      controller_.get_node()->deactivate();
      controller_.get_node()->activate();
    });
    goal = send_goal();
  }
  EXPECT_EQ(receive_trajectory(), 0);
  EXPECT_EQ(wait_for_result(goal), rclcpp_action::ResultCode::ABORTED);
}

// The hardware interface holds the lock of the abort command, so on_deactivate() can't write it and fails.
TEST_F(PassthroughTrajectoryControllerTest, GoalAcceptedDuringAFailedDeactivationIsAborted)
{
  std::shared_ptr<Goal> goal;
  {
    const LogHook hook("Accepted new trajectory", [this]() {
      std::unique_lock<std::shared_mutex> lock(commands_.at("abort")->get_mutex());
      std::async(std::launch::async, [this]() { controller_.get_node()->deactivate(); }).get();
    });
    goal = send_goal();
  }
  EXPECT_NE(controller_.get_node()->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(wait_for_result(goal), rclcpp_action::ResultCode::ABORTED);
}

// The controller is not inactive yet, but on_deactivate() will not run again for this goal.
TEST_F(PassthroughTrajectoryControllerTest, GoalSentBeforeTheDeactivationHasEndedIsRejected)
{
  GoalHandle::SharedPtr handle;
  controller_.get_node()->register_on_deactivate([&](const rclcpp_lifecycle::State& state) {
    const auto success = controller_.on_deactivate(state);
    handle = wait_for("the goal response", client_->async_send_goal(make_goal()));
    return success;
  });
  controller_.get_node()->deactivate();
  EXPECT_EQ(handle, nullptr);
}

int main(int argc, char* argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);

  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();

  return result;
}
