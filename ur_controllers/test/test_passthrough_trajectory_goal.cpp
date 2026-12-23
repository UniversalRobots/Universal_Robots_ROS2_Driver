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

#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_interface/controller_interface_params.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ur_controllers/passthrough_trajectory_controller.hpp"

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

class PassthroughTrajectoryGoalTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "passthrough_trajectory_goal_test";
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = controller_.define_custom_node_options();
    params.node_options.parameter_overrides(
        { { "joints", JOINTS }, { "state_interfaces", std::vector<std::string>{ "position" } } });
    ASSERT_EQ(controller_.init(params), controller_interface::return_type::OK);
    ASSERT_EQ(controller_.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    std::vector<hardware_interface::LoanedCommandInterface> commands;
    for (const auto& name : controller_.command_interface_configuration().names) {
      const auto separator = name.find('/');
      command_interfaces_.push_back(std::make_shared<hardware_interface::CommandInterface>(name.substr(0, separator),
                                                                                           name.substr(separator + 1)));
      commands.emplace_back(command_interfaces_.back(), []() {});
    }
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (const auto& name : controller_.state_interface_configuration().names) {
      const auto separator = name.find('/');
      state_interfaces_.push_back(
          std::make_shared<hardware_interface::StateInterface>(name.substr(0, separator), name.substr(separator + 1)));
      states.emplace_back(state_interfaces_.back());
    }
    controller_.assign_interfaces(std::move(commands), std::move(states));
    ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    client_node_ = std::make_shared<rclcpp::Node>("passthrough_trajectory_goal_test_client");
    client_ = rclcpp_action::create_client<FollowJointTrajectory>(client_node_, "passthrough_trajectory_goal_test/"
                                                                                "follow_joint_trajectory");
    executor_.add_node(controller_.get_node()->get_node_base_interface());
    executor_.add_node(client_node_);
    ASSERT_TRUE(client_->wait_for_action_server(std::chrono::seconds(20)));
  }

  void TearDown() override
  {
    if (controller_.get_node()) {
      controller_.get_node()->shutdown();
    }
    controller_.release_interfaces();
  }

  bool is_accepted(const FollowJointTrajectory::Goal& goal)
  {
    auto future = client_->async_send_goal(goal);
    if (executor_.spin_until_future_complete(future, std::chrono::seconds(20)) != rclcpp::FutureReturnCode::SUCCESS) {
      throw std::runtime_error("Timeout while waiting for the goal response");
    }
    return future.get() != nullptr;
  }

  const std::vector<std::string> JOINTS{ "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" };

  // Declared before controller_, so they outlive it
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_interfaces_;
  ur_controllers::PassthroughTrajectoryController controller_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

// update() reads the last point of every trajectory that has been accepted.
TEST_F(PassthroughTrajectoryGoalTest, TrajectoryWithoutPointsIsRejected)
{
  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = JOINTS;
  EXPECT_FALSE(is_accepted(goal));

  goal.trajectory.points.resize(1);
  goal.trajectory.points[0].positions.assign(JOINTS.size(), 0.1);
  goal.trajectory.points[0].time_from_start.sec = 1;
  EXPECT_TRUE(is_accepted(goal));
}

// Points carry no names, so a wrong name list would send a joint to the target of another one.
TEST_F(PassthroughTrajectoryGoalTest, JointNamesHaveToMatchTheControlledJoints)
{
  FollowJointTrajectory::Goal goal;
  goal.trajectory.points.resize(1);
  goal.trajectory.points[0].positions.assign(JOINTS.size(), 0.1);
  goal.trajectory.points[0].time_from_start.sec = 1;

  const std::vector<std::vector<std::string>> wrong_names{
    {},
    { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5" },
    { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_x" },
    { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_5" },
    { "gripper", "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6" },
    { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "gripper" },
    { "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_1" },
  };
  for (const auto& names : wrong_names) {
    goal.trajectory.joint_names = names;
    EXPECT_FALSE(is_accepted(goal)) << ::testing::PrintToString(names);
  }

  // The order is up to the client.
  goal.trajectory.joint_names = { "joint_6", "joint_1", "joint_5", "joint_2", "joint_4", "joint_3" };
  EXPECT_TRUE(is_accepted(goal));
}

int main(int argc, char* argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);

  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();

  return result;
}
