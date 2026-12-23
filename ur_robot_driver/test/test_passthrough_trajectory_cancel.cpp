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

#include <vector>

#include "ur_robot_driver/hardware_interface.hpp"

using urcl::control::TrajectoryControlMessage;
using urcl::control::TrajectoryResult;

namespace
{
constexpr double IDLE = 0.0;
constexpr double WAITING_FOR_POINT = 1.0;
constexpr double TRANSFERRING = 2.0;
constexpr double TRANSFER_DONE = 3.0;
constexpr double IN_MOTION = 4.0;
constexpr double DONE = 5.0;
constexpr double NEW_TRAJECTORY = 6.0;
constexpr int RATE = 500;

// The robot is replaced by a record of what it would receive.
class TrajectoryCancelHw : public ur_robot_driver::URPositionHardwareInterface
{
public:
  int cancels_sent = 0;
  std::vector<double> points_sent;  ///< Position of the first joint of each point
  std::vector<double> times_sent;
  bool connected = true;
  bool start_fails = false;

  TrajectoryCancelHw()
  {
    passthrough_cancel_timeout_cycles_ = 5 * RATE;
    passthrough_trajectory_transfer_state_ = IN_MOTION;
    passthrough_trajectory_abort_ = 0.0;
    passthrough_trajectory_size_ = 0.0;
  }

  bool send_trajectory_control(const TrajectoryControlMessage message, int) override
  {
    cancels_sent += message == TrajectoryControlMessage::TRAJECTORY_CANCEL;
    return connected && !(start_fails && message == TrajectoryControlMessage::TRAJECTORY_START);
  }

  bool send_trajectory_point(const urcl::vector6d_t& positions, const urcl::vector6d_t&, const urcl::vector6d_t*,
                             const double time) override
  {
    if (connected) {
      points_sent.push_back(positions[0]);
      times_sent.push_back(time);
    }
    return connected;
  }

  // What write() does for the passthrough trajectory controller
  void write_cycles(const int cycles = 1)
  {
    for (int i = 0; i < cycles; ++i) {
      handle_trajectory_result();
      check_passthrough_trajectory_controller();
    }
  }

  void robot_says(const TrajectoryResult result)
  {
    trajectory_done_callback(result);
  }

  void request_abort()
  {
    passthrough_trajectory_abort_ = 1.0;
  }

  // What the controller writes for a new goal
  void start_next_trajectory(const size_t size = 1)
  {
    passthrough_trajectory_size_ = size;
    passthrough_trajectory_abort_ = 0.0;
    passthrough_trajectory_transfer_state_ = NEW_TRAJECTORY;
  }

  // What the controller writes for each point
  void post_point(const double position)
  {
    ASSERT_EQ(passthrough_trajectory_transfer_state_, WAITING_FOR_POINT);
    passthrough_trajectory_positions_.fill(position);
    passthrough_trajectory_velocities_.fill(0.0);
    passthrough_trajectory_accelerations_.fill(0.0);
    passthrough_trajectory_time_from_start_ = position;
    passthrough_trajectory_transfer_state_ = TRANSFERRING;
  }

  // Starts a trajectory and transfers its first points. Point i has the position i and is due after i seconds.
  void transfer_points(const size_t size, const int points)
  {
    start_next_trajectory(size);
    write_cycles();
    for (int i = 1; i <= points; ++i) {
      post_point(i);
      write_cycles();
    }
  }

  void set_state(const double state)
  {
    passthrough_trajectory_transfer_state_ = state;
  }

  double state() const
  {
    return passthrough_trajectory_transfer_state_;
  }

  bool aborted() const
  {
    return passthrough_trajectory_abort_ == 1.0;
  }
};
}  // namespace

// The robot answers each cancel, and the answers to repeated ones would end the next trajectory.
TEST(PassthroughTrajectoryCancel, CancelIsSentOnceUntilTheRobotAnswers)
{
  TrajectoryCancelHw hw;
  hw.request_abort();
  hw.write_cycles(RATE);
  EXPECT_EQ(hw.cancels_sent, 1);
  EXPECT_EQ(hw.state(), IN_MOTION);

  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
  hw.write_cycles(RATE);
  EXPECT_EQ(hw.cancels_sent, 1);
  EXPECT_EQ(hw.state(), DONE);
}

TEST(PassthroughTrajectoryCancel, UnansweredCancelIsSentAgain)
{
  TrajectoryCancelHw hw;
  hw.request_abort();
  hw.write_cycles(5 * RATE);
  EXPECT_EQ(hw.cancels_sent, 1);
  hw.write_cycles();
  EXPECT_EQ(hw.cancels_sent, 2);
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
  hw.write_cycles();
  EXPECT_EQ(hw.state(), DONE);
}

TEST(PassthroughTrajectoryCancel, CancelThatCouldNotBeSentIsRetried)
{
  TrajectoryCancelHw hw;
  hw.connected = false;
  hw.request_abort();
  hw.write_cycles(3);
  EXPECT_EQ(hw.cancels_sent, 3);
  hw.connected = true;
  hw.write_cycles(3);
  EXPECT_EQ(hw.cancels_sent, 4);
}

// The trajectory ended on its own while the cancel was on its way. The answer to the cancel is still to come.
TEST(PassthroughTrajectoryCancel, ResultSentBeforeTheCancelArrivedIsNotTheAnswer)
{
  TrajectoryCancelHw hw;
  hw.request_abort();
  hw.write_cycles();
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_SUCCESS);
  hw.write_cycles(10);
  EXPECT_EQ(hw.state(), IN_MOTION);
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
  hw.write_cycles();
  EXPECT_EQ(hw.state(), DONE);
}

TEST(PassthroughTrajectoryCancel, FinishedTrajectoryIsDone)
{
  // A very short trajectory can end before the controller has seen that its last point has been read.
  for (const double state : { WAITING_FOR_POINT, TRANSFER_DONE, IN_MOTION }) {
    TrajectoryCancelHw hw;
    hw.transfer_points(3, 3);
    hw.set_state(state);
    hw.write_cycles();
    hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_SUCCESS);
    hw.write_cycles(10);
    EXPECT_EQ(hw.state(), DONE);
    EXPECT_FALSE(hw.aborted());
    EXPECT_EQ(hw.points_sent, (std::vector<double>{ 1.0, 2.0, 3.0 }));
    EXPECT_EQ(hw.cancels_sent, 0);
  }
}

// The robot's answer to an earlier trajectory arrives after the controller has posted the last point of this one, and
// before that point has been read.
TEST(PassthroughTrajectoryCancel, SuccessBeforeTheLastPointWasSentAborts)
{
  for (const size_t size : { 1, 3 }) {
    TrajectoryCancelHw hw;
    hw.transfer_points(size, size - 1);
    hw.post_point(size);
    hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_SUCCESS);
    hw.write_cycles();
    EXPECT_TRUE(hw.aborted());
    EXPECT_NE(hw.state(), DONE);
    EXPECT_EQ(hw.points_sent.size(), size - 1);
    EXPECT_EQ(hw.cancels_sent, 1);

    hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
    hw.write_cycles();
    EXPECT_TRUE(hw.aborted());
    EXPECT_EQ(hw.state(), DONE);
  }
}

// The same before this trajectory has been started. The points that have been sent belong to the earlier one.
TEST(PassthroughTrajectoryCancel, SuccessBeforeTheFirstPointWasRequestedAborts)
{
  TrajectoryCancelHw hw;
  hw.transfer_points(3, 3);
  hw.start_next_trajectory(3);
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_SUCCESS);
  hw.write_cycles();
  EXPECT_TRUE(hw.aborted());
  EXPECT_NE(hw.state(), DONE);
}

TEST(PassthroughTrajectoryCancel, StartThatCouldNotBeSentAborts)
{
  TrajectoryCancelHw hw;
  hw.start_fails = true;
  hw.transfer_points(2, 1);
  EXPECT_TRUE(hw.aborted());
  hw.write_cycles(10);
  EXPECT_TRUE(hw.points_sent.empty());
  EXPECT_EQ(hw.cancels_sent, 1);
}

TEST(PassthroughTrajectoryCancel, PointThatCouldNotBeSentAborts)
{
  TrajectoryCancelHw hw;
  hw.transfer_points(2, 1);
  hw.connected = false;
  hw.post_point(2.0);
  hw.write_cycles();
  EXPECT_TRUE(hw.aborted());
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_SUCCESS);
  hw.write_cycles();
  EXPECT_TRUE(hw.aborted());
  EXPECT_NE(hw.state(), DONE);

  hw.connected = true;
  hw.write_cycles(10);
  EXPECT_EQ(hw.points_sent, (std::vector<double>{ 1.0 }));
}

// One controller manager can run two robots
TEST(PassthroughTrajectoryCancel, TwoRobotsReceiveTheirOwnTrajectories)
{
  TrajectoryCancelHw first;
  TrajectoryCancelHw second;
  first.transfer_points(3, 1);
  second.transfer_points(2, 2);
  for (const double position : { 2.0, 3.0 }) {
    first.post_point(position);
    first.write_cycles();
    second.write_cycles();
  }
  EXPECT_EQ(first.points_sent, (std::vector<double>{ 1.0, 2.0, 3.0 }));
  EXPECT_EQ(first.times_sent, (std::vector<double>{ 1.0, 1.0, 1.0 }));
  EXPECT_EQ(second.points_sent, (std::vector<double>{ 1.0, 2.0 }));
  EXPECT_EQ(second.times_sent, (std::vector<double>{ 1.0, 1.0 }));
}

// The robot reports CANCELED on its own when it refuses a trajectory. That is no success.
TEST(PassthroughTrajectoryCancel, TrajectoryTheRobotDidNotFinishIsAborted)
{
  for (const auto result :
       { TrajectoryResult::TRAJECTORY_RESULT_CANCELED, TrajectoryResult::TRAJECTORY_RESULT_FAILURE }) {
    TrajectoryCancelHw hw;
    hw.robot_says(result);
    hw.write_cycles(10);
    EXPECT_TRUE(hw.aborted());
    EXPECT_EQ(hw.cancels_sent, 1);
    EXPECT_EQ(hw.state(), IN_MOTION);

    hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
    hw.write_cycles();
    EXPECT_TRUE(hw.aborted());
    EXPECT_EQ(hw.state(), DONE);
  }
}

// The robot refuses a trajectory while a cancel is on its way. Its answer to the cancel comes when the next trajectory
// has been started already. That trajectory must not look like a finished one.
TEST(PassthroughTrajectoryCancel, LateAnswerToACancelAbortsTheNextTrajectory)
{
  TrajectoryCancelHw hw;
  hw.request_abort();
  hw.write_cycles();
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
  hw.write_cycles();
  EXPECT_EQ(hw.state(), DONE);

  hw.start_next_trajectory();
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
  hw.write_cycles();
  EXPECT_TRUE(hw.aborted());
  EXPECT_EQ(hw.state(), NEW_TRAJECTORY);
  EXPECT_EQ(hw.cancels_sent, 2);

  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
  hw.write_cycles();
  EXPECT_TRUE(hw.aborted());
  EXPECT_EQ(hw.state(), DONE);
}

// There is no trajectory it could belong to, and an abort left behind would cancel the next one.
TEST(PassthroughTrajectoryCancel, ResultWithoutATrajectoryIsIgnored)
{
  TrajectoryCancelHw hw;
  hw.set_state(IDLE);
  hw.robot_says(TrajectoryResult::TRAJECTORY_RESULT_CANCELED);
  hw.write_cycles(10);
  EXPECT_EQ(hw.state(), IDLE);
  EXPECT_FALSE(hw.aborted());
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
