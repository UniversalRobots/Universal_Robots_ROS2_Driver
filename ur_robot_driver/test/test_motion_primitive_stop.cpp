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

#include <array>
#include <chrono>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

#include "ur_robot_driver/hardware_interface.hpp"

using MotionHelperType = motion_primitives_controllers::MotionHelperType;
using MotionType = motion_primitives_controllers::MotionType;

namespace
{
// The robot is replaced by a record of the motions it would execute.
class MotionPrimitiveStopHw : public ur_robot_driver::URPositionHardwareInterface
{
public:
  std::vector<size_t> executed;  ///< Number of motions in each executed sequence
  int stops_sent = 0;
  int keepalives_during_motion = 0;

  MotionPrimitiveStopHw()
  {
    motion_primitives_forward_controller_running_ = true;
    async_moprim_thread_shutdown_ = false;
  }

  bool send_moprim_stop() override
  {
    stops_sent++;
    return true;
  }

  void send_moprim_keepalive() override
  {
    keepalives_during_motion += in_motion_;
  }

  bool execute_moprim_sequence(const std::vector<std::shared_ptr<urcl::control::MotionPrimitive>>& sequence) override
  {
    executed.push_back(sequence.size());
    in_motion_ = true;
    handleMoprimCommands();  // one control cycle while the robot is moving
    in_motion_ = false;
    return true;
  }

  // What the controller writes, and write() hands over, one command per cycle
  void command(const double type, const double value = 0.1)
  {
    hw_moprim_commands_.fill(value);
    hw_moprim_commands_[0] = type;
    handleMoprimCommands();
  }

  void command_sequence(const size_t motions)
  {
    command(static_cast<double>(MotionHelperType::MOTION_SEQUENCE_START));
    for (size_t i = 0; i < motions; ++i) {
      command(MotionType::LINEAR_JOINT);
    }
    command(static_cast<double>(MotionHelperType::MOTION_SEQUENCE_END));
  }

  void stop_motion()
  {
    command(static_cast<double>(MotionHelperType::STOP_MOTION));
    command(static_cast<double>(MotionHelperType::RESET_STOP));
  }

  // Lets the async thread run until it has taken every queued command
  void run_async_thread()
  {
    async_moprim_thread_shutdown_ = false;
    std::thread thread(&MotionPrimitiveStopHw::asyncMoprimCmdThread, this);
    while (!moprim_cmd_queue_.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    async_moprim_thread_shutdown_ = true;
    thread.join();
  }

  bool collecting_sequence() const
  {
    return build_moprim_sequence_ || !moprim_sequence_.empty();
  }

  // What the async thread does when it is held up after its last look at the stop count
  void execute_collected_sequence()
  {
    std::array<double, 25> end;
    end.fill(0.1);
    end[0] = static_cast<double>(MotionHelperType::MOTION_SEQUENCE_END);
    processMoprimMotionCmd(end);
  }

private:
  bool in_motion_ = false;
};
}  // namespace

TEST(MotionPrimitiveStop, SequenceIsExecuted)
{
  MotionPrimitiveStopHw hw;
  hw.command_sequence(5);
  hw.run_async_thread();
  EXPECT_EQ(hw.executed, (std::vector<size_t>{ 5 }));
  EXPECT_EQ(hw.keepalives_during_motion, 0);  // The robot would drop the sequence
}

// The async thread takes one command every 10 ms, so a stop can arrive while the whole sequence is still queued.
TEST(MotionPrimitiveStop, MotionsQueuedBeforeAStopAreNotExecuted)
{
  MotionPrimitiveStopHw hw;
  hw.command_sequence(5);
  hw.stop_motion();
  EXPECT_EQ(hw.stops_sent, 1);
  hw.run_async_thread();
  EXPECT_TRUE(hw.executed.empty());
}

TEST(MotionPrimitiveStop, OnlyTheMotionsQueuedAfterAStopAreExecuted)
{
  MotionPrimitiveStopHw hw;
  hw.command_sequence(5);
  hw.stop_motion();
  hw.command_sequence(2);
  hw.run_async_thread();
  EXPECT_EQ(hw.executed, (std::vector<size_t>{ 2 }));
}

// A single motion has no start marker that would clear what was collected before the stop.
TEST(MotionPrimitiveStop, MotionAfterAStopIsNotAddedToTheStoppedSequence)
{
  MotionPrimitiveStopHw hw;
  hw.command(static_cast<double>(MotionHelperType::MOTION_SEQUENCE_START));
  hw.command(MotionType::LINEAR_JOINT);
  hw.run_async_thread();
  EXPECT_TRUE(hw.collecting_sequence());

  hw.stop_motion();
  // Invalid on purpose, so that it is not sent to the robot
  hw.command(MotionType::LINEAR_JOINT, std::numeric_limits<double>::quiet_NaN());
  hw.run_async_thread();
  EXPECT_FALSE(hw.collecting_sequence());
}

// The async thread looks for a stop, and then executes the sequence. If a stop comes in between, the robot has to get
// keepalives, so that it drops the sequence.
TEST(MotionPrimitiveStop, KeepaliveGoesOnDuringASequenceFromBeforeAStop)
{
  MotionPrimitiveStopHw hw;
  hw.command(static_cast<double>(MotionHelperType::MOTION_SEQUENCE_START));
  hw.command(MotionType::LINEAR_JOINT);
  hw.run_async_thread();
  hw.stop_motion();
  hw.execute_collected_sequence();
  EXPECT_EQ(hw.executed, (std::vector<size_t>{ 1 }));
  EXPECT_EQ(hw.keepalives_during_motion, 1);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
