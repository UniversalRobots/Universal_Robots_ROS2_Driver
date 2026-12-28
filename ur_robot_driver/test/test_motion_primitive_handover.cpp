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

#include <cmath>
#include <vector>

#include "ur_robot_driver/hardware_interface.hpp"

using MotionHelperType = motion_primitives_controllers::MotionHelperType;
using MotionType = motion_primitives_controllers::MotionType;

namespace
{
constexpr double START = static_cast<double>(MotionHelperType::MOTION_SEQUENCE_START);
constexpr double END = static_cast<double>(MotionHelperType::MOTION_SEQUENCE_END);
constexpr double MOVE = MotionType::LINEAR_JOINT;

class MotionPrimitiveHandoverHw : public ur_robot_driver::URPositionHardwareInterface
{
public:
  std::vector<double> taken;  ///< Type of each command the hardware interface has taken

  MotionPrimitiveHandoverHw()
  {
    non_blocking_read_ = true;
    packet_read_ = false;
    runtime_state_ = static_cast<uint32_t>(urcl::rtde_interface::RUNTIME_STATE::PLAYING);
    robot_program_running_ = true;
    stop_requested_ = false;
    position_controller_running_ = false;
    velocity_controller_running_ = false;
    torque_controller_running_ = false;
    freedrive_mode_controller_running_ = false;
    passthrough_trajectory_controller_running_ = false;
    tool_contact_controller_running_ = false;
    force_mode_task_frame_.fill(NO_NEW_CMD_);
    force_mode_disable_cmd_ = NO_NEW_CMD_;
    motion_primitives_forward_controller_running_ = true;
    ready_for_new_moprim_ = true;
    resetMoprimCmdInterfaces();
    hw_moprim_states_[1] = 1.0;
  }

  // One control cycle. The controller writes its next command if the hardware is ready, as in
  // MotionPrimitivesForwardController::update().
  void cycle(std::vector<double>& commands, const bool new_data_package)
  {
    if (new_data_package) {  // What read() does
      packet_read_ = true;
      hw_moprim_states_[1] = static_cast<double>(ready_for_new_moprim_);
    }
    if (hw_moprim_states_[1] == 1.0 && !commands.empty()) {
      hw_moprim_commands_.fill(0.1);
      hw_moprim_commands_[0] = commands.front();
      commands.erase(commands.begin());
    }
    const double type = hw_moprim_commands_[0];
    write(rclcpp::Time(), rclcpp::Duration(0, 0));
    if (!std::isnan(type) && std::isnan(hw_moprim_commands_[0])) {
      taken.push_back(type);
    }
  }
};
}  // namespace

// With blocking_read:=false, a control cycle can come without a new data package. write() sends nothing to the robot
// then.
TEST(MotionPrimitiveHandover, EveryCommandIsTakenWithoutADataPackageInEachCycle)
{
  const std::vector<double> sequence{ START, MOVE, MOVE, MOVE, END };
  for (const int cycles_per_package : { 1, 2, 3 }) {
    for (int first_package = 0; first_package < cycles_per_package; ++first_package) {
      MotionPrimitiveHandoverHw hw;
      std::vector<double> commands = sequence;
      for (int i = 0; i < 30; ++i) {
        hw.cycle(commands, i % cycles_per_package == first_package);
      }
      EXPECT_EQ(hw.taken, sequence) << "A data package every " << cycles_per_package << " cycles, the first in cycle "
                                    << first_package;
    }
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
