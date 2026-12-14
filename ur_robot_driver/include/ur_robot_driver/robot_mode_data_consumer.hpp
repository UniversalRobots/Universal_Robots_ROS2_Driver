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

#ifndef UR_ROBOT_DRIVER__ROBOT_MODE_DATA_CONSUMER_HPP_
#define UR_ROBOT_DRIVER__ROBOT_MODE_DATA_CONSUMER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "ur_client_library/primary/primary_consumer.h"
#include "ur_client_library/primary/robot_message/error_code_message.h"
#include "ur_client_library/primary/robot_state/robot_mode_data.h"
#include "ur_client_library/ur/datatypes.h"
#include "ur_msgs/msg/control_mode.hpp"

namespace ur_robot_driver
{
/*!
 * \brief Copy of one RobotModeData package of the primary interface, without the reserved bytes.
 *
 * The default values are the values that the driver reports until the first package arrives.
 */
struct RobotModeDataSnapshot
{
  uint64_t timestamp{ 0 };
  bool is_real_robot_connected{ false };
  bool is_real_robot_enabled{ false };
  bool is_robot_power_on{ false };
  bool is_emergency_stopped{ false };
  bool is_protective_stopped{ false };
  bool is_program_running{ false };
  bool is_program_paused{ false };
  int8_t robot_mode{ static_cast<int8_t>(urcl::RobotMode::UNKNOWN) };
  uint8_t control_mode{ ur_msgs::msg::ControlMode::UNKNOWN };
  double target_speed_fraction{ 0.0 };
  double speed_scaling{ 0.0 };
  double target_speed_fraction_limit{ 0.0 };
};

//! Name of the GPIO group that holds the state interfaces of the RobotModeData.
inline constexpr char ROBOT_MODE_DATA_GPIO[] = "robot_mode_data";

//! Number of state interfaces in the RobotModeData group.
inline constexpr size_t ROBOT_MODE_DATA_INTERFACE_COUNT = 13;

//! Names of the state interfaces. They are the field names of ur_msgs/msg/RobotModeDataMsg, in the same sequence.
inline constexpr std::array<const char*, ROBOT_MODE_DATA_INTERFACE_COUNT> ROBOT_MODE_DATA_INTERFACE_NAMES = {
  "timestamp",
  "is_robot_connected",
  "is_real_robot_enabled",
  "is_power_on_robot",
  "is_emergency_stopped",
  "is_protective_stopped",
  "is_program_running",
  "is_program_paused",
  "robot_mode",
  "control_mode",
  "target_speed_fraction",
  "speed_scaling",
  "target_speed_fraction_limit",
};

/*!
 * \brief Convert a snapshot to the values of the state interfaces.
 *
 * The sequence is that of ROBOT_MODE_DATA_INTERFACE_NAMES. A double holds the timestamp exactly up to 2^53.
 */
inline std::array<double, ROBOT_MODE_DATA_INTERFACE_COUNT> toInterfaceValues(const RobotModeDataSnapshot& data)
{
  return { static_cast<double>(data.timestamp),
           data.is_real_robot_connected ? 1.0 : 0.0,
           data.is_real_robot_enabled ? 1.0 : 0.0,
           data.is_robot_power_on ? 1.0 : 0.0,
           data.is_emergency_stopped ? 1.0 : 0.0,
           data.is_protective_stopped ? 1.0 : 0.0,
           data.is_program_running ? 1.0 : 0.0,
           data.is_program_paused ? 1.0 : 0.0,
           static_cast<double>(data.robot_mode),
           static_cast<double>(data.control_mode),
           data.target_speed_fraction,
           data.speed_scaling,
           data.target_speed_fraction_limit };
}

/*!
 * \brief Receives the RobotModeData of the primary interface and keeps the last package.
 *
 * The consumer is registered against the PrimaryClient, so the receive thread of that client calls consume() at
 * approximately 10 Hz. The realtime thread reads the last package with tryGet(), which does not block.
 */
class RobotModeDataConsumer : public urcl::primary_interface::PrimaryConsumer
{
public:
  bool consume(urcl::primary_interface::RobotModeData& pkg) override
  {
    RobotModeDataSnapshot data;
    data.timestamp = pkg.timestamp_;
    data.is_real_robot_connected = pkg.is_real_robot_connected_;
    data.is_real_robot_enabled = pkg.is_real_robot_enabled_;
    data.is_robot_power_on = pkg.is_robot_power_on_;
    data.is_emergency_stopped = pkg.is_emergency_stopped_;
    data.is_protective_stopped = pkg.is_protective_stopped_;
    data.is_program_running = pkg.is_program_running_;
    data.is_program_paused = pkg.is_program_paused_;
    data.robot_mode = pkg.robot_mode_;
    data.control_mode = pkg.control_mode_;
    data.target_speed_fraction = pkg.target_speed_fraction_;
    data.speed_scaling = pkg.speed_scaling_;
    data.target_speed_fraction_limit = pkg.target_speed_fraction_limit_;
    // All fields change together under one lock, so a reader never gets fields from two different packages.
    data_.set(data);
    return true;
  }

  /*!
   * \brief Ignore the error codes.
   *
   * The PrimaryClient has its own consumer, which logs each error code. Without this override, the default
   * implementation logs each error code a second time.
   */
  bool consume(urcl::primary_interface::ErrorCodeMessage& /*pkg*/) override
  {
    return true;
  }

  /*!
   * \brief Get the last package without a block.
   *
   * \returns The last package, or std::nullopt if the receive thread holds the lock at this moment.
   */
  std::optional<RobotModeDataSnapshot> tryGet() const
  {
    return data_.try_get();
  }

private:
  realtime_tools::RealtimeThreadSafeBox<RobotModeDataSnapshot> data_;
};
}  // namespace ur_robot_driver
#endif  // UR_ROBOT_DRIVER__ROBOT_MODE_DATA_CONSUMER_HPP_
