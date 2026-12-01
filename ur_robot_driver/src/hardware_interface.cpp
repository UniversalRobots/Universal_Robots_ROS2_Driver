// Copyright 2019, FZI Forschungszentrum Informatik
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
 * \author  Lovro Ivanov lovro.ivanov@gmail.com
 * \author  Andy Zelenak zelenak@picknik.ai
 * \author  Marvin Große Besselmann grosse@fzi.de
 * \date    2020-11-9
 *
 * \author  Mathias Fuhrer mathias.fuhrer@b-robotized.de
 * \date    2025-05-28 – Added support for usage with motion_primitives_controller
 *
 */
//----------------------------------------------------------------------
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ur_client_library/exceptions.h"
#include "ur_client_library/ur/datatypes.h"
#include "ur_client_library/ur/tool_communication.h"
#include "ur_client_library/ur/version_information.h"
#include "ur_client_library/ur/robot_receive_timeout.h"

#include <rclcpp/logging.hpp>
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "ur_robot_driver/hardware_interface.hpp"
#include "ur_robot_driver/mode_compatibility.hpp"
#include "ur_robot_driver/tool_contact_request.hpp"
#include "ur_robot_driver/urcl_log_handler.hpp"

namespace rtde = urcl::rtde_interface;

namespace ur_robot_driver
{

RobotTypeWithSeries robotTypeFromString(const std::string& robot_type_str)
{
  if (robot_type_str == "ur3") {
    return { urcl::RobotType::UR3, urcl::RobotSeries::CB3 };
  } else if (robot_type_str == "ur3e") {
    return { urcl::RobotType::UR3, urcl::RobotSeries::E_SERIES };
  } else if (robot_type_str == "ur5") {
    return { urcl::RobotType::UR5, urcl::RobotSeries::CB3 };
  } else if (robot_type_str == "ur5e") {
    return { urcl::RobotType::UR5, urcl::RobotSeries::E_SERIES };
  } else if (robot_type_str == "ur7e") {  // UR7e reports as UR5
    return { urcl::RobotType::UR5, urcl::RobotSeries::E_SERIES };
  } else if (robot_type_str == "ur10") {
    return { urcl::RobotType::UR10, urcl::RobotSeries::CB3 };
  } else if (robot_type_str == "ur10e") {
    return { urcl::RobotType::UR10, urcl::RobotSeries::E_SERIES };
  } else if (robot_type_str == "ur12e") {  // UR12e reports as UR10
    return { urcl::RobotType::UR10, urcl::RobotSeries::E_SERIES };
  } else if (robot_type_str == "ur16e") {
    return { urcl::RobotType::UR16, urcl::RobotSeries::E_SERIES };
  } else if (robot_type_str == "ur15") {
    return { urcl::RobotType::UR15, urcl::RobotSeries::UR_SERIES };
  } else if (robot_type_str == "ur18") {
    return { urcl::RobotType::UR18, urcl::RobotSeries::UR_SERIES };
  } else if (robot_type_str == "ur20") {
    return { urcl::RobotType::UR20, urcl::RobotSeries::UR_SERIES };
  } else if (robot_type_str == "ur30") {
    return { urcl::RobotType::UR30, urcl::RobotSeries::UR_SERIES };
  } else if (robot_type_str == "ur8long") {
    return { urcl::RobotType::UR8LONG, urcl::RobotSeries::UR_SERIES };
  } else if (robot_type_str == "ur10g-1750") {
    return { urcl::RobotType::UR10G_1750, urcl::RobotSeries::G_SERIES };
  } else if (robot_type_str == "ur17g-1300") {
    return { urcl::RobotType::UR17G_1300, urcl::RobotSeries::G_SERIES };
  } else if (robot_type_str == "ur18g-950") {
    return { urcl::RobotType::UR18G_950, urcl::RobotSeries::G_SERIES };
  } else {
    throw std::invalid_argument("Unknown robot type: " + robot_type_str);
  }
}

URPositionHardwareInterface::URPositionHardwareInterface()
{
  mode_compatibility_ = createModeCompatibilityMatrix();
}

URPositionHardwareInterface::~URPositionHardwareInterface()
{
}

hardware_interface::CallbackReturn
URPositionHardwareInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams& params)
{
  if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  // Obtain the tf_prefix which is needed for the logging handler so that log messages from different arms are
  // distiguishable in the log
  const std::string tf_prefix = info_.hardware_parameters.at("tf_prefix");
  registerUrclLogHandler(tf_prefix);

  info_ = params.hardware_info;

  // initialize
  urcl_joint_positions_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  urcl_joint_velocities_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  urcl_joint_efforts_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  urcl_ft_sensor_measurements_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  urcl_tcp_pose_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  urcl_position_commands_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  urcl_position_commands_old_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  resetHardwareInterfaceState();

  speed_scaling_combined_ = 0.0;
  actual_dig_out_bits_copy_.fill(0.0);
  actual_dig_in_bits_copy_.fill(0.0);
  safety_status_bits_copy_.fill(0.0);
  analog_io_types_copy_.fill(0.0);
  robot_status_bits_copy_.fill(0.0);
  tool_analog_input_types_copy_.fill(0.0);
  tool_analog_input_.fill(0.0);
  standard_analog_input_.fill(0.0);
  standard_analog_output_.fill(0.0);
  tool_output_voltage_copy_ = 0.0;
  robot_mode_copy_ = 0.0;
  safety_mode_copy_ = 0.0;
  tool_mode_copy_ = 0.0;
  tool_output_current_ = 0.0;
  tool_temperature_ = 0.0;
  robot_program_running_copy_ = 0.0;
  get_robot_software_version_major_ = 0.0;
  get_robot_software_version_minor_ = 0.0;
  get_robot_software_version_bugfix_ = 0.0;
  get_robot_software_version_build_ = 0.0;

  io_async_success_ = 0.0;
  scaling_async_success_ = 0.0;
  resend_robot_program_async_success_ = 0.0;
  hand_back_control_async_success_ = 0.0;
  payload_async_success_ = 0.0;
  friction_model_async_success_ = 0.0;
  gravity_async_success_ = 0.0;
  zero_ftsensor_async_success_ = 0.0;
  pausing_ramp_up_increment_ = 0.01;
  trajectory_joint_positions_.reserve(32768);
  trajectory_joint_velocities_.reserve(32768);
  trajectory_joint_accelerations_.reserve(32768);

  for (const hardware_interface::ComponentInfo& joint : info_.joints) {
    auto has_cmd_interface = [](const hardware_interface::ComponentInfo& joint, const std::string& interface_name) {
      auto it = find_if(
          joint.command_interfaces.begin(), joint.command_interfaces.end(),
          [&interface_name](const hardware_interface::InterfaceInfo& obj) { return obj.name == interface_name; });
      return it != joint.command_interfaces.end();
    };

    if (!has_cmd_interface(joint, hardware_interface::HW_IF_POSITION)) {
      RCLCPP_FATAL(rclcpp::get_logger("URPositionHardwareInterface"),
                   "Joint '%s' does not contain a '%s' command interface.", joint.name.c_str(),
                   hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!has_cmd_interface(joint, hardware_interface::HW_IF_VELOCITY)) {
      RCLCPP_FATAL(rclcpp::get_logger("URPositionHardwareInterface"),
                   "Joint '%s' does not contain a '%s' command interface.", joint.name.c_str(),
                   hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    // We treat the torque command interface as optional here for now. This should ensure backwards
    // compatibility with older descriptions.

    auto has_state_interface = [](const hardware_interface::ComponentInfo& joint, const std::string& interface_name) {
      auto it = find_if(
          joint.state_interfaces.begin(), joint.state_interfaces.end(),
          [&interface_name](const hardware_interface::InterfaceInfo& obj) { return obj.name == interface_name; });
      return it != joint.state_interfaces.end();
    };

    if (!has_state_interface(joint, hardware_interface::HW_IF_POSITION)) {
      RCLCPP_FATAL(rclcpp::get_logger("URPositionHardwareInterface"),
                   "Joint '%s' does not contain a '%s' state interface.", joint.name.c_str(),
                   hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!has_state_interface(joint, hardware_interface::HW_IF_VELOCITY)) {
      RCLCPP_FATAL(rclcpp::get_logger("URPositionHardwareInterface"),
                   "Joint '%s' does not contain a '%s' state interface.", joint.name.c_str(),
                   hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (!has_state_interface(joint, hardware_interface::HW_IF_EFFORT)) {
      RCLCPP_FATAL(rclcpp::get_logger("URPositionHardwareInterface"),
                   "Joint '%s' does not contain a '%s' state interface.", joint.name.c_str(),
                   hardware_interface::HW_IF_EFFORT);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr>
URPositionHardwareInterface::on_export_state_interfaces()
{
  auto exported_interfaces = hardware_interface::SystemInterface::on_export_state_interfaces();
  // The values still live in the member variables below. Each exported handle is paired with its member and
  // updated from it in read().
  state_mirrors_.clear();
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    add_state_mirror(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &urcl_joint_positions_[i]);

    add_state_mirror(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &urcl_joint_velocities_[i]);

    add_state_mirror(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &urcl_joint_efforts_[i]);
  }

  // Obtain the tf_prefix from the urdf so that we can have the general interface multiple times
  // NOTE using the tf_prefix at this point is some kind of workaround. One should actually go through the list of gpio
  // state interface in info_ and match them accordingly
  const std::string tf_prefix = info_.hardware_parameters.at("tf_prefix");
  add_state_mirror(tf_prefix + "speed_scaling", "speed_scaling_factor", &speed_scaling_combined_);

  for (auto& sensor : info_.sensors) {
    if (sensor.name == tf_prefix + "tcp_fts_sensor") {
      const std::vector<std::string> fts_names = {
        "force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"
      };
      for (uint32_t j = 0; j < 6; ++j) {
        add_state_mirror(sensor.name, fts_names[j], &urcl_ft_sensor_measurements_[j]);
      }
    }
  }

  for (size_t i = 0; i < actual_dig_out_bits_copy_.size(); ++i) {
    add_state_mirror(tf_prefix + "gpio", "digital_output_" + std::to_string(i), &actual_dig_out_bits_copy_[i]);
  }

  for (size_t i = 0; i < STANDARD_DIGITAL_INPUT_COUNT; ++i) {
    add_state_mirror(tf_prefix + "gpio", "digital_input_" + std::to_string(i), &actual_dig_in_bits_copy_[i]);
  }

  // Bits 18-20 are B0 B1 B2 (T1_DI0 Left, T1_DI1 Center, T1_DI2 Right).
  // Bits 21-22 are SB3 SB4 (T1_CI0, T1_CI1): a configurable safety-rated 2PE that can be used as the Freedrive pair.
  // Bit 23 is SD, T1_CONNECTED, Smart Panel detect.
  for (size_t i = 0; i < T1_CONFIGURABLE_DIGITAL_INPUT_COUNT; ++i) {
    add_state_mirror(tf_prefix + "gpio", "tool_t1_configurable_digital_input_" + std::to_string(i),
                     &actual_dig_in_bits_copy_[T1_CONFIGURABLE_DIGITAL_INPUT_BIT + i]);
  }
  for (size_t i = 0; i < T1_SMART_PANEL_DIGITAL_INPUT_COUNT; ++i) {
    add_state_mirror(tf_prefix + "gpio", "tool_t1_digital_input_" + std::to_string(i),
                     &actual_dig_in_bits_copy_[T1_SMART_PANEL_DIGITAL_INPUT_BIT + i]);
  }
  add_state_mirror(tf_prefix + "gpio", "tool_t1_connected", &actual_dig_in_bits_copy_[T1_CONNECTED_BIT]);

  for (size_t i = 0; i < 11; ++i) {
    add_state_mirror(tf_prefix + "gpio", "safety_status_bit_" + std::to_string(i), &safety_status_bits_copy_[i]);
  }

  for (size_t i = 0; i < 4; ++i) {
    add_state_mirror(tf_prefix + "gpio", "analog_io_type_" + std::to_string(i), &analog_io_types_copy_[i]);
    add_state_mirror(tf_prefix + "gpio", "robot_status_bit_" + std::to_string(i), &robot_status_bits_copy_[i]);
  }

  for (size_t i = 0; i < 2; ++i) {
    add_state_mirror(tf_prefix + "gpio", "tool_analog_input_type_" + std::to_string(i),
                     &tool_analog_input_types_copy_[i]);

    add_state_mirror(tf_prefix + "gpio", "tool_analog_input_" + std::to_string(i), &tool_analog_input_[i]);

    add_state_mirror(tf_prefix + "gpio", "standard_analog_input_" + std::to_string(i), &standard_analog_input_[i]);

    add_state_mirror(tf_prefix + "gpio", "standard_analog_output_" + std::to_string(i), &standard_analog_output_[i]);
  }

  add_state_mirror(tf_prefix + "gpio", "tool_output_voltage", &tool_output_voltage_copy_);
  add_state_mirror(tf_prefix + "gpio", "tool_flange_type", &tool_flange_type_);
  add_state_mirror(tf_prefix + "gpio", "tool_output_voltage_2", &tool_output_voltage_2_copy_);
  add_state_mirror(tf_prefix + "gpio", "tool_output_current_2", &tool_output_current_2_);

  add_state_mirror(tf_prefix + "gpio", "robot_mode", &robot_mode_copy_);

  add_state_mirror(tf_prefix + "gpio", "safety_mode", &safety_mode_copy_);

  add_state_mirror(tf_prefix + "gpio", "tool_mode", &tool_mode_copy_);

  add_state_mirror(tf_prefix + "gpio", "tool_output_current", &tool_output_current_);

  add_state_mirror(tf_prefix + "gpio", "tool_temperature", &tool_temperature_);

  add_state_mirror(tf_prefix + "system_interface", "initialized", &system_interface_initialized_);

  add_state_mirror(tf_prefix + "gpio", "program_running", &robot_program_running_copy_);

  add_state_mirror(tf_prefix + "tcp_pose", "position.x", &urcl_tcp_pose_[0]);
  add_state_mirror(tf_prefix + "tcp_pose", "position.y", &urcl_tcp_pose_[1]);
  add_state_mirror(tf_prefix + "tcp_pose", "position.z", &urcl_tcp_pose_[2]);
  add_state_mirror(tf_prefix + "tcp_pose", "orientation.x", &tcp_rotation_buffer.x);
  add_state_mirror(tf_prefix + "tcp_pose", "orientation.y", &tcp_rotation_buffer.y);
  add_state_mirror(tf_prefix + "tcp_pose", "orientation.z", &tcp_rotation_buffer.z);
  add_state_mirror(tf_prefix + "tcp_pose", "orientation.w", &tcp_rotation_buffer.w);

  add_state_mirror(tf_prefix + "get_robot_software_version", "get_version_major", &get_robot_software_version_major_);

  add_state_mirror(tf_prefix + "get_robot_software_version", "get_version_minor", &get_robot_software_version_minor_);

  add_state_mirror(tf_prefix + "get_robot_software_version", "get_version_bugfix", &get_robot_software_version_bugfix_);

  add_state_mirror(tf_prefix + "get_robot_software_version", "get_version_build", &get_robot_software_version_build_);

  add_state_mirror(tf_prefix + TOOL_CONTACT_GPIO, "tool_contact_result", &tool_contact_result_);

  add_state_mirror(tf_prefix + TOOL_CONTACT_GPIO, "tool_contact_state", &tool_contact_state_);

  add_state_mirror(tf_prefix + "payload", "mass", &rtde_payload_mass_);
  add_state_mirror(tf_prefix + "payload", "cog.x", &rtde_payload_cog_[0]);
  add_state_mirror(tf_prefix + "payload", "cog.y", &rtde_payload_cog_[1]);
  add_state_mirror(tf_prefix + "payload", "cog.z", &rtde_payload_cog_[2]);
  add_state_mirror(tf_prefix + "payload", "inertia.ixx", &rtde_payload_inertia_[0]);
  add_state_mirror(tf_prefix + "payload", "inertia.iyy", &rtde_payload_inertia_[1]);
  add_state_mirror(tf_prefix + "payload", "inertia.izz", &rtde_payload_inertia_[2]);
  add_state_mirror(tf_prefix + "payload", "inertia.ixy", &rtde_payload_inertia_[3]);
  add_state_mirror(tf_prefix + "payload", "inertia.ixz", &rtde_payload_inertia_[4]);
  add_state_mirror(tf_prefix + "payload", "inertia.iyz", &rtde_payload_inertia_[5]);
  // Motion primitives stuff
  add_state_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "execution_status", &hw_moprim_states_[0]);
  add_state_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "ready_for_new_primitive", &hw_moprim_states_[1]);

  return exported_interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr> URPositionHardwareInterface::on_export_command_interfaces()
{
  auto exported_interfaces = hardware_interface::SystemInterface::on_export_command_interfaces();
  // The values still live in the member variables below. Each exported handle is paired with its member. Commands
  // handled in the real-time loop are synchronized in write(), the asynchronous ones in checkAsyncIO().
  command_mirrors_.clear();
  async_command_mirrors_.clear();
  auto has_cmd_interface = [](const hardware_interface::ComponentInfo& joint, const std::string& interface_name) {
    auto it =
        find_if(joint.command_interfaces.begin(), joint.command_interfaces.end(),
                [&interface_name](const hardware_interface::InterfaceInfo& obj) { return obj.name == interface_name; });
    return it != joint.command_interfaces.end();
  };
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    add_command_mirror(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &urcl_position_commands_[i]);

    add_command_mirror(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &urcl_velocity_commands_[i]);

    if (has_cmd_interface(info_.joints[i], hardware_interface::HW_IF_EFFORT)) {
      add_command_mirror(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &urcl_torque_commands_[i]);
    }
  }
  // Obtain the tf_prefix from the urdf so that we can have the general interface multiple times
  // NOTE using the tf_prefix at this point is some kind of workaround. One should actually go through the list of gpio
  // command interface in info_ and match them accordingly
  const std::string tf_prefix = info_.hardware_parameters.at("tf_prefix");

  add_async_command_mirror(tf_prefix + "gpio", "io_async_success", &io_async_success_);

  add_async_command_mirror(tf_prefix + "speed_scaling", "target_speed_fraction_cmd", &target_speed_fraction_cmd_);

  add_async_command_mirror(tf_prefix + "speed_scaling", "target_speed_fraction_async_success", &scaling_async_success_);

  add_async_command_mirror(tf_prefix + "resend_robot_program", "resend_robot_program_cmd", &resend_robot_program_cmd_);

  add_async_command_mirror(tf_prefix + "resend_robot_program", "resend_robot_program_async_success",
                           &resend_robot_program_async_success_);
  add_async_command_mirror(tf_prefix + "hand_back_control", "hand_back_control_cmd", &hand_back_control_cmd_);

  add_async_command_mirror(tf_prefix + "hand_back_control", "hand_back_control_async_success",
                           &hand_back_control_async_success_);

  add_async_command_mirror(tf_prefix + "payload", "mass", &payload_mass_);
  add_async_command_mirror(tf_prefix + "payload", "cog.x", &payload_center_of_gravity_[0]);
  add_async_command_mirror(tf_prefix + "payload", "cog.y", &payload_center_of_gravity_[1]);
  add_async_command_mirror(tf_prefix + "payload", "cog.z", &payload_center_of_gravity_[2]);
  add_async_command_mirror(tf_prefix + "payload", "inertia.ixx", &payload_inertia_[0]);
  add_async_command_mirror(tf_prefix + "payload", "inertia.iyy", &payload_inertia_[1]);
  add_async_command_mirror(tf_prefix + "payload", "inertia.izz", &payload_inertia_[2]);
  add_async_command_mirror(tf_prefix + "payload", "inertia.ixy", &payload_inertia_[3]);
  add_async_command_mirror(tf_prefix + "payload", "inertia.ixz", &payload_inertia_[4]);
  add_async_command_mirror(tf_prefix + "payload", "inertia.iyz", &payload_inertia_[5]);
  add_async_command_mirror(tf_prefix + "payload", "transition_time", &payload_transition_time_);
  add_async_command_mirror(tf_prefix + "payload", "payload_async_success", &payload_async_success_);

  for (size_t i = 0; i < friction_model_viscous_.size(); ++i) {
    add_async_command_mirror(tf_prefix + "friction_model", "viscous_" + std::to_string(i), &friction_model_viscous_[i]);
  }
  for (size_t i = 0; i < friction_model_coulomb_.size(); ++i) {
    add_async_command_mirror(tf_prefix + "friction_model", "coulomb_" + std::to_string(i), &friction_model_coulomb_[i]);
  }
  add_async_command_mirror(tf_prefix + "friction_model", "async_success", &friction_model_async_success_);

  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "task_frame_x", &force_mode_task_frame_[0]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "task_frame_y", &force_mode_task_frame_[1]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "task_frame_z", &force_mode_task_frame_[2]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "task_frame_rx", &force_mode_task_frame_[3]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "task_frame_ry", &force_mode_task_frame_[4]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "task_frame_rz", &force_mode_task_frame_[5]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "selection_vector_x", &force_mode_selection_vector_[0]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "selection_vector_y", &force_mode_selection_vector_[1]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "selection_vector_z", &force_mode_selection_vector_[2]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "selection_vector_rx", &force_mode_selection_vector_[3]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "selection_vector_ry", &force_mode_selection_vector_[4]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "selection_vector_rz", &force_mode_selection_vector_[5]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "wrench_x", &force_mode_wrench_[0]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "wrench_y", &force_mode_wrench_[1]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "wrench_z", &force_mode_wrench_[2]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "wrench_rx", &force_mode_wrench_[3]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "wrench_ry", &force_mode_wrench_[4]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "wrench_rz", &force_mode_wrench_[5]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "type", &force_mode_type_);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "limits_x", &force_mode_limits_[0]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "limits_y", &force_mode_limits_[1]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "limits_z", &force_mode_limits_[2]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "limits_rx", &force_mode_limits_[3]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "limits_ry", &force_mode_limits_[4]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "limits_rz", &force_mode_limits_[5]);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "force_mode_async_success", &force_mode_async_success_);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "disable_cmd", &force_mode_disable_cmd_);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "damping", &force_mode_damping_);
  add_command_mirror(tf_prefix + FORCE_MODE_GPIO, "gain_scaling", &force_mode_gain_scaling_);

  add_async_command_mirror(tf_prefix + "gravity", "x", &gravity_vector_[0]);
  add_async_command_mirror(tf_prefix + "gravity", "y", &gravity_vector_[1]);
  add_async_command_mirror(tf_prefix + "gravity", "z", &gravity_vector_[2]);
  add_async_command_mirror(tf_prefix + "gravity", "gravity_async_success", &gravity_async_success_);

  for (size_t i = 0; i < standard_dig_out_bits_cmd_.size(); ++i) {
    add_async_command_mirror(tf_prefix + "gpio", "standard_digital_output_cmd_" + std::to_string(i),
                             &standard_dig_out_bits_cmd_[i]);
  }

  for (size_t i = 0; i < 2; ++i) {
    add_async_command_mirror(tf_prefix + "gpio", "standard_analog_output_cmd_" + std::to_string(i),
                             &standard_analog_output_cmd_[i]);
  }
  add_async_command_mirror(tf_prefix + "gpio", "analog_output_domain_cmd", &analog_output_domain_cmd_);

  add_async_command_mirror(tf_prefix + "gpio", "tool_voltage_cmd", &tool_voltage_cmd_);
  add_async_command_mirror(tf_prefix + "gpio", "tool_voltage_t2_cmd", &tool_voltage_t2_cmd_);

  add_async_command_mirror(tf_prefix + "zero_ftsensor", "zero_ftsensor_cmd", &zero_ftsensor_cmd_);

  add_async_command_mirror(tf_prefix + "zero_ftsensor", "zero_ftsensor_async_success", &zero_ftsensor_async_success_);

  add_async_command_mirror(tf_prefix + FREEDRIVE_MODE_GPIO, "async_success", &freedrive_mode_async_success_);

  add_async_command_mirror(tf_prefix + FREEDRIVE_MODE_GPIO, "enable", &freedrive_mode_enable_);

  add_async_command_mirror(tf_prefix + FREEDRIVE_MODE_GPIO, "abort", &freedrive_mode_abort_);

  add_command_mirror(tf_prefix + PASSTHROUGH_GPIO, "transfer_state", &passthrough_trajectory_transfer_state_);

  add_command_mirror(tf_prefix + PASSTHROUGH_GPIO, "time_from_start", &passthrough_trajectory_time_from_start_);
  add_command_mirror(tf_prefix + PASSTHROUGH_GPIO, "abort", &passthrough_trajectory_abort_);

  add_command_mirror(tf_prefix + PASSTHROUGH_GPIO, "trajectory_size", &passthrough_trajectory_size_);

  for (size_t i = 0; i < 6; ++i) {
    add_command_mirror(tf_prefix + PASSTHROUGH_GPIO, "setpoint_positions_" + std::to_string(i),
                       &passthrough_trajectory_positions_[i]);
  }

  for (size_t i = 0; i < 6; ++i) {
    add_command_mirror(tf_prefix + PASSTHROUGH_GPIO, "setpoint_velocities_" + std::to_string(i),
                       &passthrough_trajectory_velocities_[i]);
  }

  for (size_t i = 0; i < 6; ++i) {
    add_command_mirror(tf_prefix + PASSTHROUGH_GPIO, "setpoint_accelerations_" + std::to_string(i),
                       &passthrough_trajectory_accelerations_[i]);
  }

  add_command_mirror(tf_prefix + TWIST_GPIO, "linear_velocity_x", &urcl_twist_commands_[0]);
  add_command_mirror(tf_prefix + TWIST_GPIO, "linear_velocity_y", &urcl_twist_commands_[1]);
  add_command_mirror(tf_prefix + TWIST_GPIO, "linear_velocity_z", &urcl_twist_commands_[2]);
  add_command_mirror(tf_prefix + TWIST_GPIO, "angular_velocity_x", &urcl_twist_commands_[3]);
  add_command_mirror(tf_prefix + TWIST_GPIO, "angular_velocity_y", &urcl_twist_commands_[4]);
  add_command_mirror(tf_prefix + TWIST_GPIO, "angular_velocity_z", &urcl_twist_commands_[5]);

  add_command_mirror(tf_prefix + TOOL_CONTACT_GPIO, "tool_contact_set_state", &tool_contact_set_state_);

  // Motion primitives stuff
  // Command for motion type (motion_type)
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "motion_type", &hw_moprim_commands_[0]);
  // Joint position commands (q1, q2, ..., q6)
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "q1", &hw_moprim_commands_[1]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "q2", &hw_moprim_commands_[2]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "q3", &hw_moprim_commands_[3]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "q4", &hw_moprim_commands_[4]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "q5", &hw_moprim_commands_[5]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "q6", &hw_moprim_commands_[6]);
  // Position commands (pos_x, pos_y, pos_z, pos_qx, pos_qy, pos_qz, pos_qz)
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_x", &hw_moprim_commands_[7]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_y", &hw_moprim_commands_[8]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_z", &hw_moprim_commands_[9]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_qx", &hw_moprim_commands_[10]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_qy", &hw_moprim_commands_[11]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_qz", &hw_moprim_commands_[12]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_qw", &hw_moprim_commands_[13]);
  // Via Position commands for circula motion
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_via_x", &hw_moprim_commands_[14]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_via_y", &hw_moprim_commands_[15]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_via_z", &hw_moprim_commands_[16]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_via_qx", &hw_moprim_commands_[17]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_via_qy", &hw_moprim_commands_[18]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_via_qz", &hw_moprim_commands_[19]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "pos_via_qw", &hw_moprim_commands_[20]);
  // Other command parameters (blend_radius, velocity, acceleration, move_time)
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "blend_radius", &hw_moprim_commands_[21]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "velocity", &hw_moprim_commands_[22]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "acceleration", &hw_moprim_commands_[23]);
  add_command_mirror(tf_prefix + HW_IF_MOTION_PRIMITIVES, "move_time", &hw_moprim_commands_[24]);

  // Synchronize the async_success results after their commands. Controllers set the result to ASYNC_WAITING before
  // writing a command, so reading the commands first guarantees that a new command comes with its ASYNC_WAITING, and
  // the result written for it is published. Publishing the results last also clears a handled command before the
  // controller can see the result and send the next one.
  std::stable_partition(async_command_mirrors_.begin(), async_command_mirrors_.end(), [](const CommandMirror& mirror) {
    return mirror.handle->get_interface_name().find("async_success") == std::string::npos;
  });

  freedrive_mode_abort_handle_ = get_command_interface_handle(tf_prefix + FREEDRIVE_MODE_GPIO + "/abort");

  return exported_interfaces;
}

void URPositionHardwareInterface::add_state_mirror(const std::string& prefix, const std::string& name, double* value)
{
  // Throws if the description does not declare the interface.
  const auto& handle = get_state_interface_handle(prefix + "/" + name);
  // Exporting happens before the real-time loop starts, so blocking is fine here.
  set_state(handle, *value, true);
  state_mirrors_.push_back({ handle, value });
}

void URPositionHardwareInterface::add_command_mirror(const std::string& prefix, const std::string& name, double* value)
{
  command_mirrors_.push_back(make_command_mirror(prefix, name, value));
}

void URPositionHardwareInterface::add_async_command_mirror(const std::string& prefix, const std::string& name,
                                                           double* value)
{
  async_command_mirrors_.push_back(make_command_mirror(prefix, name, value));
}

URPositionHardwareInterface::CommandMirror URPositionHardwareInterface::make_command_mirror(const std::string& prefix,
                                                                                            const std::string& name,
                                                                                            double* value)
{
  // Throws if the description does not declare the interface.
  const auto& handle = get_command_interface_handle(prefix + "/" + name);
  // Start from the member's initial value, as the raw-pointer export did.
  set_command(handle, *value, true);
  return { handle, value, *value, false };
}

void URPositionHardwareInterface::push_state_mirrors()
{
  for (const auto& mirror : state_mirrors_) {
    // A failed update is repeated with the current value in the next cycle.
    set_state(mirror.handle, *mirror.value, false);
  }
}

void URPositionHardwareInterface::pull_command_mirrors(std::vector<CommandMirror>& mirrors, const bool blocking)
{
  for (auto& mirror : mirrors) {
    if (mirror.dirty) {
      // The hardware changed this command, but could not publish the change yet. Reading the interface now would
      // undo that change, so retry publishing it instead.
      if (set_command(mirror.handle, *mirror.value, blocking)) {
        mirror.synced = *mirror.value;
        mirror.dirty = false;
      }
      continue;
    }
    double value;
    if (get_command(mirror.handle, value, blocking)) {
      *mirror.value = value;
      mirror.synced = value;
    }
  }
}

void URPositionHardwareInterface::push_command_mirrors(std::vector<CommandMirror>& mirrors, const bool blocking)
{
  for (auto& mirror : mirrors) {
    // Only publish values the hardware changed itself. Everything else may have been written by a controller since it
    // was read.
    const bool changed = !(*mirror.value == mirror.synced || (std::isnan(*mirror.value) && std::isnan(mirror.synced)));
    if (!changed && !mirror.dirty) {
      continue;
    }
    if (set_command(mirror.handle, *mirror.value, blocking)) {
      mirror.synced = *mirror.value;
      mirror.dirty = false;
    } else {
      mirror.dirty = true;
    }
  }
}

hardware_interface::CallbackReturn
URPositionHardwareInterface::on_configure(const rclcpp_lifecycle::State& previous_state)
{
  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Starting ...please wait...");

  resetHardwareInterfaceState();

  const auto timeout_it = info_.hardware_parameters.find("non_blocking_read_timeout");
  double non_blocking_read_timeout = 0.04;
  if (timeout_it != info_.hardware_parameters.end()) {
    try {
      size_t parsed_characters = 0;
      non_blocking_read_timeout = std::stod(timeout_it->second, &parsed_characters);
      if (parsed_characters != timeout_it->second.size() || !std::isfinite(non_blocking_read_timeout)) {
        throw std::invalid_argument("value is not a finite number");
      }
      if (non_blocking_read_timeout > 0.0 &&
          static_cast<long double>(non_blocking_read_timeout) >=
              static_cast<long double>(std::numeric_limits<int64_t>::max()) / 1'000'000'000.0L) {
        RCLCPP_ERROR(get_logger(), "Given duration exceeds the range of signed 64-bit nanoseconds");
        return hardware_interface::CallbackReturn::ERROR;
      }
    } catch (const std::invalid_argument& e) {
      RCLCPP_ERROR(get_logger(), "Invalid value '%s' for hardware parameter 'non_blocking_read_timeout': %s",
                   timeout_it->second.c_str(), e.what());
      return hardware_interface::CallbackReturn::ERROR;
    } catch (const std::out_of_range& e) {
      RCLCPP_ERROR(get_logger(), "Value '%s' for hardware parameter 'non_blocking_read_timeout' is out of range: %s",
                   timeout_it->second.c_str(), e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  non_blocking_read_timeout_ = non_blocking_read_timeout > 0.0 ?
                                   rclcpp::Duration::from_seconds(non_blocking_read_timeout) :
                                   rclcpp::Duration(0, 0);
  if (non_blocking_read_timeout > 0.0 && non_blocking_read_timeout_.nanoseconds() == 0) {
    RCLCPP_ERROR(get_logger(), "Positive non_blocking_read_timeout is below nanosecond resolution");
    return hardware_interface::CallbackReturn::ERROR;
  }

  return configureHardwareResources();
}

hardware_interface::CallbackReturn URPositionHardwareInterface::configureHardwareResources()
{
  // The robot's IP address.
  const std::string robot_ip = info_.hardware_parameters["robot_ip"];
  // Path to the urscript code that will be sent to the robot
  const std::string script_filename = info_.hardware_parameters["script_filename"];
  // Path to the file containing the recipe used for requesting RTDE outputs.
  const std::string output_recipe_filename = info_.hardware_parameters["output_recipe_filename"];
  // Path to the file containing the recipe used for requesting RTDE inputs.
  const std::string input_recipe_filename = info_.hardware_parameters["input_recipe_filename"];
  // Start robot in headless mode. This does not require the 'External Control' URCap to be running
  // on the robot, but this will send the URScript to the robot directly. On e-Series robots this
  // requires the robot to run in 'remote-control' mode.
  const bool headless_mode =
      (info_.hardware_parameters["headless_mode"] == "true") || (info_.hardware_parameters["headless_mode"] == "True");
  // Port that will be opened to communicate between the driver and the robot controller.
  const int reverse_port = stoi(info_.hardware_parameters["reverse_port"]);
  // The driver will offer an interface to receive the program's URScript on this port.
  const int script_sender_port = stoi(info_.hardware_parameters["script_sender_port"]);

  use_currents_as_efforts_ = ((info_.hardware_parameters["use_currents_as_efforts"] == "true") ||
                              (info_.hardware_parameters["use_currents_as_efforts"] == "True"));

  // The ip address of the host the driver runs on
  std::string reverse_ip = info_.hardware_parameters["reverse_ip"];
  if (reverse_ip == "0.0.0.0") {
    reverse_ip = "";
  }

  // Port (on the host pc) of the trajectory interface
  const int trajectory_port = stoi(info_.hardware_parameters["trajectory_port"]);

  // Port (on the host PC) that will be used to forward script commands from the driver to the robot
  const int script_command_port = stoi(info_.hardware_parameters["script_command_port"]);

  // Enables non_blocking_read mode. Should only be used with combined_robot_hw. Disables error generated when read
  // returns without any data, sets the read timeout to zero, and synchronises read/write operations. Enabling this when
  // not used with combined_robot_hw can suppress important errors and affect real-time performance.
  non_blocking_read_ = (info_.hardware_parameters["non_blocking_read"] == "true") ||
                       (info_.hardware_parameters["non_blocking_read"] == "True");
  if (non_blocking_read_) {
    get_data_package = [this]() { return ur_driver_->getDataPackage(*data_package_buffer_); };
  } else {
    get_data_package = [this]() { return ur_driver_->getDataPackageBlocking(data_package_buffer_); };
  }

  // Specify gain for servoing to position in joint space.
  // A higher gain can sharpen the trajectory.
  const int servoj_gain = stoi(info_.hardware_parameters["servoj_gain"]);
  // Specify lookahead time for servoing to position in joint space.
  // A longer lookahead time can smooth the trajectory.
  const double servoj_lookahead_time = stod(info_.hardware_parameters["servoj_lookahead_time"]);

  const bool use_tool_communication = (info_.hardware_parameters["use_tool_communication"] == "true") ||
                                      (info_.hardware_parameters["use_tool_communication"] == "True");
  // Empty means "do not set a startup voltage". A value is applied whether or not tool communication
  // is enabled: with it, the control script sets the voltage; without it, the driver sends the
  // voltage once the control program has connected.
  startup_tool_voltage_t2_.reset();
  startup_tool_voltage_t2_sent_ = false;
  startup_tool_voltage_t2_error_reported_ = false;
  const auto tool_voltage_t2_it = info_.hardware_parameters.find("tool_voltage_t2");
  const std::string tool_voltage_t2_parameter =
      tool_voltage_t2_it == info_.hardware_parameters.end() ? "" : tool_voltage_t2_it->second;

  // Hash of the calibration reported by the robot. This is used for validating the robot
  // description is using the correct calibration. If the robot's calibration doesn't match this
  // hash, an error will be printed. You can use the robot as usual, however Cartesian poses of the
  // endeffector might be inaccurate. See the "ur_calibration" package on help how to generate your
  // own hash matching your actual robot.
  const std::string calibration_checksum = info_.hardware_parameters["kinematics/hash"];

  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Initializing driver...");
  std::string ur_type = info_.hardware_parameters["ur_type"];
  auto expected_type = robotTypeFromString(ur_type);
  try {
    auto input_recipe = urcl::rtde_interface::RTDEClient::readRecipe(input_recipe_filename);
    auto output_recipe = urcl::rtde_interface::RTDEClient::readRecipe(output_recipe_filename);

    if (!use_currents_as_efforts_) {
      if (expected_type.robot_series == urcl::RobotSeries::CB3) {
        RCLCPP_WARN_STREAM(rclcpp::get_logger("URPositionHardwareInterface"), "Using actual joint torques as efforts "
                                                                              "requested on a CB3 robot. This is not "
                                                                              "supported and will fail to initialize. "
                                                                              "Please set the parameter "
                                                                              "'use_currents_as_efforts' to true.");
      }
      if (std::find(output_recipe.begin(), output_recipe.end(), "actual_current_as_torque") == output_recipe.end()) {
        output_recipe.push_back("actual_current_as_torque");
      }
    }

    std::unique_ptr<urcl::ToolCommSetup> tool_comm_setup;
    if (use_tool_communication) {
      tool_comm_setup = std::make_unique<urcl::ToolCommSetup>();

      using ToolVoltageT = std::underlying_type<urcl::ToolVoltage>::type;

      // Tool voltage on connector T0, applied when the UR program starts. Only evaluated when
      // use_tool_communication is true. std::stoi("12.5") returns 12, so the whole string has to
      // be consumed and the value has to be exactly 0, 12 or 24.
      const std::string& tool_voltage_parameter = info_.hardware_parameters["tool_voltage"];
      std::size_t parsed_chars = 0;
      const ToolVoltageT tool_voltage = std::stoi(tool_voltage_parameter, &parsed_chars);
      if (parsed_chars != tool_voltage_parameter.size() ||
          (tool_voltage != 0 && tool_voltage != 12 && tool_voltage != 24)) {
        throw std::invalid_argument("tool_voltage must be exactly 0, 12 or 24, got '" + tool_voltage_parameter + "'");
      }
      tool_comm_setup->setToolVoltage(static_cast<urcl::ToolVoltage>(tool_voltage));

      using ParityT = std::underlying_type<urcl::Parity>::type;

      // Parity used for tool communication. Will be set as soon as the UR-Program on the robot is
      // started. Can be 0 (None), 1 (odd) and 2 (even).
      //
      // Note: This parameter is only evaluated, when the parameter "use_tool_communication"
      // is set to TRUE.  Then, this parameter is required.
      const ParityT parity = std::stoi(info_.hardware_parameters["tool_parity"]);
      tool_comm_setup->setParity(static_cast<urcl::Parity>(parity));

      // Baud rate used for tool communication. Will be set as soon as the UR-Program on the robot is
      // started. See UR documentation for valid baud rates.
      //
      // Note: This parameter is only evaluated, when the parameter "use_tool_communication"
      // is set to TRUE.  Then, this parameter is required.
      const int baud_rate = std::stoi(info_.hardware_parameters["tool_baud_rate"]);
      tool_comm_setup->setBaudRate(static_cast<uint32_t>(baud_rate));

      // Number of stop bits used for tool communication. Will be set as soon as the UR-Program on the robot is
      // started. Can be 1 or 2.
      //
      // Note: This parameter is only evaluated, when the parameter "use_tool_communication"
      // is set to TRUE.  Then, this parameter is required.
      const int stop_bits = std::stoi(info_.hardware_parameters["tool_stop_bits"]);
      tool_comm_setup->setStopBits(static_cast<uint32_t>(stop_bits));

      // Number of idle chars for the RX unit used for tool communication. Will be set as soon as the UR-Program on the
      // robot is started. Valid values: min=1.0, max=40.0
      //
      // Note: This parameter is only evaluated, when the parameter "use_tool_communication"
      // is set to TRUE.  Then, this parameter is required.
      const int rx_idle_chars = std::stoi(info_.hardware_parameters["tool_rx_idle_chars"]);
      tool_comm_setup->setRxIdleChars(rx_idle_chars);

      // Number of idle chars for the TX unit used for tool communication. Will be set as soon as the UR-Program on the
      // robot is started. Valid values: min=0.0, max=40.0
      //
      // Note: This parameter is only evaluated, when the parameter "use_tool_communication"
      // is set to TRUE.  Then, this parameter is required.
      const int tx_idle_chars = std::stoi(info_.hardware_parameters["tool_tx_idle_chars"]);
      tool_comm_setup->setTxIdleChars(tx_idle_chars);
    }

    // Connector T2 is independent of tool communication. std::stoi("48.5") returns 48, so the whole
    // string has to be consumed. With tool communication the control script sets the voltage and the
    // UrDriver constructor throws unless the robot reports Tool Flange V2. Without it, the value is
    // sent when the control program connects, which also requires PolyScope X 10.15.
    if (!tool_voltage_t2_parameter.empty()) {
      std::size_t parsed_chars = 0;
      const int tool_voltage_t2 = std::stoi(tool_voltage_t2_parameter, &parsed_chars);
      if (parsed_chars != tool_voltage_t2_parameter.size() ||
          (tool_voltage_t2 != 0 && tool_voltage_t2 != 24 && tool_voltage_t2 != 48)) {
        throw std::invalid_argument("tool_voltage_t2 must be exactly 0, 24 or 48, got '" + tool_voltage_t2_parameter +
                                    "'");
      }
      if (use_tool_communication) {
        tool_comm_setup->setToolVoltageT2(static_cast<urcl::ToolVoltage>(tool_voltage_t2));
      } else {
        startup_tool_voltage_t2_ = tool_voltage_t2;
      }
    }

    rtde_comm_has_been_started_ = false;
    urcl::UrDriverConfiguration driver_config;
    driver_config.robot_ip = robot_ip;
    driver_config.script_file = script_filename;
    driver_config.output_recipe = output_recipe;
    driver_config.input_recipe = input_recipe;
    driver_config.headless_mode = headless_mode;
    driver_config.reverse_port = static_cast<uint32_t>(reverse_port);
    driver_config.script_sender_port = static_cast<uint32_t>(script_sender_port);
    driver_config.trajectory_port = static_cast<uint32_t>(trajectory_port);
    driver_config.script_command_port = static_cast<uint32_t>(script_command_port);
    driver_config.reverse_ip = reverse_ip;
    driver_config.servoj_gain = static_cast<uint32_t>(servoj_gain);
    driver_config.servoj_lookahead_time = servoj_lookahead_time;
    driver_config.non_blocking_read = non_blocking_read_;
    driver_config.tool_comm_setup = std::move(tool_comm_setup);
    driver_config.handle_program_state =
        std::bind(&URPositionHardwareInterface::handleRobotProgramState, this, std::placeholders::_1);
    ur_driver_ = std::make_shared<urcl::UrDriver>(driver_config);
    configureToolConnectorT2();
    if (startup_tool_voltage_t2_.has_value() && !tool_t2_supported_) {
      throw std::runtime_error("tool_voltage_t2 is set, but connector T2 is not available on this robot. It requires "
                               "PolyScope X 10.15 or later and Tool Flange V2.");
    }
    data_package_buffer_ = std::make_unique<rtde::DataPackage>(ur_driver_->getRTDEOutputRecipe());
  } catch (urcl::ToolCommNotAvailable& e) {
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("URPositionHardwareInterface"), "See parameter use_tool_communication");

    return hardware_interface::CallbackReturn::ERROR;
  } catch (urcl::RTDEInvalidKeyException& e) {
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("URPositionHardwareInterface"), e.what());
    if (std::find(e.invalid_keys.begin(), e.invalid_keys.end(), "actual_current_as_torque") != e.invalid_keys.end()) {
      RCLCPP_FATAL_STREAM(rclcpp::get_logger("URPositionHardwareInterface"), "The robot declined the RTDE key "
                                                                             "'actual_current_as_torque'. This is "
                                                                             "required for "
                                                                             "using actual joint torques as efforts. "
                                                                             "Please use a newer version of the UR "
                                                                             "robot software "
                                                                             "(5.23.0 / 10.11.0 or newer) or set the "
                                                                             "parameter 'use_currents_as_efforts' to "
                                                                             "true.");
    }
    return hardware_interface::CallbackReturn::ERROR;
  } catch (urcl::UrException& e) {
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("URPositionHardwareInterface"), e.what());
    return hardware_interface::CallbackReturn::ERROR;
    // URCL throws std::runtime_error for a T0 voltage other than 0/12/24 or a T2 voltage other than 0/24/48.
  } catch (const std::exception& e) {
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("URPositionHardwareInterface"), e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  // Timeout before the reverse interface will be dropped by the robot
  receive_timeout_ = urcl::RobotReceiveTimeout::sec(std::stof(info_.hardware_parameters["robot_receive_timeout"]));
  //
  // Export version information to state interfaces
  version_info_ = ur_driver_->getVersion();
  get_robot_software_version_major_ = version_info_.major;
  get_robot_software_version_minor_ = version_info_.minor;
  get_robot_software_version_build_ = version_info_.build;
  get_robot_software_version_bugfix_ = version_info_.bugfix;

  auto robot_type = ur_driver_->getPrimaryClient()->getRobotType();
  auto robot_series = ur_driver_->getPrimaryClient()->getRobotSeries();

  bool verify_robot_model = false;
  if (info_.hardware_parameters.find("verify_robot_model") != info_.hardware_parameters.end()) {
    verify_robot_model =
        (info_.hardware_parameters["verify_robot_model"] == "true") || (info_.hardware_parameters["verify_robot_"
                                                                                                  "model"] == "True");
  }
  if (verify_robot_model) {
    if (robot_type != expected_type.robot_type || expected_type.robot_series != robot_series) {
      RCLCPP_FATAL_STREAM(rclcpp::get_logger("URPositionHardwareInterface"),
                          "The connected robot is of type '"
                              << robotTypeString(robot_type) << "' and version " << version_info_
                              << " but the driver was configured for type '" << ur_type
                              << "'. Please check the 'ur_type' parameter and make sure it matches your "
                                 "actual robot. This can lead to critical inaccuracies of tcp positions.");
      ur_driver_.reset();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  control_box_type_ = ur_driver_->getPrimaryClient()->getControlBoxType();

  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Calibration checksum: '%s'.",
              calibration_checksum.c_str());
  // check calibration
  // https://github.com/UniversalRobots/Universal_Robots_ROS_Driver/blob/c3378599d5fa73a261328b326392e847f312ab6b/ur_robot_driver/src/hardware_interface.cpp#L296-L309
  if (ur_driver_->checkCalibration(calibration_checksum)) {
    RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Calibration checked successfully.");
  } else {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("URPositionHardwareInterface"),

                        "The calibration parameters of the connected robot don't match the ones from the given "
                        "kinematics config file. Please be aware that this can lead to critical inaccuracies of tcp "
                        "positions. Use the ur_calibration tool to extract the correct calibration from the robot and "
                        "pass that into the description. See "
                        "[https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_calibration/"
                        "README.md] for details.");
  }

  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Initializing InstructionExecutor");
  instruction_executor_ = std::make_shared<urcl::InstructionExecutor>(ur_driver_);

  if (!use_currents_as_efforts_) {
    if ((version_info_.major == 5 && version_info_.minor < 23) ||
        (version_info_.major == 10 && version_info_.minor < 11) || version_info_.major < 5) {
      RCLCPP_ERROR(get_logger(),
                   "Driver configured to use actual torques as efforts, which is not supported by this software "
                   "version %s. Please use version 5.23.0 / 10.11.0 or newer for this feature.",
                   version_info_.toString().c_str());
      instruction_executor_.reset();
      ur_driver_.reset();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  async_thread_ = std::make_shared<std::thread>(&URPositionHardwareInterface::asyncThread, this);

  // Start async thread for sending motion primitives
  async_moprim_cmd_thread_ = std::make_shared<std::thread>(&URPositionHardwareInterface::asyncMoprimCmdThread, this);

  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "System successfully started!");

  ur_driver_->registerTrajectoryDoneCallback(
      std::bind(&URPositionHardwareInterface::trajectory_done_callback, this, std::placeholders::_1));

  ur_driver_->registerToolContactResultCallback(
      std::bind(&URPositionHardwareInterface::tool_contact_callback, this, std::placeholders::_1));

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
URPositionHardwareInterface::on_activate(const rclcpp_lifecycle::State& previous_state)
{
  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Activating HW interface");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
URPositionHardwareInterface::on_cleanup(const rclcpp_lifecycle::State& previous_state)
{
  RCLCPP_DEBUG(rclcpp::get_logger("URPositionHardwareInterface"), "on_cleanup");
  return stop();
}

hardware_interface::CallbackReturn URPositionHardwareInterface::on_error(const rclcpp_lifecycle::State& previous_state)
{
  RCLCPP_DEBUG(rclcpp::get_logger("URPositionHardwareInterface"), "on_error");
  return stop();
}

hardware_interface::CallbackReturn
URPositionHardwareInterface::on_shutdown(const rclcpp_lifecycle::State& previous_state)
{
  RCLCPP_DEBUG(rclcpp::get_logger("URPositionHardwareInterface"), "on_shutdown");

  auto result = stop();

  unregisterUrclLogHandler();
  return result;
}

hardware_interface::CallbackReturn URPositionHardwareInterface::stop()
{
  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Stopping ...please wait...");

  if (async_thread_) {
    async_thread_shutdown_ = true;
    async_thread_->join();
    async_thread_.reset();
  }
  if (async_moprim_cmd_thread_) {
    async_moprim_thread_shutdown_ = true;
    // executeMotion() only returns once the motion finished or was cancelled. Retry, as a cancel issued
    // before the executor registered the trajectory as running is overwritten by it.
    while (moprim_motion_executing_) {
      cancelMotionOnExecutor();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    async_moprim_cmd_thread_->join();
    async_moprim_cmd_thread_.reset();
  }

  instruction_executor_.reset();
  ur_driver_.reset();

  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "System successfully stopped!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

void URPositionHardwareInterface::resetControllerState()
{
  position_controller_running_ = false;
  velocity_controller_running_ = false;
  torque_controller_running_ = false;
  force_mode_controller_running_ = false;
  freedrive_mode_controller_running_ = false;
  passthrough_trajectory_controller_running_ = false;
  tool_contact_controller_running_ = false;
  twist_controller_running_ = false;
  motion_primitives_forward_controller_running_ = false;
  urcl_twist_commands_.fill(0.0);
  urcl_velocity_commands_.fill(0.0);
  urcl_torque_commands_.fill(0.0);

  freedrive_mode_enable_ = NO_NEW_CMD_;
  freedrive_mode_abort_ = NO_NEW_CMD_;
  freedrive_mode_async_success_ = NO_NEW_CMD_;
  freedrive_activated_ = false;

  tool_contact_set_state_ = 0.0;
  tool_contact_state_ = 0.0;
  tool_contact_result_ = NO_NEW_CMD_;

  passthrough_trajectory_transfer_state_ = 0.0;
  passthrough_trajectory_abort_ = 0.0;
  passthrough_trajectory_size_ = 0.0;
  passthrough_trajectory_time_from_start_ = 0.0;
  passthrough_trajectory_positions_.fill(NO_NEW_CMD_);
  passthrough_trajectory_velocities_.fill(NO_NEW_CMD_);
  passthrough_trajectory_accelerations_.fill(NO_NEW_CMD_);
  trajectory_joint_positions_.clear();
  trajectory_joint_velocities_.clear();
  trajectory_joint_accelerations_.clear();
  trajectory_times_.clear();
  passthrough_last_point_time_ = 0.0;
  passthrough_point_index_received_ = 0;
  passthrough_point_index_sent_ = 0;
  passthrough_trajectory_started_ = false;

  force_mode_task_frame_.fill(NO_NEW_CMD_);
  force_mode_selection_vector_.fill(NO_NEW_CMD_);
  force_mode_wrench_.fill(NO_NEW_CMD_);
  force_mode_limits_.fill(NO_NEW_CMD_);
  force_mode_type_ = NO_NEW_CMD_;
  force_mode_damping_ = NO_NEW_CMD_;
  force_mode_gain_scaling_ = NO_NEW_CMD_;
  force_mode_disable_cmd_ = NO_NEW_CMD_;
  force_mode_async_success_ = NO_NEW_CMD_;

  // No consumer is active during initialization or after stop() has joined the worker.
  std::ignore = moprim_cmd_queue_.get_latest(current_moprim_command_);
  current_moprim_command_.fill(std::numeric_limits<double>::quiet_NaN());
  resetMoprimCmdInterfaces();
  build_moprim_sequence_ = false;
  moprim_sequence_.clear();
  current_moprim_execution_status_ = MoprimExecutionState::IDLE;
  ready_for_new_moprim_ = false;
  async_moprim_thread_shutdown_ = false;
  hw_moprim_states_[0] = static_cast<double>(MoprimExecutionState::IDLE);
  hw_moprim_states_[1] = 0.0;

  controllers_initialized_ = false;
  system_interface_initialized_ = 0.0;
}

void URPositionHardwareInterface::resetHardwareInterfaceState()
{
  // stop() (used by on_shutdown/on_cleanup/on_error) leaves this state past its limit / signalling
  // shutdown, so a reconfigure must reset it before the read timeout is checked or the worker threads
  // are (re)spawned again.
  resetControllerState();
  runtime_state_ = static_cast<uint32_t>(rtde::RUNTIME_STATE::STOPPED);
  pausing_state_ = PausingState::RUNNING;

  // Any command that was still pending when the previous activation failed must not be executed
  // after the reconfigure.
  resetAsyncIO();
  for (auto* mirrors : { &command_mirrors_, &async_command_mirrors_ }) {
    for (auto& mirror : *mirrors) {
      mirror.dirty = true;
    }
    push_command_mirrors(*mirrors, true);
  }

  robot_program_running_ = false;
  time_since_successful_read_ = rclcpp::Duration(0, 0);
  rtde_comm_has_been_started_ = false;
  packet_read_ = false;
  async_thread_shutdown_ = false;
  initialized_ = false;
  stop_requested_ = false;
}

template <typename T>
void URPositionHardwareInterface::readData(const std::unique_ptr<rtde::DataPackage>& data_pkg,
                                           const std::string& var_name, T& data)
{
  if (!data_pkg->getData(var_name, data)) {
    // This throwing should never happen unless misconfigured
    std::string error_msg = "Did not find '" + var_name + "' in data sent from robot. This should not happen!";
    throw std::runtime_error(error_msg);
  }
}

template <typename T, size_t N>
void URPositionHardwareInterface::readBitsetData(const std::unique_ptr<rtde::DataPackage>& data_pkg,
                                                 const std::string& var_name, std::bitset<N>& data)
{
  if (!data_pkg->getData<T, N>(var_name, data)) {
    // This throwing should never happen unless misconfigured
    std::string error_msg = "Did not find '" + var_name + "' in data sent from robot. This should not happen!";
    throw std::runtime_error(error_msg);
  }
}

void URPositionHardwareInterface::asyncThread()
{
  while (!async_thread_shutdown_) {
    if (initialized_) {
      //        RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Initialized in async thread");
      checkAsyncIO();
    }
    std::this_thread::sleep_for(std::chrono::nanoseconds(20000000));
  }
}

hardware_interface::return_type URPositionHardwareInterface::read(const rclcpp::Time& time,
                                                                  const rclcpp::Duration& period)
{
  // We want to start the rtde comm the latest point possible due to the delay times arising from setting up the
  // communication with multiple arms
  if (!rtde_comm_has_been_started_) {
    ur_driver_->startRTDECommunication(non_blocking_read_);
    rtde_comm_has_been_started_ = true;
  }

  if (get_data_package()) {
    packet_read_ = true;
    readData(data_package_buffer_, "actual_q", urcl_joint_positions_);
    readData(data_package_buffer_, "actual_qd", urcl_joint_velocities_);
    if (use_currents_as_efforts_) {
      readData(data_package_buffer_, "actual_current", urcl_joint_efforts_);
    } else {
      readData(data_package_buffer_, "actual_current_as_torque", urcl_joint_efforts_);
    }
    readData(data_package_buffer_, "target_speed_fraction", target_speed_fraction_);
    readData(data_package_buffer_, "speed_scaling", speed_scaling_);
    readData(data_package_buffer_, "runtime_state", runtime_state_);
    readData(data_package_buffer_, "actual_TCP_force", urcl_ft_sensor_measurements_);
    readData(data_package_buffer_, "actual_TCP_pose", urcl_tcp_pose_);
    readData(data_package_buffer_, "target_TCP_pose", urcl_target_tcp_pose_);
    readData(data_package_buffer_, "standard_analog_input0", standard_analog_input_[0]);
    readData(data_package_buffer_, "standard_analog_input1", standard_analog_input_[1]);
    readData(data_package_buffer_, "standard_analog_output0", standard_analog_output_[0]);
    readData(data_package_buffer_, "standard_analog_output1", standard_analog_output_[1]);
    readData(data_package_buffer_, "tool_mode", tool_mode_);
    readData(data_package_buffer_, "tool_analog_input0", tool_analog_input_[0]);
    readData(data_package_buffer_, "tool_analog_input1", tool_analog_input_[1]);
    readData(data_package_buffer_, "tool_output_voltage", tool_output_voltage_);
    readData(data_package_buffer_, "tool_output_current", tool_output_current_);
    // These fields are absent when negotiation dropped them. readData throws on a missing field.
    if (tool_t2_telemetry_) {
      readData(data_package_buffer_, "tool_output_voltage_2", tool_output_voltage_2_);
      readData(data_package_buffer_, "tool_output_current_2", tool_output_current_2_);
    }
    readData(data_package_buffer_, "tool_temperature", tool_temperature_);
    readData(data_package_buffer_, "robot_mode", robot_mode_);
    readData(data_package_buffer_, "safety_mode", safety_mode_);
    readBitsetData<uint32_t>(data_package_buffer_, "robot_status_bits", robot_status_bits_);
    readBitsetData<uint32_t>(data_package_buffer_, "safety_status_bits", safety_status_bits_);
    readBitsetData<uint64_t>(data_package_buffer_, "actual_digital_input_bits", actual_dig_in_bits_);
    readBitsetData<uint64_t>(data_package_buffer_, "actual_digital_output_bits", actual_dig_out_bits_);
    readBitsetData<uint32_t>(data_package_buffer_, "analog_io_types", analog_io_types_);
    readBitsetData<uint32_t>(data_package_buffer_, "tool_analog_input_types", tool_analog_input_types_);
    readData(data_package_buffer_, "tcp_offset", tcp_offset_);
    readData(data_package_buffer_, "payload", rtde_payload_mass_);
    readData(data_package_buffer_, "payload_cog", rtde_payload_cog_);
    readData(data_package_buffer_, "payload_inertia", rtde_payload_inertia_);

    // required transforms
    extractToolPose();
    transformForceTorque();

    // TODO(anyone): logic for sending other stuff to higher level interface

    // pausing state follows runtime state when pausing
    if (runtime_state_ == static_cast<uint32_t>(rtde::RUNTIME_STATE::PAUSED)) {
      pausing_state_ = PausingState::PAUSED;
    } else if (runtime_state_ == static_cast<uint32_t>(rtde::RUNTIME_STATE::PLAYING) &&
               pausing_state_ == PausingState::PAUSED) {
      // When the robot resumed program execution and pausing state was PAUSED, we enter RAMPUP
      speed_scaling_combined_ = 0.0;
      pausing_state_ = PausingState::RAMPUP;
    }

    if (pausing_state_ == PausingState::RAMPUP) {
      double speed_scaling_ramp = speed_scaling_combined_ + pausing_ramp_up_increment_;
      speed_scaling_combined_ = std::min(speed_scaling_ramp, speed_scaling_ * target_speed_fraction_);

      if (speed_scaling_ramp > speed_scaling_ * target_speed_fraction_) {
        pausing_state_ = PausingState::RUNNING;
      }
    } else if (runtime_state_ == static_cast<uint32_t>(rtde::RUNTIME_STATE::RESUMING)) {
      // We have to keep speed scaling on ROS side at 0 during RESUMING to prevent controllers from
      // continuing to interpolate
      speed_scaling_combined_ = 0.0;
    } else {
      // Normal case
      speed_scaling_combined_ = speed_scaling_ * target_speed_fraction_;
    }

    if (!initialized_) {
      // initialize commands
      urcl_position_commands_ = urcl_position_commands_old_ = urcl_joint_positions_;
      // Publish the initialized commands. The asynchronous ones have to be published before initialized_ lets
      // checkAsyncIO() run, as from then on only the async thread synchronizes them.
      push_command_mirrors(async_command_mirrors_, false);
      push_command_mirrors(command_mirrors_, false);
      initialized_ = true;
    }

    updateNonDoubleValues();

    // Motion primitives stuff
    hw_moprim_states_[0] = static_cast<uint8_t>(current_moprim_execution_status_.load());
    hw_moprim_states_[1] = static_cast<double>(ready_for_new_moprim_);

    time_since_successful_read_ = rclcpp::Duration(0, 0);
    // States can also change outside of read(), e.g. in write() or in callbacks.
    push_state_mirrors();
    return hardware_interface::return_type::OK;
  }

  if (non_blocking_read_) {
    time_since_successful_read_ += period;
    if (non_blocking_read_timeout_ > rclcpp::Duration(0, 0) &&
        time_since_successful_read_ > non_blocking_read_timeout_) {
      std::stringstream ss;
      ss << "Non blocking read timeout exceeded. \n"
         << "Time since last successful read of the hardware: " << time_since_successful_read_.seconds() * 1000
         << " milliseconds \n"
         << "The non blocking read time out is: " << non_blocking_read_timeout_.seconds() * 1000 << " milliseconds";
      const std::string error_message = ss.str();
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "%s", error_message.c_str());

      // For very small values of non_blocking_read_timeout_ (< 10 ms) this might error on startup
      return hardware_interface::return_type::ERROR;
    }
    // States can also change outside of read(), e.g. in write() or in callbacks.
    push_state_mirrors();
    return hardware_interface::return_type::OK;
  }

  RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Failed to read from hardware, stopping hardware "
                                                                  "interface");
  return hardware_interface::return_type::ERROR;
}

hardware_interface::return_type URPositionHardwareInterface::write(const rclcpp::Time& time,
                                                                   const rclcpp::Duration& period)
{
  pull_command_mirrors(command_mirrors_, false);

  const int trajectory_result = trajectory_result_.exchange(NO_TRAJECTORY_RESULT);
  if (trajectory_result != NO_TRAJECTORY_RESULT) {
    if (static_cast<urcl::control::TrajectoryResult>(trajectory_result) ==
        urcl::control::TrajectoryResult::TRAJECTORY_RESULT_FAILURE) {
      passthrough_trajectory_abort_ = 1.0;
    } else {
      passthrough_trajectory_abort_ = 0.0;
    }
    passthrough_trajectory_transfer_state_ = 5.0;
  }

  // If there is no interpreting program running on the robot, we do not want to send anything.
  // TODO(anyone): We would still like to disable the controllers requiring a writable interface. In ROS1
  // this was done externally using the controller_stopper.
  bool write_success = true;
  if ((runtime_state_ == static_cast<uint32_t>(rtde::RUNTIME_STATE::PLAYING) ||
       runtime_state_ == static_cast<uint32_t>(rtde::RUNTIME_STATE::PAUSING)) &&
      robot_program_running_ && (!non_blocking_read_ || packet_read_)) {
    if (stop_requested_) {
      write_success = writeJointCommandToDriver(urcl_position_commands_, urcl::comm::ControlMode::MODE_STOPPED);
      stop_requested_ = false;
      robot_program_running_ = false;  // We reset that here, as well to avoid a race condition
                                       // between the reverse interface callback and the next write.
    } else if (position_controller_running_) {
      write_success =
          writeJointCommandToDriver(urcl_position_commands_, urcl::comm::ControlMode::MODE_SERVOJ, receive_timeout_);
    } else if (velocity_controller_running_) {
      write_success =
          writeJointCommandToDriver(urcl_velocity_commands_, urcl::comm::ControlMode::MODE_SPEEDJ, receive_timeout_);
    } else if (torque_controller_running_) {
      write_success =
          writeJointCommandToDriver(urcl_torque_commands_, urcl::comm::ControlMode::MODE_TORQUE, receive_timeout_);
    } else if (freedrive_mode_controller_running_ && freedrive_activated_) {
      write_success = ur_driver_->writeFreedriveControlMessage(urcl::control::FreedriveControlMessage::FREEDRIVE_NOOP);

    } else if (passthrough_trajectory_controller_running_) {
      write_success = writeTrajectoryControlMessageToDriver(
          urcl::control::TrajectoryControlMessage::TRAJECTORY_NOOP, 0,
          urcl::RobotReceiveTimeout::millisec(1000 * 5.0 / static_cast<double>(info_.rw_rate)));
      write_success = write_success && check_passthrough_trajectory_controller();

    } else if (motion_primitives_forward_controller_running_) {
      write_success = handleMoprimCommands();
    } else if (twist_controller_running_) {
      write_success =
          writeJointCommandToDriver(urcl_twist_commands_, urcl::comm::ControlMode::MODE_SPEEDL, receive_timeout_);
    } else {
      write_success = writeKeepaliveToDriver();
    }

    if (write_success && !std::isnan(force_mode_task_frame_[0]) && !std::isnan(force_mode_selection_vector_[0]) &&
        !std::isnan(force_mode_wrench_[0]) && !std::isnan(force_mode_type_) && !std::isnan(force_mode_limits_[0]) &&
        !std::isnan(force_mode_damping_) && !std::isnan(force_mode_gain_scaling_) && ur_driver_ != nullptr) {
      write_success = start_force_mode();
    } else if (write_success && !std::isnan(force_mode_disable_cmd_) && ur_driver_ != nullptr &&
               force_mode_async_success_ == 2.0) {
      write_success = stop_force_mode();
    } else if (!write_success && force_mode_async_success_ == 2.0) {
      // Report the pending start/stop request as failed so the waiting service returns.
      force_mode_task_frame_.fill(NO_NEW_CMD_);
      force_mode_selection_vector_.fill(NO_NEW_CMD_);
      force_mode_wrench_.fill(NO_NEW_CMD_);
      force_mode_limits_.fill(NO_NEW_CMD_);
      force_mode_type_ = NO_NEW_CMD_;
      force_mode_damping_ = NO_NEW_CMD_;
      force_mode_gain_scaling_ = NO_NEW_CMD_;
      force_mode_disable_cmd_ = NO_NEW_CMD_;
      force_mode_async_success_ = 0.0;
    }

    if (write_success && tool_contact_controller_running_) {
      write_success = check_tool_contact_controller();
    } else if (!write_success && tool_contact_controller_running_) {
      if (tool_contact_set_state_ == 2.0) {
        // TOOL_CONTACT_FAILURE_BEGIN
        tool_contact_state_ = 4.0;
      } else if (tool_contact_set_state_ == 5.0) {
        // TOOL_CONTACT_FAILURE_END
        tool_contact_state_ = 7.0;
      }
    }

    push_command_mirrors(command_mirrors_, false);

    packet_read_ = false;
    if (!write_success) {
      RCLCPP_ERROR(get_logger(), "Failed to write to hardware, stopping hardware interface");
      return hardware_interface::return_type::ERROR;
    }
  } else {
    push_command_mirrors(command_mirrors_, false);
  }
  return hardware_interface::return_type::OK;
}

void URPositionHardwareInterface::handleRobotProgramState(bool program_running)
{
  robot_program_running_ = program_running;
}

void URPositionHardwareInterface::configureToolConnectorT2()
{
  const urcl::VersionInformation min_version = urcl::VersionInformation::fromString("10.15.0");
  const auto flange_is_v2 = [this]() {
    return ur_driver_->getRTDEWriter().getToolFlangeType() == urcl::ToolFlangeType::V2;
  };
  tool_t2_supported_ = ur_driver_->getVersion() >= min_version && flange_is_v2();

  // Snapshot the fields the driver already requires. ignore_unavailable_outputs applies to the
  // whole recipe, so a later check has to prove these survived when T2 fields were added.
  const std::vector<std::string> required_recipe = ur_driver_->getRTDEOutputRecipe();
  auto output_recipe = required_recipe;
  bool added_t2_field = false;
  if (tool_t2_supported_) {
    for (const char* field : { "tool_output_voltage_2", "tool_output_current_2" }) {
      if (std::find(output_recipe.begin(), output_recipe.end(), field) == output_recipe.end()) {
        output_recipe.push_back(field);
        added_t2_field = true;
      }
    }
  }

  // One reset covers both a control-frequency change and the extra T2 fields. ignore_unavailable is
  // set only when we added fields, so a controller that rejects the T2 outputs drops those fields
  // instead of failing startup.
  const bool frequency_mismatch = ur_driver_->getControlFrequency() != info_.rw_rate;
  if (frequency_mismatch || added_t2_field) {
    ur_driver_->resetRTDEClient(output_recipe, ur_driver_->getRTDEInputRecipe(), info_.rw_rate, added_t2_field);
    // The flange is UNKNOWN for a moment during the reset. Read it again and fail closed.
    tool_t2_supported_ = ur_driver_->getVersion() >= min_version && flange_is_v2();
    output_recipe = ur_driver_->getRTDEOutputRecipe();
    if (added_t2_field) {
      for (const auto& field : required_recipe) {
        if (std::find(output_recipe.begin(), output_recipe.end(), field) == output_recipe.end()) {
          throw std::runtime_error("RTDE output recipe lost required field '" + field +
                                   "' while negotiating connector T2 telemetry.");
        }
      }
    }
  }

  const bool has_voltage =
      std::find(output_recipe.begin(), output_recipe.end(), "tool_output_voltage_2") != output_recipe.end();
  const bool has_current =
      std::find(output_recipe.begin(), output_recipe.end(), "tool_output_current_2") != output_recipe.end();
  // Commands, including OFF, stay available when the T2 fields were rejected. Only the readings go away.
  tool_t2_telemetry_ = tool_t2_supported_ && has_voltage && has_current;
  // Wire value from the RTDE writer: 0 unknown, 1 V1, 2 V2.
  tool_flange_type_ = static_cast<double>(ur_driver_->getRTDEWriter().getToolFlangeType());
  if (!tool_t2_telemetry_) {
    tool_output_voltage_2_copy_ = NO_NEW_CMD_;
    tool_output_current_2_ = NO_NEW_CMD_;
  }

  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
              "Connector T2 %s (PolyScope %s, tool flange %s). T2 telemetry %s.",
              tool_t2_supported_ ? "is available" : "is not available", ur_driver_->getVersion().toString().c_str(),
              urcl::toolFlangeTypeString(ur_driver_->getRTDEWriter().getToolFlangeType()).c_str(),
              tool_t2_telemetry_ ? "is available" : "is not available");
}

void URPositionHardwareInterface::configureToolConnectorT2()
{
  const urcl::VersionInformation min_version = urcl::VersionInformation::fromString("10.15.0");
  const auto flange_is_v2 = [this]() {
    return ur_driver_->getRTDEWriter().getToolFlangeType() == urcl::ToolFlangeType::V2;
  };
  tool_t2_supported_ = ur_driver_->getVersion() >= min_version && flange_is_v2();

  // Snapshot the fields the driver already requires. ignore_unavailable_outputs applies to the
  // whole recipe, so a later check has to prove these survived when T2 fields were added.
  const std::vector<std::string> required_recipe = ur_driver_->getRTDEOutputRecipe();
  auto output_recipe = required_recipe;
  bool added_t2_field = false;
  if (tool_t2_supported_) {
    for (const char* field : { "tool_output_voltage_2", "tool_output_current_2" }) {
      if (std::find(output_recipe.begin(), output_recipe.end(), field) == output_recipe.end()) {
        output_recipe.push_back(field);
        added_t2_field = true;
      }
    }
  }

  // One reset covers both a control-frequency change and the extra T2 fields. ignore_unavailable is
  // set only when we added fields, so a controller that rejects the T2 outputs drops those fields
  // instead of failing startup.
  const bool frequency_mismatch = ur_driver_->getControlFrequency() != info_.rw_rate;
  if (frequency_mismatch || added_t2_field) {
    ur_driver_->resetRTDEClient(output_recipe, ur_driver_->getRTDEInputRecipe(), info_.rw_rate, added_t2_field);
    // The flange is UNKNOWN for a moment during the reset. Read it again and fail closed.
    tool_t2_supported_ = ur_driver_->getVersion() >= min_version && flange_is_v2();
    output_recipe = ur_driver_->getRTDEOutputRecipe();
    if (added_t2_field) {
      for (const auto& field : required_recipe) {
        if (std::find(output_recipe.begin(), output_recipe.end(), field) == output_recipe.end()) {
          throw std::runtime_error("RTDE output recipe lost required field '" + field +
                                   "' while negotiating connector T2 telemetry.");
        }
      }
    }
  }

  const bool has_voltage =
      std::find(output_recipe.begin(), output_recipe.end(), "tool_output_voltage_2") != output_recipe.end();
  const bool has_current =
      std::find(output_recipe.begin(), output_recipe.end(), "tool_output_current_2") != output_recipe.end();
  // Commands, including OFF, stay available when the T2 fields were rejected. Only the readings go away.
  tool_t2_telemetry_ = tool_t2_supported_ && has_voltage && has_current;
  // Wire value from the RTDE writer: 0 unknown, 1 V1, 2 V2.
  tool_flange_type_ = static_cast<double>(ur_driver_->getRTDEWriter().getToolFlangeType());
  if (!tool_t2_telemetry_) {
    tool_output_voltage_2_copy_ = NO_NEW_CMD_;
    tool_output_current_2_ = NO_NEW_CMD_;
  }

  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
              "Connector T2 %s (PolyScope %s, tool flange %s). T2 telemetry %s.",
              tool_t2_supported_ ? "is available" : "is not available", ur_driver_->getVersion().toString().c_str(),
              urcl::toolFlangeTypeString(ur_driver_->getRTDEWriter().getToolFlangeType()).c_str(),
              tool_t2_telemetry_ ? "is available" : "is not available");
}

void URPositionHardwareInterface::resetAsyncIO()
{
  for (size_t i = 0; i < standard_dig_out_bits_cmd_.size(); ++i) {
    standard_dig_out_bits_cmd_[i] = NO_NEW_CMD_;
  }

  for (size_t i = 0; i < 2; ++i) {
    standard_analog_output_cmd_[i] = NO_NEW_CMD_;
  }

  analog_output_domain_cmd_ = NO_NEW_CMD_;

  tool_voltage_cmd_ = NO_NEW_CMD_;
  tool_voltage_t2_cmd_ = NO_NEW_CMD_;

  payload_mass_ = NO_NEW_CMD_;
  payload_center_of_gravity_.fill(NO_NEW_CMD_);
  payload_inertia_.fill(NO_NEW_CMD_);
  payload_transition_time_ = NO_NEW_CMD_;

  gravity_vector_.fill(NO_NEW_CMD_);
  friction_model_viscous_.fill(NO_NEW_CMD_);
  friction_model_coulomb_.fill(NO_NEW_CMD_);

  target_speed_fraction_cmd_ = NO_NEW_CMD_;
  resend_robot_program_cmd_ = NO_NEW_CMD_;
  zero_ftsensor_cmd_ = NO_NEW_CMD_;
  hand_back_control_cmd_ = NO_NEW_CMD_;
}

bool URPositionHardwareInterface::sendToolVoltageT2(const int voltage)
{
  if (ur_driver_ == nullptr) {
    return false;
  }
  return ur_driver_->setToolVoltageT2(static_cast<urcl::ToolVoltage>(voltage));
}

void URPositionHardwareInterface::handleConnectorT2Voltage()
{
  const bool program_running = robot_program_running_.load(std::memory_order_relaxed);
  if (!program_running) {
    startup_tool_voltage_t2_sent_ = false;
    startup_tool_voltage_t2_error_reported_ = false;
  }

  if (!std::isnan(tool_voltage_t2_cmd_)) {
    const double requested = tool_voltage_t2_cmd_;
    // Only a command handled while a program is connected replaces the configured startup voltage.
    // A request processed while stopped must not leave the flag set, or the next program start
    // would skip tool_voltage_t2.
    if (program_running) {
      startup_tool_voltage_t2_sent_ = true;
    }
    // Reject the command here so a robot without T2 reports failure instead of throwing from URCL.
    // tool_voltage_t2_cmd_ is the snapshot taken by pull_command_mirrors, so it cannot change while
    // setToolVoltageT2 runs. A command written to the handle during that call is overwritten when the
    // mirrors are pushed, the same as every other async command.
    bool success = false;
    if (!tool_t2_supported_) {
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Connector T2 is not available on this robot. It "
                                                                      "requires PolyScope X 10.15 or later and Tool "
                                                                      "Flange V2.");
      tool_voltage_t2_cmd_ = NO_NEW_CMD_;
      io_async_success_ = false;
    } else {
      success = sendToolVoltageT2(static_cast<int>(requested));
      // A driver that is not up yet has not accepted the command, so leave it pending.
      if (ur_driver_ != nullptr || success) {
        tool_voltage_t2_cmd_ = NO_NEW_CMD_;
        io_async_success_ = success;
      }
    }
  } else if (startup_tool_voltage_t2_.has_value() && !startup_tool_voltage_t2_sent_ && program_running) {
    // Kept off the service command slot and its acknowledgement, so a runtime OFF request cannot be
    // discarded or reported successful because of this write.
    if (!tool_t2_supported_) {
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Connector T2 is not available on this robot. It "
                                                                      "requires PolyScope X 10.15 or later and Tool "
                                                                      "Flange V2.");
      startup_tool_voltage_t2_sent_ = true;
    } else if (sendToolVoltageT2(*startup_tool_voltage_t2_)) {
      startup_tool_voltage_t2_sent_ = true;
      startup_tool_voltage_t2_error_reported_ = false;
    } else if (ur_driver_ != nullptr && !startup_tool_voltage_t2_error_reported_) {
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"),
                   "Setting the connector T2 startup voltage to %d failed. The driver will retry while the program is "
                   "running.",
                   *startup_tool_voltage_t2_);
      startup_tool_voltage_t2_error_reported_ = true;
    }
  }
}

bool URPositionHardwareInterface::sendToolVoltageT2(const int voltage)
{
  if (ur_driver_ == nullptr) {
    return false;
  }
  return ur_driver_->setToolVoltageT2(static_cast<urcl::ToolVoltage>(voltage));
}

void URPositionHardwareInterface::handleConnectorT2Voltage()
{
  const bool program_running = robot_program_running_.load(std::memory_order_relaxed);
  if (!program_running) {
    startup_tool_voltage_t2_sent_ = false;
    startup_tool_voltage_t2_error_reported_ = false;
  }

  if (!std::isnan(tool_voltage_t2_cmd_)) {
    const double requested = tool_voltage_t2_cmd_;
    // Only a command handled while a program is connected replaces the configured startup voltage.
    // A request processed while stopped must not leave the flag set, or the next program start
    // would skip tool_voltage_t2.
    if (program_running) {
      startup_tool_voltage_t2_sent_ = true;
    }
    // Reject the command here so a robot without T2 reports failure instead of throwing from URCL.
    // tool_voltage_t2_cmd_ is the snapshot taken by pull_command_mirrors, so it cannot change while
    // setToolVoltageT2 runs. A command written to the handle during that call is overwritten when the
    // mirrors are pushed, the same as every other async command.
    bool success = false;
    if (!tool_t2_supported_) {
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Connector T2 is not available on this robot. It "
                                                                      "requires PolyScope X 10.15 or later and Tool "
                                                                      "Flange V2.");
      tool_voltage_t2_cmd_ = NO_NEW_CMD_;
      io_async_success_ = false;
    } else {
      success = sendToolVoltageT2(static_cast<int>(requested));
      // A driver that is not up yet has not accepted the command, so leave it pending.
      if (ur_driver_ != nullptr || success) {
        tool_voltage_t2_cmd_ = NO_NEW_CMD_;
        io_async_success_ = success;
      }
    }
  } else if (startup_tool_voltage_t2_.has_value() && !startup_tool_voltage_t2_sent_ && program_running) {
    // Kept off the service command slot and its acknowledgement, so a runtime OFF request cannot be
    // discarded or reported successful because of this write.
    if (!tool_t2_supported_) {
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Connector T2 is not available on this robot. It "
                                                                      "requires PolyScope X 10.15 or later and Tool "
                                                                      "Flange V2.");
      startup_tool_voltage_t2_sent_ = true;
    } else if (sendToolVoltageT2(*startup_tool_voltage_t2_)) {
      startup_tool_voltage_t2_sent_ = true;
      startup_tool_voltage_t2_error_reported_ = false;
    } else if (ur_driver_ != nullptr && !startup_tool_voltage_t2_error_reported_) {
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"),
                   "Setting the connector T2 startup voltage to %d failed. The driver will retry while the program is "
                   "running.",
                   *startup_tool_voltage_t2_);
      startup_tool_voltage_t2_error_reported_ = true;
    }
  }
}

void URPositionHardwareInterface::checkAsyncIO()
{
  if (!rtde_comm_has_been_started_) {
    return;
  }
  // This thread is not real-time, so it can wait for the interface locks.
  pull_command_mirrors(async_command_mirrors_, true);

  for (size_t i = 0; i < standard_dig_out_bits_cmd_.size(); ++i) {
    if (!std::isnan(standard_dig_out_bits_cmd_[i]) && ur_driver_ != nullptr) {
      if (i <= 7) {
        if (control_box_type_ == urcl::ControlBoxType::CB7) {
          io_async_success_ = ur_driver_->getRTDEWriter().sendConfigurableDigitalOutput(
              static_cast<uint8_t>(i + 8), static_cast<bool>(standard_dig_out_bits_cmd_[i]));
        } else {
          io_async_success_ = ur_driver_->getRTDEWriter().sendStandardDigitalOutput(
              i, static_cast<bool>(standard_dig_out_bits_cmd_[i]));
        }
      } else if (i <= 15) {
        io_async_success_ = ur_driver_->getRTDEWriter().sendConfigurableDigitalOutput(
            static_cast<uint8_t>(i - 8), static_cast<bool>(standard_dig_out_bits_cmd_[i]));
      } else {
        // 16-17 are T0_DO0/T0_DO1 (tool pins 0-1). 18-21 are T1_DO0-T1_DO3 (tool pins 2-5).
        // T1_DO0 is the Smart Panel LED.
        io_async_success_ = ur_driver_->getRTDEWriter().sendToolDigitalOutput(
            static_cast<uint8_t>(i - 16), static_cast<bool>(standard_dig_out_bits_cmd_[i]));
      }
      standard_dig_out_bits_cmd_[i] = NO_NEW_CMD_;
    }
  }

  for (size_t i = 0; i < 2; ++i) {
    if (!std::isnan(standard_analog_output_cmd_[i]) && ur_driver_ != nullptr) {
      urcl::AnalogOutputType domain = urcl::AnalogOutputType::SET_ON_TEACH_PENDANT;
      if (!std::isnan(analog_output_domain_cmd_) && ur_driver_ != nullptr) {
        domain = static_cast<urcl::AnalogOutputType>(analog_output_domain_cmd_);
        analog_output_domain_cmd_ = NO_NEW_CMD_;
      }
      io_async_success_ =
          ur_driver_->getRTDEWriter().sendStandardAnalogOutput(i, standard_analog_output_cmd_[i], domain);
      standard_analog_output_cmd_[i] = NO_NEW_CMD_;
    }
  }

  if (!std::isnan(tool_voltage_cmd_) && ur_driver_ != nullptr) {
    io_async_success_ = ur_driver_->setToolVoltage(static_cast<urcl::ToolVoltage>(tool_voltage_cmd_));
    tool_voltage_cmd_ = NO_NEW_CMD_;
  }

  handleConnectorT2Voltage();

  if (!std::isnan(target_speed_fraction_cmd_) && ur_driver_ != nullptr) {
    scaling_async_success_ = ur_driver_->getRTDEWriter().sendSpeedSlider(target_speed_fraction_cmd_);
    target_speed_fraction_cmd_ = NO_NEW_CMD_;
  }

  if (!std::isnan(resend_robot_program_cmd_) && ur_driver_ != nullptr) {
    try {
      resend_robot_program_async_success_ = ur_driver_->sendRobotProgram();
    } catch (const urcl::UrException& e) {
      RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Service Call failed: '%s'", e.what());
    }
    resend_robot_program_cmd_ = NO_NEW_CMD_;
  }

  if (!std::isnan(hand_back_control_cmd_) && ur_driver_ != nullptr) {
    stop_requested_ = true;
    hand_back_control_async_success_ = true;
    hand_back_control_cmd_ = NO_NEW_CMD_;
  }

  if (!std::isnan(payload_mass_) && !std::isnan(payload_center_of_gravity_[0]) &&
      !std::isnan(payload_center_of_gravity_[1]) && !std::isnan(payload_center_of_gravity_[2]) &&
      !std::isnan(payload_inertia_[0]) && !std::isnan(payload_inertia_[1]) && !std::isnan(payload_inertia_[2]) &&
      !std::isnan(payload_inertia_[3]) && !std::isnan(payload_inertia_[4]) && !std::isnan(payload_inertia_[5]) &&
      !std::isnan(payload_transition_time_) && ur_driver_ != nullptr) {
    payload_async_success_ = ur_driver_->setTargetPayload(payload_mass_, payload_center_of_gravity_, payload_inertia_,
                                                          payload_transition_time_);

    payload_mass_ = NO_NEW_CMD_;
    payload_center_of_gravity_ = { NO_NEW_CMD_, NO_NEW_CMD_, NO_NEW_CMD_ };
    payload_inertia_ = { NO_NEW_CMD_, NO_NEW_CMD_, NO_NEW_CMD_, NO_NEW_CMD_, NO_NEW_CMD_, NO_NEW_CMD_ };
    payload_transition_time_ = NO_NEW_CMD_;
  }

  if (!std::isnan(gravity_vector_[0]) && !std::isnan(gravity_vector_[1]) && !std::isnan(gravity_vector_[2]) &&
      ur_driver_ != nullptr) {
    gravity_async_success_ = ur_driver_->setGravity(gravity_vector_);
    gravity_vector_ = { NO_NEW_CMD_, NO_NEW_CMD_, NO_NEW_CMD_ };
  }
  if (!std::isnan(friction_model_viscous_[0]) && ur_driver_ != nullptr) {
    friction_model_async_success_ = ur_driver_->setFrictionScales(friction_model_viscous_, friction_model_coulomb_);
    friction_model_viscous_.fill(NO_NEW_CMD_);
    friction_model_coulomb_.fill(NO_NEW_CMD_);
  }

  if (!std::isnan(zero_ftsensor_cmd_) && ur_driver_ != nullptr) {
    zero_ftsensor_async_success_ = ur_driver_->zeroFTSensor();
    zero_ftsensor_cmd_ = NO_NEW_CMD_;
  }

  if (!std::isnan(freedrive_mode_enable_) && ur_driver_ != nullptr) {
    RCLCPP_INFO(get_logger(), "Starting freedrive mode.");
    freedrive_mode_async_success_ =
        ur_driver_->writeFreedriveControlMessage(urcl::control::FreedriveControlMessage::FREEDRIVE_START);
    freedrive_mode_enable_ = NO_NEW_CMD_;
    freedrive_activated_ = true;
  }

  if (!std::isnan(freedrive_mode_abort_) && freedrive_mode_abort_ == 1.0 && freedrive_activated_ &&
      ur_driver_ != nullptr) {
    RCLCPP_INFO(get_logger(), "Stopping freedrive mode.");
    freedrive_mode_async_success_ =
        ur_driver_->writeFreedriveControlMessage(urcl::control::FreedriveControlMessage::FREEDRIVE_STOP);
    freedrive_activated_ = false;
    freedrive_mode_abort_ = NO_NEW_CMD_;
  }

  push_command_mirrors(async_command_mirrors_, true);
}

bool URPositionHardwareInterface::check_tool_contact_controller()
{
  static double cmd_state;
  cmd_state = tool_contact_set_state_;
  bool write_success = true;
  if (ur_driver_ != nullptr) {
    // This runs in every write() cycle, while the controller keeps its command unchanged for as long
    // as tool contact is executing. processToolContactCommand() sends each request only once.
    processToolContactCommand(
        tool_contact_set_state_, tool_contact_state_, tool_contact_result_,
        [this]() { return ur_driver_->startToolContact(); }, [this]() { return ur_driver_->endToolContact(); });
  }
  return write_success;
}

bool URPositionHardwareInterface::writeJointCommandToDriver(const urcl::vector6d_t& values,
                                                            urcl::comm::ControlMode control_mode,
                                                            const urcl::RobotReceiveTimeout& timeout)
{
  return ur_driver_->writeJointCommand(values, control_mode, timeout);
}

bool URPositionHardwareInterface::writeTrajectoryControlMessageToDriver(
    urcl::control::TrajectoryControlMessage trajectory_action, int point_number,
    const urcl::RobotReceiveTimeout& timeout)
{
  return ur_driver_->writeTrajectoryControlMessage(trajectory_action, point_number, timeout);
}

bool URPositionHardwareInterface::writeKeepaliveToDriver()
{
  return ur_driver_->writeKeepalive();
}

bool URPositionHardwareInterface::startToolContactOnDriver()
{
  return ur_driver_->startToolContact();
}

bool URPositionHardwareInterface::endToolContactOnDriver()
{
  return ur_driver_->endToolContact();
}

void URPositionHardwareInterface::tool_contact_callback(urcl::control::ToolContactResult result)
{
  tool_contact_result_ = static_cast<double>(result);
  return;
}

void URPositionHardwareInterface::updateNonDoubleValues()
{
  for (size_t i = 0; i < actual_dig_out_bits_copy_.size(); ++i) {
    actual_dig_out_bits_copy_[i] = static_cast<double>(actual_dig_out_bits_[i]);
  }
  for (size_t i = 0; i < actual_dig_in_bits_copy_.size(); ++i) {
    actual_dig_in_bits_copy_[i] = static_cast<double>(actual_dig_in_bits_[i]);
  }

  for (size_t i = 0; i < 11; ++i) {
    safety_status_bits_copy_[i] = static_cast<double>(safety_status_bits_[i]);
  }

  for (size_t i = 0; i < 4; ++i) {
    analog_io_types_copy_[i] = static_cast<double>(analog_io_types_[i]);
    robot_status_bits_copy_[i] = static_cast<double>(robot_status_bits_[i]);
  }

  for (size_t i = 0; i < 2; ++i) {
    tool_analog_input_types_copy_[i] = static_cast<double>(tool_analog_input_types_[i]);
  }

  tool_output_voltage_copy_ = static_cast<double>(tool_output_voltage_);
  if (tool_t2_telemetry_) {
    tool_output_voltage_2_copy_ = static_cast<double>(tool_output_voltage_2_);
  } else {
    // voltage_2 is an int32, so an unread 0 would publish as 0 V. Keep both readings NaN.
    tool_output_voltage_2_copy_ = NO_NEW_CMD_;
    tool_output_current_2_ = NO_NEW_CMD_;
  }
  robot_mode_copy_ = static_cast<double>(robot_mode_);
  safety_mode_copy_ = static_cast<double>(safety_mode_);
  tool_mode_copy_ = static_cast<double>(tool_mode_);
  system_interface_initialized_ = initialized_ ? 1.0 : 0.0;
  robot_program_running_copy_ = robot_program_running_ ? 1.0 : 0.0;
}

void URPositionHardwareInterface::transformForceTorque()
{
  KDL::Wrench ft(
      KDL::Vector(urcl_ft_sensor_measurements_[0], urcl_ft_sensor_measurements_[1], urcl_ft_sensor_measurements_[2]),
      KDL::Vector(urcl_ft_sensor_measurements_[3], urcl_ft_sensor_measurements_[4], urcl_ft_sensor_measurements_[5]));
  if (ur_driver_->getVersion().major >= 5)  // e-Series
  {
    // Setup necessary frames
    KDL::Vector vec = KDL::Vector(tcp_offset_[3], tcp_offset_[4], tcp_offset_[5]);
    double angle = vec.Normalize();
    KDL::Rotation rotation = KDL::Rotation::Rot(vec, angle);
    KDL::Frame flange_to_tcp = KDL::Frame(rotation, KDL::Vector(tcp_offset_[0], tcp_offset_[1], tcp_offset_[2]));

    vec = KDL::Vector(urcl_target_tcp_pose_[3], urcl_target_tcp_pose_[4], urcl_target_tcp_pose_[5]);
    angle = vec.Normalize();
    rotation = KDL::Rotation::Rot(vec, angle);
    KDL::Frame base_to_tcp =
        KDL::Frame(rotation, KDL::Vector(urcl_target_tcp_pose_[0], urcl_target_tcp_pose_[1], urcl_target_tcp_pose_[2]));
    // Calculate transformation from base to flange, see calculation details below
    // `base_to_tcp = base_to_flange*flange_to_tcp -> base_to_flange = base_to_tcp * inv(flange_to_tcp)`
    KDL::Frame base_to_flange = base_to_tcp * flange_to_tcp.Inverse();
    // rotate f/t sensor output back to the flange frame
    ft = base_to_flange.M.Inverse() * ft;

    // Transform the wrench to the tcp frame
    ft = flange_to_tcp.Inverse() * ft;
  } else {  // CB3
    KDL::Vector vec = KDL::Vector(urcl_target_tcp_pose_[3], urcl_target_tcp_pose_[4], urcl_target_tcp_pose_[5]);
    double angle = vec.Normalize();
    KDL::Rotation base_to_tcp_rot = KDL::Rotation::Rot(vec, angle);

    // rotate f/t sensor output back to the tcp frame
    ft = base_to_tcp_rot.Inverse() * ft;
  }
  urcl_ft_sensor_measurements_ = { ft[0], ft[1], ft[2], ft[3], ft[4], ft[5] };
}

void URPositionHardwareInterface::extractToolPose()
{
  // imported from ROS1 driver hardware_interface.cpp#L911-L928
  double tcp_angle =
      std::sqrt(std::pow(urcl_tcp_pose_[3], 2) + std::pow(urcl_tcp_pose_[4], 2) + std::pow(urcl_tcp_pose_[5], 2));

  tf2::Vector3 rotation_vec(urcl_tcp_pose_[3], urcl_tcp_pose_[4], urcl_tcp_pose_[5]);
  if (tcp_angle > 1e-16) {
    tcp_rotation_quat_.setRotation(rotation_vec.normalized(), tcp_angle);
  } else {
    tcp_rotation_quat_.setValue(0.0, 0.0, 0.0, 1.0);  // default Quaternion is 0,0,0,0 which is invalid
  }
  tcp_rotation_buffer.set(tcp_rotation_quat_);
}

hardware_interface::return_type URPositionHardwareInterface::prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces)
{
  hardware_interface::return_type ret_val = hardware_interface::return_type::OK;

  start_modes_ = std::vector<std::set<std::string>>(info_.joints.size());
  stop_modes_ = std::vector<std::vector<uint32_t>>(info_.joints.size());
  std::vector<std::vector<std::string>> control_modes(info_.joints.size());
  const std::string tf_prefix = info_.hardware_parameters.at("tf_prefix");

  // Assess current state
  for (auto i = 0u; i < info_.joints.size(); i++) {
    if (position_controller_running_) {
      control_modes[i] = { hardware_interface::HW_IF_POSITION };
    }
    if (velocity_controller_running_) {
      control_modes[i] = { hardware_interface::HW_IF_VELOCITY };
    }
    if (torque_controller_running_) {
      control_modes[i] = { hardware_interface::HW_IF_EFFORT };
    }
    if (force_mode_controller_running_) {
      control_modes[i].push_back(FORCE_MODE_GPIO);
    }
    if (passthrough_trajectory_controller_running_) {
      control_modes[i].push_back(PASSTHROUGH_GPIO);
    }
    if (freedrive_mode_controller_running_) {
      control_modes[i].push_back(FREEDRIVE_MODE_GPIO);
    }
    if (tool_contact_controller_running_) {
      control_modes[i].push_back(TOOL_CONTACT_GPIO);
    }
    if (motion_primitives_forward_controller_running_) {
      control_modes[i].push_back(HW_IF_MOTION_PRIMITIVES);
    }
    if (twist_controller_running_) {
      control_modes[i].push_back(TWIST_GPIO);
    }
  }

  auto is_mode_compatible = [this](const std::string& mode, const auto& other_modes) {
    for (auto& other : other_modes) {
      if (mode == other)
        continue;

      if (mode_compatibility_[mode][other] == false) {
        RCLCPP_ERROR(get_logger(), "Starting %s together with %s is not allowed. ", mode.c_str(), other.c_str());
        return false;
      }
    }
    return true;
  };

  // Starting interfaces
  // If a joint has been reserved already, raise an error.
  // Modes that are not directly mapped to a single joint such as force_mode reserve all joints.
  for (const auto& key : start_interfaces) {
    for (auto i = 0u; i < info_.joints.size(); i++) {
      const std::vector<std::pair<std::string, std::string>> start_modes_to_check{
        { info_.joints[i].name + "/" + hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_POSITION },
        { info_.joints[i].name + "/" + hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_VELOCITY },
        { info_.joints[i].name + "/" + hardware_interface::HW_IF_EFFORT, hardware_interface::HW_IF_EFFORT },
        { tf_prefix + FORCE_MODE_GPIO + "/type", FORCE_MODE_GPIO },
        { tf_prefix + PASSTHROUGH_GPIO + "/setpoint_positions_" + std::to_string(i), PASSTHROUGH_GPIO },
        { tf_prefix + FREEDRIVE_MODE_GPIO + "/async_success", FREEDRIVE_MODE_GPIO },
        { tf_prefix + TOOL_CONTACT_GPIO + "/tool_contact_set_state", TOOL_CONTACT_GPIO },
        { tf_prefix + HW_IF_MOTION_PRIMITIVES + "/motion_type", HW_IF_MOTION_PRIMITIVES },
        { tf_prefix + TWIST_GPIO + "/linear_velocity_x", TWIST_GPIO }
      };

      for (auto& item : start_modes_to_check) {
        if (key == item.first) {
          if (!is_mode_compatible(item.second, start_modes_[i])) {
            return hardware_interface::return_type::ERROR;
          }
          start_modes_[i].insert(item.second);
          continue;
        }
      }
    }
  }

  // effort control is only available from 5.23.0 / 10.10.0
  if (std::any_of(start_modes_.begin(), start_modes_.end(), [&](const std::set<std::string>& modes) {
        return std::any_of(modes.begin(), modes.end(),
                           [&](const std::string& mode) { return mode == hardware_interface::HW_IF_EFFORT; });
      })) {
    if ((version_info_.major == 5 && version_info_.minor < 23) ||
        (version_info_.major == 10 && version_info_.minor < 10) || version_info_.major < 5) {
      RCLCPP_ERROR(get_logger(), "Requested to use effort interface on a robot version that doesn't support it. Torque "
                                 "control is available from robot software 5.23.0 / 10.10.0 on.");
      return hardware_interface::return_type::ERROR;
    }
  }

  if (!std::all_of(start_modes_.begin() + 1, start_modes_.end(),
                   [&](const std::set<std::string>& other) { return other == start_modes_[0]; })) {
    RCLCPP_ERROR(get_logger(), "Start modes of all joints have to be the same.");
    return hardware_interface::return_type::ERROR;
  }

  // Stopping interfaces
  // add stop interface per joint in tmp var for later check
  for (const auto& key : stop_interfaces) {
    for (auto i = 0u; i < info_.joints.size(); i++) {
      const std::vector<std::tuple<std::string, std::string, StoppingInterface>> stop_modes_to_check{
        { info_.joints[i].name + "/" + hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_POSITION,
          StoppingInterface::STOP_POSITION },
        { info_.joints[i].name + "/" + hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_VELOCITY,
          StoppingInterface::STOP_VELOCITY },
        { info_.joints[i].name + "/" + hardware_interface::HW_IF_EFFORT, hardware_interface::HW_IF_EFFORT,
          StoppingInterface::STOP_TORQUE },
        { tf_prefix + FORCE_MODE_GPIO + "/disable_cmd", FORCE_MODE_GPIO, StoppingInterface::STOP_FORCE_MODE },
        { tf_prefix + PASSTHROUGH_GPIO + "/setpoint_positions_" + std::to_string(i), PASSTHROUGH_GPIO,
          StoppingInterface::STOP_PASSTHROUGH },
        { tf_prefix + FREEDRIVE_MODE_GPIO + "/async_success", FREEDRIVE_MODE_GPIO, StoppingInterface::STOP_FREEDRIVE },
        { tf_prefix + TOOL_CONTACT_GPIO + "/tool_contact_set_state", TOOL_CONTACT_GPIO,
          StoppingInterface::STOP_TOOL_CONTACT },
        { tf_prefix + HW_IF_MOTION_PRIMITIVES + "/motion_type", HW_IF_MOTION_PRIMITIVES,
          StoppingInterface::STOP_MOTION_PRIMITIVES },
        { tf_prefix + TWIST_GPIO + "/linear_velocity_x", TWIST_GPIO, StoppingInterface::STOP_TWIST }
      };
      for (auto& item : stop_modes_to_check) {
        if (key == std::get<0>(item)) {
          stop_modes_[i].push_back(std::get<2>(item));
          control_modes[i].erase(
              std::remove_if(control_modes[i].begin(), control_modes[i].end(),
                             [&item](const std::string& entry) { return entry == std::get<1>(item); }),
              control_modes[i].end());
        }
      }
    }
  }

  // Do not start conflicting controllers
  for (auto& start_mode : start_modes_[0]) {
    if (!is_mode_compatible(start_mode, control_modes[0])) {
      return hardware_interface::return_type::ERROR;
    }
  }

  controllers_initialized_ = true;
  return ret_val;
}

hardware_interface::return_type URPositionHardwareInterface::perform_command_mode_switch(
    const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces)
{
  using hardware_return = hardware_interface::return_type;
  hardware_return ret_val = hardware_return::OK;

  // Check controllers that can fail first
  bool tool_contact_stop_success = true;
  if (stop_modes_.size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                           StoppingInterface::STOP_TOOL_CONTACT) != stop_modes_[0].end()) {
    tool_contact_stop_success = endToolContactOnDriver();
    if (tool_contact_stop_success) {
      tool_contact_controller_running_ = false;
      tool_contact_result_ = 3.0;
    }
  }

  bool force_mode_stop_success = true;
  if (stop_modes_[0].size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                              StoppingInterface::STOP_FORCE_MODE) != stop_modes_[0].end()) {
    force_mode_stop_success = stop_force_mode();
    if (force_mode_stop_success) {
      force_mode_controller_running_ = false;
    }
  }

  if (!force_mode_stop_success || !tool_contact_stop_success) {
    return hardware_return::ERROR;
  }

  if (stop_modes_[0].size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                              StoppingInterface::STOP_POSITION) != stop_modes_[0].end()) {
    position_controller_running_ = false;
    urcl_position_commands_ = urcl_position_commands_old_ = urcl_joint_positions_;
  }
  if (stop_modes_[0].size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                              StoppingInterface::STOP_VELOCITY) != stop_modes_[0].end()) {
    velocity_controller_running_ = false;
    urcl_velocity_commands_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  }
  if (stop_modes_[0].size() != 0 &&
      std::find(stop_modes_[0].begin(), stop_modes_[0].end(), StoppingInterface::STOP_TORQUE) != stop_modes_[0].end()) {
    torque_controller_running_ = false;
    urcl_torque_commands_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  }

  if (stop_modes_[0].size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                              StoppingInterface::STOP_PASSTHROUGH) != stop_modes_[0].end()) {
    passthrough_trajectory_controller_running_ = false;
    passthrough_trajectory_abort_ = 1.0;
    trajectory_joint_positions_.clear();
    trajectory_joint_accelerations_.clear();
    trajectory_joint_velocities_.clear();
  }
  if (stop_modes_.size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                           StoppingInterface::STOP_FREEDRIVE) != stop_modes_[0].end()) {
    freedrive_mode_controller_running_ = false;
    freedrive_activated_ = false;
    // freedrive_mode_abort_ belongs to the async thread, which reads it from this interface.
    set_command(freedrive_mode_abort_handle_, 1.0, false);
  }

  if (stop_modes_.size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                           StoppingInterface::STOP_MOTION_PRIMITIVES) != stop_modes_[0].end()) {
    motion_primitives_forward_controller_running_ = false;
    resetMoprimCmdInterfaces();
    current_moprim_execution_status_ = MoprimExecutionState::IDLE;
    ready_for_new_moprim_ = false;
  }
  if (stop_modes_.size() != 0 && std::find(stop_modes_[0].begin(), stop_modes_[0].end(),
                                           StoppingInterface::STOP_TOOL_CONTACT) != stop_modes_[0].end()) {
    tool_contact_controller_running_ = false;
    resetToolContactOnStop(tool_contact_set_state_, tool_contact_state_, tool_contact_result_);
    ur_driver_->endToolContact();
  }

  if (stop_modes_.size() != 0 &&
      std::find(stop_modes_[0].begin(), stop_modes_[0].end(), StoppingInterface::STOP_TWIST) != stop_modes_[0].end()) {
    twist_controller_running_ = false;
    urcl_twist_commands_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  }

  if (start_modes_.size() != 0 && std::find(start_modes_[0].begin(), start_modes_[0].end(),
                                            hardware_interface::HW_IF_POSITION) != start_modes_[0].end()) {
    velocity_controller_running_ = false;
    torque_controller_running_ = false;
    passthrough_trajectory_controller_running_ = false;
    motion_primitives_forward_controller_running_ = false;
    urcl_position_commands_ = urcl_position_commands_old_ = urcl_joint_positions_;
    position_controller_running_ = true;

  } else if (start_modes_[0].size() != 0 && std::find(start_modes_[0].begin(), start_modes_[0].end(),
                                                      hardware_interface::HW_IF_VELOCITY) != start_modes_[0].end()) {
    position_controller_running_ = false;
    torque_controller_running_ = false;
    passthrough_trajectory_controller_running_ = false;
    motion_primitives_forward_controller_running_ = false;
    urcl_velocity_commands_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
    velocity_controller_running_ = true;
  } else if (start_modes_[0].size() != 0 && std::find(start_modes_[0].begin(), start_modes_[0].end(),
                                                      hardware_interface::HW_IF_EFFORT) != start_modes_[0].end()) {
    position_controller_running_ = false;
    velocity_controller_running_ = false;
    torque_controller_running_ = true;
    passthrough_trajectory_controller_running_ = false;
    urcl_torque_commands_ = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  }
  if (start_modes_[0].size() != 0 &&
      std::find(start_modes_[0].begin(), start_modes_[0].end(), FORCE_MODE_GPIO) != start_modes_[0].end()) {
    motion_primitives_forward_controller_running_ = false;
    force_mode_controller_running_ = true;
  }
  if (start_modes_[0].size() != 0 &&
      std::find(start_modes_[0].begin(), start_modes_[0].end(), PASSTHROUGH_GPIO) != start_modes_[0].end()) {
    velocity_controller_running_ = false;
    position_controller_running_ = false;
    motion_primitives_forward_controller_running_ = false;
    torque_controller_running_ = false;
    passthrough_trajectory_controller_running_ = true;
    passthrough_trajectory_abort_ = 0.0;
  }
  if (start_modes_[0].size() != 0 &&
      std::find(start_modes_[0].begin(), start_modes_[0].end(), FREEDRIVE_MODE_GPIO) != start_modes_[0].end()) {
    velocity_controller_running_ = false;
    position_controller_running_ = false;
    motion_primitives_forward_controller_running_ = false;
    torque_controller_running_ = false;
    freedrive_mode_controller_running_ = true;
    freedrive_activated_ = false;
  }
  if (start_modes_[0].size() != 0 &&
      std::find(start_modes_[0].begin(), start_modes_[0].end(), HW_IF_MOTION_PRIMITIVES) != start_modes_[0].end()) {
    velocity_controller_running_ = false;
    position_controller_running_ = false;
    freedrive_mode_controller_running_ = false;
    passthrough_trajectory_controller_running_ = false;
    force_mode_controller_running_ = false;

    resetMoprimCmdInterfaces();
    current_moprim_execution_status_ = MoprimExecutionState::IDLE;
    ready_for_new_moprim_ = true;
    motion_primitives_forward_controller_running_ = true;

    RCLCPP_INFO(get_logger(), "Motion primitives mode started.");
  }
  if (start_modes_[0].size() != 0 &&
      std::find(start_modes_[0].begin(), start_modes_[0].end(), TOOL_CONTACT_GPIO) != start_modes_[0].end()) {
    tool_contact_controller_running_ = true;
  }
  if (start_modes_[0].size() != 0 &&
      std::find(start_modes_[0].begin(), start_modes_[0].end(), TWIST_GPIO) != start_modes_[0].end()) {
    velocity_controller_running_ = false;
    position_controller_running_ = false;
    twist_controller_running_ = true;
  }
  start_modes_.clear();
  stop_modes_.clear();

  // Publish the commands changed above before the controllers get activated.
  push_command_mirrors(command_mirrors_, false);

  return ret_val;
}

bool URPositionHardwareInterface::start_force_mode()
{
  bool write_success = true;

  for (size_t i = 0; i < force_mode_selection_vector_.size(); i++) {
    force_mode_selection_vector_copy_[i] = force_mode_selection_vector_[i];
  }
  /* Check version of robot to ensure that the correct startForceMode is called. */
  if (ur_driver_->getVersion().major < 5) {
    write_success =
        ur_driver_->startForceMode(force_mode_task_frame_, force_mode_selection_vector_copy_, force_mode_wrench_,
                                   force_mode_type_, force_mode_limits_, force_mode_damping_);
    if (force_mode_gain_scaling_ != 0.5) {
      RCLCPP_WARN(rclcpp::get_logger("URPositionHardwareInterface"), "Force mode gain scaling cannot be used on "
                                                                     "CB3 "
                                                                     "robots. Starting force mode, but "
                                                                     "disregarding "
                                                                     "gain scaling.");
    }
  } else {
    write_success =
        ur_driver_->startForceMode(force_mode_task_frame_, force_mode_selection_vector_copy_, force_mode_wrench_,
                                   force_mode_type_, force_mode_limits_, force_mode_damping_, force_mode_gain_scaling_);
  }
  force_mode_async_success_ = static_cast<double>(write_success);
  for (size_t i = 0; i < 6; i++) {
    force_mode_task_frame_[i] = NO_NEW_CMD_;
    force_mode_selection_vector_[i] = static_cast<uint32_t>(NO_NEW_CMD_);
    force_mode_wrench_[i] = NO_NEW_CMD_;
    force_mode_limits_[i] = NO_NEW_CMD_;
  }
  force_mode_type_ = static_cast<unsigned int>(NO_NEW_CMD_);
  force_mode_damping_ = NO_NEW_CMD_;
  force_mode_gain_scaling_ = NO_NEW_CMD_;
  return write_success;
}

bool URPositionHardwareInterface::stop_force_mode()
{
  bool write_success = endForceModeOnDriver();
  force_mode_async_success_ = static_cast<double>(write_success);
  force_mode_disable_cmd_ = NO_NEW_CMD_;
  return write_success;
}

bool URPositionHardwareInterface::endForceModeOnDriver()
{
  return ur_driver_->endForceMode();
}

bool URPositionHardwareInterface::check_passthrough_trajectory_controller()
{
  auto& last_time = passthrough_last_point_time_;
  auto& point_index_received = passthrough_point_index_received_;
  auto& point_index_sent = passthrough_point_index_sent_;
  auto& trajectory_started = passthrough_trajectory_started_;
  // See passthrough_trajectory_controller.hpp for an explanation of the passthrough_trajectory_transfer_state_ values.

  // Check every write to the hardware to report back to "write" function
  bool write_success = true;

  // We should abort and are not in state IDLE
  if (passthrough_trajectory_abort_ == 1.0 && passthrough_trajectory_transfer_state_ != 0.0) {
    if (!writeTrajectoryControlMessageToDriver(urcl::control::TrajectoryControlMessage::TRAJECTORY_CANCEL)) {
      return false;
    }
  } else if (passthrough_trajectory_transfer_state_ == 6.0) {
    if (passthrough_trajectory_size_ != trajectory_joint_positions_.size()) {
      trajectory_joint_positions_.resize(passthrough_trajectory_size_);
      trajectory_joint_velocities_.resize(passthrough_trajectory_size_);
      trajectory_joint_accelerations_.resize(passthrough_trajectory_size_);
      trajectory_times_.resize(passthrough_trajectory_size_);
    }
    RCLCPP_INFO(get_logger(), "Got a new trajectory with %lu points.",
                static_cast<size_t>(passthrough_trajectory_size_));
    point_index_received = 0;
    point_index_sent = 0;
    trajectory_started = false;
    last_time = 0.0;
    passthrough_trajectory_transfer_state_ = 1.0;
  } else if (passthrough_trajectory_transfer_state_ == 2.0) {
    passthrough_trajectory_abort_ = 0.0;
    trajectory_joint_positions_[point_index_received] = passthrough_trajectory_positions_;

    trajectory_times_[point_index_received] = passthrough_trajectory_time_from_start_ - last_time;
    last_time = passthrough_trajectory_time_from_start_;

    trajectory_joint_velocities_[point_index_received] = passthrough_trajectory_velocities_;
    trajectory_joint_accelerations_[point_index_received] = passthrough_trajectory_accelerations_;

    point_index_received++;
    passthrough_trajectory_transfer_state_ = 1.0;

    // Once we received enough points so we can move for at least 5 cycles, we start executing
    if ((passthrough_trajectory_time_from_start_ > 5.0 / static_cast<double>(info_.rw_rate) ||
         point_index_received == passthrough_trajectory_size_) &&
        !trajectory_started) {
      if (!writeTrajectoryControlMessageToDriver(urcl::control::TrajectoryControlMessage::TRAJECTORY_START,
                                                 trajectory_joint_positions_.size())) {
        return false;
      }
      trajectory_started = true;
    }
  } else if (passthrough_trajectory_transfer_state_ == 3.0) {
    passthrough_trajectory_abort_ = 0.0;
    passthrough_trajectory_transfer_state_ = 4.0;
  } else if (passthrough_trajectory_transfer_state_ == 4.0) {
    if (point_index_sent == trajectory_joint_positions_.size()) {
      trajectory_joint_positions_.clear();
      trajectory_joint_accelerations_.clear();
      trajectory_joint_velocities_.clear();
      trajectory_times_.clear();
      last_time = 0.0;
    }
  }

  // We basically get a setpoint from the controller in each cycle. We send all the points that we
  // already received down to the hardware.
  if (trajectory_started && point_index_sent <= trajectory_joint_positions_.size() &&
      point_index_sent < point_index_received) {
    bool error = false;
    /* Write the appropriate type of point depending on the combination of positions, velocities and accelerations. */
    for (size_t i = point_index_sent; i < point_index_received; i++) {
      if (is_valid_joint_information(trajectory_joint_positions_)) {
        if (!is_valid_joint_information(trajectory_joint_velocities_) &&
            !is_valid_joint_information(trajectory_joint_accelerations_)) {
          write_success = ur_driver_->writeTrajectorySplinePoint(
              trajectory_joint_positions_[i], urcl::vector6d_t{ 0, 0, 0, 0, 0, 0 }, trajectory_times_[i]);
        } else if (is_valid_joint_information(trajectory_joint_velocities_) &&
                   !is_valid_joint_information(trajectory_joint_accelerations_)) {
          write_success = ur_driver_->writeTrajectorySplinePoint(trajectory_joint_positions_[i],
                                                                 trajectory_joint_velocities_[i], trajectory_times_[i]);
        } else if (!is_valid_joint_information(trajectory_joint_velocities_) &&
                   is_valid_joint_information(trajectory_joint_accelerations_)) {
          RCLCPP_ERROR(get_logger(), "Accelerations but no velocities given. If you want to specify accelerations with "
                                     "a 0 velocity, please do that explicitly.");
          error = true;
          break;

        } else if (is_valid_joint_information(trajectory_joint_velocities_) &&
                   is_valid_joint_information(trajectory_joint_accelerations_)) {
          write_success =
              ur_driver_->writeTrajectorySplinePoint(trajectory_joint_positions_[i], trajectory_joint_velocities_[i],
                                                     trajectory_joint_accelerations_[i], trajectory_times_[i]);
        }
      } else {
        RCLCPP_ERROR(get_logger(), "Trajectory points without position information are not supported.");
        error = true;
        break;
      }
      if (!write_success) {
        return false;
      }
      point_index_sent++;
    }
    if (error) {
      passthrough_trajectory_abort_ = 1.0;
      passthrough_trajectory_transfer_state_ = 5.0;
      return write_success;
    }
  }
  return write_success;
}

void URPositionHardwareInterface::trajectory_done_callback(urcl::control::TrajectoryResult result)
{
  RCLCPP_INFO(get_logger(), "Trajectory done callback called with result: %d", static_cast<int>(result));
  // The passthrough members are synchronized with their command interfaces in write(). Writing them here would race
  // with that, so write() applies the result.
  trajectory_result_ = static_cast<int>(result);

  if (result == urcl::control::TrajectoryResult::TRAJECTORY_RESULT_CANCELED) {
    RCLCPP_INFO(get_logger(), "Robot stopped, TRAJECTORY_RESULT_CANCELED");
    current_moprim_execution_status_ = MoprimExecutionState::STOPPED;
  }
  return;
}

bool URPositionHardwareInterface::is_valid_joint_information(std::vector<std::array<double, 6>> data)
{
  return (data.size() > 0 && !std::isnan(data[0][0]));
}

bool URPositionHardwareInterface::handleMoprimCommands()
{
  bool write_success = true;
  // Check if we have a new command
  if (!std::isnan(hw_moprim_commands_[0])) {
    ready_for_new_moprim_ = false;  // set to false to indicate that the driver is busy handling a command
    // set state interface immediately
    // --> if waiting for next read() cycle it happens sometimes that a command is overwritten
    hw_moprim_states_[1] = static_cast<double>(ready_for_new_moprim_);

    switch (static_cast<uint8_t>(hw_moprim_commands_[0])) {
      case static_cast<uint8_t>(MoprimMotionHelperType::STOP_MOTION):
      {
        RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Received Motion Primitives STOP command");
        resetMoprimCmdInterfaces();
        build_moprim_sequence_ = false;
        moprim_sequence_.clear();  // delete motion sequence
        if (!writeTrajectoryControlMessageToDriver(urcl::control::TrajectoryControlMessage::TRAJECTORY_CANCEL, -1,
                                                   urcl::RobotReceiveTimeout::millisec(2000))) {
          return false;
        }
        current_moprim_execution_status_ = MoprimExecutionState::STOPPING;
        ready_for_new_moprim_ = false;
        break;
      }
      case static_cast<uint8_t>(MoprimMotionHelperType::RESET_STOP):
      {
        RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Received RESET_STOP command");
        resetMoprimCmdInterfaces();
        current_moprim_execution_status_ = MoprimExecutionState::IDLE;
        ready_for_new_moprim_ = true;  // set to true to allow sending new commands
        break;
      }
      default:
      {
        RCLCPP_DEBUG(rclcpp::get_logger("URPositionHardwareInterface"), "Received moprim command");
        // Push command to thread-safe queue
        if (!moprim_cmd_queue_.push(hw_moprim_commands_)) {
          RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Failed to push command to "
                                                                          "moprim_cmd_queue_");
          return false;
        }
        resetMoprimCmdInterfaces();
        ready_for_new_moprim_ = true;  // set to true to allow sending new commands
        break;
      }
    }
  }
  // Send keepalive if current_moprim_execution_status_ is not EXECUTING
  if (ur_driver_ && current_moprim_execution_status_ != MoprimExecutionState::EXECUTING) {
    write_success = writeKeepaliveToDriver();
  }
  return write_success;
}

void URPositionHardwareInterface::resetMoprimCmdInterfaces()
{
  std::fill(hw_moprim_commands_.begin(), hw_moprim_commands_.end(), std::numeric_limits<double>::quiet_NaN());
}

void URPositionHardwareInterface::asyncMoprimCmdThread()
{
  while (!async_moprim_thread_shutdown_) {
    // Check for new commands
    if (moprim_cmd_queue_.pop(current_moprim_command_)) {
      processMoprimMotionCmd(current_moprim_command_);
    }
    // Small sleep to prevent busy waiting
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "[asyncMoprimCmdThread] Exiting");
}

void URPositionHardwareInterface::processMoprimMotionCmd(const std::array<double, 25>& command)
{
  if (std::isnan(command[0])) {
    return;
  }
  double velocity, acceleration, move_time;
  double motion_type = command[0];
  double blend_radius = command[21];

  try {
    switch (static_cast<uint8_t>(motion_type)) {
      case static_cast<uint8_t>(MoprimMotionHelperType::MOTION_SEQUENCE_START):
      {
        RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"), "Received MOTION_SEQUENCE_START: add all "
                                                                       "following commands to the motion sequence.");
        build_moprim_sequence_ = true;  // set flag to put all following commands into the motion sequence
        moprim_sequence_.clear();
        return;
      }

      case static_cast<uint8_t>(MoprimMotionHelperType::MOTION_SEQUENCE_END):
      {
        RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
                    "Received MOTION_SEQUENCE_END: executing motion sequence with %zu motion primitives",
                    moprim_sequence_.size());
        build_moprim_sequence_ = false;
        current_moprim_execution_status_ = MoprimExecutionState::EXECUTING;
        bool success = executeMoprimMotion(moprim_sequence_);
        moprim_sequence_.clear();
        if (success) {
          current_moprim_execution_status_ = MoprimExecutionState::SUCCESS;
        }
        return;
      }

      case MoprimMotionType::LINEAR_JOINT:
      {  // moveJ
        // Check if joint positions are valid
        for (int i = 1; i <= 6; ++i) {
          if (std::isnan(command[i])) {
            RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Invalid motion command: joint positions "
                                                                            "contain NaN values");
            current_moprim_execution_status_ = MoprimExecutionState::ERROR;
            return;
          }
        }
        urcl::vector6d_t joint_positions = { command[1], command[2], command[3], command[4], command[5], command[6] };

        // Get move_time OR (velocity AND acceleration)
        if (!getMoprimTimeOrVelAndAcc(command, velocity, acceleration, move_time)) {
          RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Invalid move_time, velocity or acceleration "
                                                                          "values");
          current_moprim_execution_status_ = MoprimExecutionState::ERROR;
          return;
        }

        // Check if the command is part of a motion sequence or a single command
        if (build_moprim_sequence_) {  // Add command to motion sequence
          moprim_sequence_.emplace_back(std::make_shared<urcl::control::MoveJPrimitive>(
              joint_positions, blend_radius, std::chrono::milliseconds(static_cast<int>(move_time * 1000)),
              acceleration, velocity));
          RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
                      "Added moveJ to motion sequence with joint positions: [%f, %f, %f, %f, %f, %f], "
                      "velocity: %f, acceleration: %f, move_time: %f, blend_radius: %f",
                      joint_positions[0], joint_positions[1], joint_positions[2], joint_positions[3],
                      joint_positions[4], joint_positions[5], velocity, acceleration, move_time, blend_radius);
          return;
        } else {  // execute single primitive directly
          current_moprim_execution_status_ = MoprimExecutionState::EXECUTING;
          RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
                      "Executing moveJ with joint positions: [%f, %f, %f, %f, %f, %f], "
                      "velocity: %f, acceleration: %f, move_time: %f, blend_radius: %f",
                      joint_positions[0], joint_positions[1], joint_positions[2], joint_positions[3],
                      joint_positions[4], joint_positions[5], velocity, acceleration, move_time, blend_radius);
          bool success = executeMoprimMotion({ std::make_shared<urcl::control::MoveJPrimitive>(
              joint_positions, blend_radius, std::chrono::milliseconds(static_cast<int>(move_time * 1000)),
              acceleration, velocity) });
          if (success) {
            current_moprim_execution_status_ = MoprimExecutionState::SUCCESS;
          }
          return;
        }
        break;
      }

      case MoprimMotionType::LINEAR_CARTESIAN:
      {  // moveL
        // Check if pose values (position and quaternion) are valid
        for (int i = 7; i <= 13; ++i) {
          if (std::isnan(command[i])) {
            RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Invalid motion command: pose contains NaN "
                                                                            "values");
            current_moprim_execution_status_ = MoprimExecutionState::ERROR;
            return;
          }
        }
        double rx, ry, rz;
        quaternionToRotVec(command[10], command[11], command[12], command[13], rx, ry, rz);
        urcl::Pose pose = { command[7], command[8], command[9], rx, ry, rz };

        // Get move_time OR (velocity AND acceleration)
        if (!getMoprimTimeOrVelAndAcc(command, velocity, acceleration, move_time)) {
          RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Invalid move_time, velocity or acceleration "
                                                                          "values");
          current_moprim_execution_status_ = MoprimExecutionState::ERROR;
          return;
        }

        // Check if the command is part of a motion sequence or a single command
        if (build_moprim_sequence_) {  // Add command to motion sequence
          moprim_sequence_.emplace_back(std::make_shared<urcl::control::MoveLPrimitive>(
              pose, blend_radius, std::chrono::milliseconds(static_cast<int>(move_time * 1000)), acceleration,
              velocity));
          RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
                      "Added  moveL to motion sequence with pose: [%f, %f, %f, %f, %f, %f], "
                      "velocity: %f, acceleration: %f, move_time: %f, blend_radius: %f",
                      pose.x, pose.y, pose.z, pose.rx, pose.ry, pose.rz, velocity, acceleration, move_time,
                      blend_radius);
          return;
        } else {  // execute single primitive directly
          current_moprim_execution_status_ = MoprimExecutionState::EXECUTING;
          RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
                      "Executing moveL with pose: [%f, %f, %f, %f, %f, %f], "
                      "velocity: %f, acceleration: %f, move_time: %f, blend_radius: %f",
                      pose.x, pose.y, pose.z, pose.rx, pose.ry, pose.rz, velocity, acceleration, move_time,
                      blend_radius);
          bool success = executeMoprimMotion({ std::make_shared<urcl::control::MoveLPrimitive>(
              pose, blend_radius, std::chrono::milliseconds(static_cast<int>(move_time * 1000)), acceleration,
              velocity) });
          if (success) {
            current_moprim_execution_status_ = MoprimExecutionState::SUCCESS;
          }
          return;
        }
        break;
      }

      case MoprimMotionType::CIRCULAR_CARTESIAN:
      {  // CIRC
        // Check if pose values (position and quaternion) are valid
        for (int i = 7; i <= 20; ++i) {
          if (std::isnan(command[i])) {
            RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Invalid motion command: pose contains NaN "
                                                                            "values");
            current_moprim_execution_status_ = MoprimExecutionState::ERROR;
            return;
          }
        }

        // 0: Unconstrained mode, 1: Fixed mode
        // (https://www.universal-robots.com/manuals/EN/HTML/SW5_22/Content/prod-scriptmanual/all_scripts/movec_pose_via_pose_toa1.htm)
        int32_t mode = 0;

        // Get velocity and acceleration)
        if (!getMoprimVelAndAcc(command, velocity, acceleration, move_time)) {
          RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Invalid velocity or acceleration values");
          current_moprim_execution_status_ = MoprimExecutionState::ERROR;
          return;
        }

        double via_rx, via_ry, via_rz;
        quaternionToRotVec(command[17], command[18], command[19], command[20], via_rx, via_ry, via_rz);
        urcl::Pose via_pose = { command[14], command[15], command[16], via_rx, via_ry, via_rz };

        double goal_rx, goal_ry, goal_rz;
        quaternionToRotVec(command[10], command[11], command[12], command[13], goal_rx, goal_ry, goal_rz);
        urcl::Pose goal_pose = { command[7], command[8], command[9], goal_rx, goal_ry, goal_rz };

        // Check if the command is part of a motion sequence or a single command
        if (build_moprim_sequence_) {  // Add command to motion sequence
          moprim_sequence_.emplace_back(std::make_shared<urcl::control::MoveCPrimitive>(
              via_pose, goal_pose, blend_radius, acceleration, velocity, mode));
          RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
                      "Added  moveC to motion sequence with via_pose: [%f, %f, %f, %f, %f, %f], "
                      "goal_pose: [%f, %f, %f, %f, %f, %f], velocity: %f,"
                      "acceleration: %f, blend_radius: %f, mode: %d",
                      via_pose.x, via_pose.y, via_pose.z, via_pose.rx, via_pose.ry, via_pose.rz, goal_pose.x,
                      goal_pose.y, goal_pose.z, goal_pose.rx, goal_pose.ry, goal_pose.rz, velocity, acceleration,
                      blend_radius, mode);
          return;
        } else {  // execute single primitive directly
          current_moprim_execution_status_ = MoprimExecutionState::EXECUTING;
          RCLCPP_INFO(rclcpp::get_logger("URPositionHardwareInterface"),
                      "Executing moveC with via_pose: [%f, %f, %f, %f, %f, %f], "
                      "goal_pose: [%f, %f, %f, %f, %f, %f], velocity: %f,"
                      "acceleration: %f, blend_radius: %f, mode: %d",
                      via_pose.x, via_pose.y, via_pose.z, via_pose.rx, via_pose.ry, via_pose.rz, goal_pose.x,
                      goal_pose.y, goal_pose.z, goal_pose.rx, goal_pose.ry, goal_pose.rz, velocity, acceleration,
                      blend_radius, mode);
          bool success = executeMoprimMotion({ std::make_shared<urcl::control::MoveCPrimitive>(
              via_pose, goal_pose, blend_radius, acceleration, velocity, mode) });
          if (success) {
            current_moprim_execution_status_ = MoprimExecutionState::SUCCESS;
          }
          return;
        }
        break;
      }

      default:
      {
        RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"),
                     "Invalid motion command: motion type %f is not supported", motion_type);
        current_moprim_execution_status_ = MoprimExecutionState::ERROR;
        return;
      }
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "Failed to execute motion command: %s", e.what());
    current_moprim_execution_status_ = MoprimExecutionState::ERROR;
  }
}

bool URPositionHardwareInterface::executeMoprimMotion(
    const std::vector<std::shared_ptr<urcl::control::MotionPrimitive>>& motion_sequence)
{
  // Publish the flag before checking shutdown so stop() either sees it and cancels, or we see shutdown.
  moprim_motion_executing_ = true;
  if (async_moprim_thread_shutdown_) {
    moprim_motion_executing_ = false;
    RCLCPP_WARN(get_logger(), "Not executing motion primitive, hardware interface is stopping.");
    return false;
  }
  bool success = false;
  try {
    success = executeMotionOnExecutor(motion_sequence);
  } catch (...) {
    moprim_motion_executing_ = false;
    throw;
  }
  moprim_motion_executing_ = false;
  return success;
}

bool URPositionHardwareInterface::executeMotionOnExecutor(
    const std::vector<std::shared_ptr<urcl::control::MotionPrimitive>>& motion_sequence)
{
  return instruction_executor_->executeMotion(motion_sequence);
}

bool URPositionHardwareInterface::cancelMotionOnExecutor()
{
  return instruction_executor_ && instruction_executor_->cancelMotion();
}

void URPositionHardwareInterface::quaternionToRotVec(double qx, double qy, double qz, double qw, double& rx, double& ry,
                                                     double& rz)
{
  tf2::Quaternion q(qx, qy, qz, qw);
  const double angle = q.getAngle();
  const auto axis = q.getAxis();
  rx = axis.x() * angle;  // rx
  ry = axis.y() * angle;  // ry
  rz = axis.z() * angle;  // rz
}

bool URPositionHardwareInterface::getMoprimTimeOrVelAndAcc(const std::array<double, 25>& command, double& velocity,
                                                           double& acceleration, double& move_time)
{
  // Check if move_time is valid
  if (!std::isnan(command[24]) && command[24] > 0.0) {
    move_time = command[24];
    // If move_time is valid, velocity and acceleration are ignored in moveJ and moveL, but must be > 0.0
    velocity = 1.0;
    acceleration = 1.0;
    return true;
  } else if (!std::isnan(command[22]) && command[22] > 0.0 && !std::isnan(command[23]) && command[23] > 0.0) {
    // If no valid move_time, check if velocity and acceleration are valid
    velocity = command[22];
    acceleration = command[23];
    move_time = 0.0;
    return true;
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"),
                 "Invalid motion parameters: move_time = %.3f, velocity = %.3f, acceleration = %.3f", command[24],
                 command[22], command[23]);

    return false;
  }
}

bool URPositionHardwareInterface::getMoprimVelAndAcc(const std::array<double, 25>& command, double& velocity,
                                                     double& acceleration, double& move_time)
{
  // Check if velocity and acceleration are valid
  if (!std::isnan(command[22]) && command[22] > 0.0 && !std::isnan(command[23]) && command[23] > 0.0) {
    velocity = command[22];
    acceleration = command[23];
    move_time = 0.0;
    return true;
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("URPositionHardwareInterface"), "velocity or acceleration is invalid");
    return false;
  }
}

}  // namespace ur_robot_driver

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(ur_robot_driver::URPositionHardwareInterface, hardware_interface::SystemInterface)
