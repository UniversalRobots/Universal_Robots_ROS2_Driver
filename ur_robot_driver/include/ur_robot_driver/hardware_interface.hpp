// Copyright 2019 FZI Forschungszentrum Informatik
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
 * \date    2019-04-11
 *
 * \author  Mathias Fuhrer mathias.fuhrer@b-robotized.de
 * \date    2025-05-28 – Added support for usage with motion_primitives_controller
 *
 */
//----------------------------------------------------------------------
#ifndef UR_ROBOT_DRIVER__HARDWARE_INTERFACE_HPP_
#define UR_ROBOT_DRIVER__HARDWARE_INTERFACE_HPP_

// System
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
#include <array>

// ros2_control hardware_interface
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

// UR stuff
#include "ur_client_library/ur/ur_driver.h"
#include "ur_client_library/ur/instruction_executor.h"
#include "ur_client_library/ur/robot_receive_timeout.h"
#include "ur_robot_driver/dashboard_client_ros.hpp"
#include "ur_dashboard_msgs/msg/robot_mode.hpp"

// ROS
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "control_msgs/msg/motion_primitive.hpp"
#include <realtime_tools/lock_free_queue.hpp>

// Motion primitives controller
#include "motion_primitives_controllers/motion_primitives_forward_controller.hpp"

using MoprimMotionType = control_msgs::msg::MotionPrimitive;
using MoprimMotionHelperType = motion_primitives_controllers::MotionHelperType;

namespace ur_robot_driver
{
enum class PausingState
{
  PAUSED,
  RUNNING,
  RAMPUP
};

/*!
 * \brief Source of the wrench the robot reports in the RTDE field actual_TCP_force on e-Series robots.
 */
enum class FtSensorSource
{
  INTERNAL,  ///< Built in wrist sensor. The wrench is given at the flange, in base orientation.
  EXTERNAL   ///< Sensor set up with ft_rtde_input_enable(). The wrench is given at the TCP, in base orientation.
};

enum StoppingInterface
{
  NONE,
  STOP_POSITION,
  STOP_VELOCITY,
  STOP_PASSTHROUGH,
  STOP_FORCE_MODE,
  STOP_FREEDRIVE,
  STOP_TOOL_CONTACT,
  STOP_MOTION_PRIMITIVES,
  STOP_TORQUE,
  STOP_TWIST,
};

// We define our own quaternion to use it as a buffer, since we need to pass pointers to the state
// interfaces.
struct Quaternion
{
  Quaternion() : x(0), y(0), z(0), w(0)
  {
  }

  void set(const tf2::Quaternion& q)
  {
    x = q.x();
    y = q.y();
    z = q.z();
    w = q.w();
  }

  double x;
  double y;
  double z;
  double w;
};

struct RobotTypeWithSeries
{
  urcl::RobotType robot_type;
  urcl::RobotSeries robot_series;
};

RobotTypeWithSeries robotTypeFromString(const std::string& robot_type_str);

/*!
 * \brief The HardwareInterface class handles the interface between the ROS system and the main
 * driver. It contains the read and write methods of the main control loop and registers various ROS
 * topics and services.
 */
class URPositionHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(URPositionHardwareInterface)
  URPositionHardwareInterface();
  virtual ~URPositionHardwareInterface();

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params) final;

  std::vector<hardware_interface::StateInterface::ConstSharedPtr> on_export_state_interfaces() final;

  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_command_interfaces() final;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) final;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) final;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) final;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) final;

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) final;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) final;

  hardware_interface::return_type prepare_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                              const std::vector<std::string>& stop_interfaces) final;

  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                              const std::vector<std::string>& stop_interfaces) final;

  /*!
   * \brief Callback to handle a change in the current state of the URCaps program running on the
   * robot. Executed only on the state change.
   *
   * \param program_running True when the URCap program is running on the robot.
   */
  void handleRobotProgramState(bool program_running);

  static constexpr double NO_NEW_CMD_ = std::numeric_limits<double>::quiet_NaN();

  void asyncThread();

protected:
  template <typename T>
  void readData(const std::unique_ptr<urcl::rtde_interface::DataPackage>& data_pkg, const std::string& var_name,
                T& data);
  template <typename T, size_t N>
  void readBitsetData(const std::unique_ptr<urcl::rtde_interface::DataPackage>& data_pkg, const std::string& var_name,
                      std::bitset<N>& data);

  // stop function used by on_shutdown and on_cleanup
  hardware_interface::CallbackReturn stop();

  // The driver keeps working on its member variables. Each exported interface handle is paired with the member that
  // holds its value, and both are synchronized at fixed points:
  // - States are pushed to their handles in read().
  // - Commands handled in the real-time loop are pulled from their handles at the start of write() and the values the
  //   hardware changed itself are pushed back at the end of write() and perform_command_mode_switch().
  // - Commands handled in checkAsyncIO() are pulled and pushed there, in the async thread.
  struct StateMirror
  {
    hardware_interface::StateInterface::SharedPtr handle;
    double* value;
  };
  struct CommandMirror
  {
    hardware_interface::CommandInterface::SharedPtr handle;
    double* value;
    // Value of the interface when it was last read or written
    double synced;
    // The hardware changed the value, but could not write it to the interface yet
    bool dirty;
  };
  void add_state_mirror(const std::string& prefix, const std::string& name, double* value);
  void add_command_mirror(const std::string& prefix, const std::string& name, double* value);
  void add_async_command_mirror(const std::string& prefix, const std::string& name, double* value);
  CommandMirror make_command_mirror(const std::string& prefix, const std::string& name, double* value);
  void push_state_mirrors();
  void pull_command_mirrors(std::vector<CommandMirror>& mirrors, bool blocking);
  void push_command_mirrors(std::vector<CommandMirror>& mirrors, bool blocking);

  std::vector<StateMirror> state_mirrors_;
  std::vector<CommandMirror> command_mirrors_;
  std::vector<CommandMirror> async_command_mirrors_;
  hardware_interface::CommandInterface::SharedPtr freedrive_mode_abort_handle_;

  void initAsyncIO();
  void checkAsyncIO();
  // Pending connector T2 runtime command, or the configured startup voltage once a program is connected.
  void handleConnectorT2Voltage();
  // ur_driver_->setToolVoltageT2. False when the driver is not up yet.
  virtual bool sendToolVoltageT2(int voltage);
  // Decides whether connector T2 can be commanded and whether its RTDE fields survived negotiation.
  // Called once from on_configure, after the driver exists and after any RTDE client reset.
  void configureToolConnectorT2();
  void updateNonDoubleValues();
  void extractToolPose();
  void transformForceTorque();

  /*!
   * \brief Expresses a wrench from the RTDE field actual_TCP_force at the TCP, in TCP orientation.
   *
   * \param ft_measurement Wrench as reported by the robot (force, then torque)
   * \param tcp_offset TCP offset relative to the flange as axis angle pose
   * \param tcp_pose TCP pose relative to the base as axis angle pose
   * \param e_series True for e-Series and newer, false for CB3
   * \param source Sensor the wrench comes from. Only used on e-Series and newer.
   *
   * \returns The wrench at the TCP, in TCP orientation
   */
  static urcl::vector6d_t transformForceTorque(const urcl::vector6d_t& ft_measurement,
                                               const urcl::vector6d_t& tcp_offset, const urcl::vector6d_t& tcp_pose,
                                               bool e_series, FtSensorSource source);

  /*!
   * \brief Parses the ft_sensor_source hardware parameter.
   *
   * \param value Parameter value. An empty string selects the internal sensor.
   *
   * \returns The sensor source, or std::nullopt if the value is not valid
   */
  static std::optional<FtSensorSource> parseFtSensorSource(const std::string& value);
  void start_force_mode();
  void stop_force_mode();
  void check_passthrough_trajectory_controller();
  // Applies the latest result from trajectory_done_callback(). Called from write().
  void handle_trajectory_result();
  // These send one message to the robot. False when it could not be sent, e.g. because the robot is not connected.
  virtual bool send_trajectory_control(urcl::control::TrajectoryControlMessage message, int point_number);
  virtual bool send_trajectory_point(const urcl::vector6d_t& positions, const urcl::vector6d_t& velocities,
                                     const urcl::vector6d_t* accelerations, double time);
  void trajectory_done_callback(urcl::control::TrajectoryResult result);
  bool is_valid_joint_information(std::vector<std::array<double, 6>> data);
  void tool_contact_callback(urcl::control::ToolContactResult);
  void check_tool_contact_controller();

  urcl::vector6d_t urcl_position_commands_;
  urcl::vector6d_t urcl_position_commands_old_;
  urcl::vector6d_t urcl_velocity_commands_;
  urcl::vector6d_t urcl_torque_commands_;
  urcl::vector6d_t urcl_twist_commands_;
  urcl::vector6d_t urcl_joint_positions_;
  urcl::vector6d_t urcl_joint_velocities_;
  urcl::vector6d_t urcl_joint_efforts_;
  urcl::vector6d_t urcl_ft_sensor_measurements_;
  urcl::vector6d_t urcl_tcp_pose_;
  urcl::vector6d_t urcl_target_tcp_pose_;
  urcl::vector6d_t tcp_offset_;
  tf2::Quaternion tcp_rotation_quat_;
  Quaternion tcp_rotation_buffer;

  bool packet_read_;

  uint32_t runtime_state_;
  bool controllers_initialized_;

  // actual_digital_output_bits: 0-7 standard, 8-15 configurable, 16-17 T0_DO, 18-21 T1_DO0-T1_DO3.
  // T1_DO0 is the Smart Panel LED. Command index i >= 16 is tool digital pin (i - 16), so 18-21 are tool pins 2-5.
  static constexpr size_t DIGITAL_OUTPUT_COUNT = 22;
  // actual_digital_input_bits: 0-7 standard, 8-15 configurable, 16-17 T0_CI.
  // CB7 tool flange V2 bits 18-23 are the T1 Smart Panel inputs B0 B1 B2 SB3 SB4 SD:
  // 18 B0 T1_DI0 Left, 19 B1 T1_DI1 Center, 20 B2 T1_DI2 Right,
  // 21 SB3 T1_CI0 and 22 SB4 T1_CI1 are a configurable safety-rated 2PE and can be used as the Freedrive pair,
  // 23 SD T1_CONNECTED Smart Panel detect.
  static constexpr size_t STANDARD_DIGITAL_INPUT_COUNT = 18;
  static constexpr size_t T1_SMART_PANEL_DIGITAL_INPUT_BIT = 18;
  static constexpr size_t T1_SMART_PANEL_DIGITAL_INPUT_COUNT = 3;
  static constexpr size_t T1_CONFIGURABLE_DIGITAL_INPUT_BIT = 21;
  static constexpr size_t T1_CONFIGURABLE_DIGITAL_INPUT_COUNT = 2;
  static constexpr size_t T1_CONNECTED_BIT = 23;
  static constexpr size_t DIGITAL_INPUT_COUNT = 24;

  std::bitset<DIGITAL_OUTPUT_COUNT> actual_dig_out_bits_;
  std::bitset<DIGITAL_INPUT_COUNT> actual_dig_in_bits_;
  std::array<double, 2> standard_analog_input_;
  std::array<double, 2> standard_analog_output_;
  std::bitset<4> analog_io_types_;
  uint32_t tool_mode_;
  std::bitset<2> tool_analog_input_types_;
  std::array<double, 2> tool_analog_input_;
  int32_t tool_output_voltage_;
  double tool_output_current_;
  double tool_temperature_;
  // Connector T2. tool_t2_supported_ is the version and flange check and gates commands.
  // tool_t2_telemetry_ is whether the negotiated RTDE recipe still contains the T2 fields.
  bool tool_t2_supported_{ false };
  bool tool_t2_telemetry_{ false };
  int32_t tool_output_voltage_2_{ 0 };
  double tool_output_current_2_{ std::numeric_limits<double>::quiet_NaN() };
  double speed_scaling_;
  double target_speed_fraction_;
  double speed_scaling_combined_;
  int32_t robot_mode_;
  int32_t safety_mode_;
  std::bitset<4> robot_status_bits_;
  std::bitset<11> safety_status_bits_;

  // asynchronous commands
  std::array<double, DIGITAL_OUTPUT_COUNT> standard_dig_out_bits_cmd_;
  std::array<double, 2> standard_analog_output_cmd_;
  double analog_output_domain_cmd_;
  double tool_voltage_cmd_;
  double tool_voltage_t2_cmd_{ NO_NEW_CMD_ };
  // tool_voltage_t2 requested without tool communication. Applied by checkAsyncIO when the control
  // program connects, through its own state rather than tool_voltage_t2_cmd_ / io_async_success_.
  // Unset when the value is written into the control script instead, or when the parameter is empty.
  std::optional<int> startup_tool_voltage_t2_;
  // checkAsyncIO clears these while robot_program_running_ is false, and sets sent once the
  // configured voltage has been applied to the current connection.
  bool startup_tool_voltage_t2_sent_{ false };
  bool startup_tool_voltage_t2_error_reported_{ false };
  double io_async_success_;
  double target_speed_fraction_cmd_;
  double scaling_async_success_;
  double resend_robot_program_cmd_;
  double resend_robot_program_async_success_;
  double zero_ftsensor_cmd_;
  double zero_ftsensor_async_success_;
  double hand_back_control_cmd_;
  double hand_back_control_async_success_;
  bool first_pass_;
  bool initialized_;
  double system_interface_initialized_;
  std::atomic_bool async_thread_shutdown_;
  urcl::VersionInformation version_info_;
  double get_robot_software_version_major_;
  double get_robot_software_version_minor_;
  double get_robot_software_version_bugfix_;
  double get_robot_software_version_build_;

  // Tool contact controller interface values
  double tool_contact_set_state_;
  double tool_contact_state_;
  double tool_contact_result_;
  bool tool_contact_controller_running_;

  // Freedrive mode controller interface values
  bool freedrive_activated_;
  bool freedrive_mode_controller_running_;
  double freedrive_mode_async_success_;
  double freedrive_mode_enable_;
  double freedrive_mode_abort_;

  // Passthrough trajectory controller interface values
  double passthrough_trajectory_transfer_state_;
  double passthrough_trajectory_abort_;
  double passthrough_trajectory_size_;
  bool passthrough_trajectory_controller_running_;
  urcl::vector6d_t passthrough_trajectory_positions_;
  urcl::vector6d_t passthrough_trajectory_velocities_;
  urcl::vector6d_t passthrough_trajectory_accelerations_;
  double passthrough_trajectory_time_from_start_;

  bool twist_controller_running_;

  // payload stuff
  urcl::vector3d_t payload_center_of_gravity_;
  urcl::vector6d_t payload_inertia_;
  double payload_mass_;
  double payload_transition_time_;
  double payload_async_success_;
  double rtde_payload_mass_ = 0.0;
  urcl::vector3d_t rtde_payload_cog_{ 0.0, 0.0, 0.0 };
  urcl::vector6d_t rtde_payload_inertia_{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

  // Friction model parameters
  urcl::vector6d_t friction_model_viscous_;
  urcl::vector6d_t friction_model_coulomb_;
  double friction_model_async_success_;

  // force mode parameters
  urcl::vector6d_t force_mode_task_frame_;
  urcl::vector6d_t force_mode_selection_vector_;
  urcl::vector6uint32_t force_mode_selection_vector_copy_;
  urcl::vector6d_t force_mode_wrench_;
  urcl::vector6d_t force_mode_limits_;
  double force_mode_type_;
  double force_mode_async_success_;
  double force_mode_disable_cmd_;
  double force_mode_damping_;
  double force_mode_gain_scaling_;

  // Gravity stuff
  urcl::vector3d_t gravity_vector_;
  double gravity_async_success_;

  //*************** Motion primitives stuff ***************
  std::shared_ptr<urcl::InstructionExecutor> instruction_executor_;

  // Async thread handling
  std::shared_ptr<std::thread> async_moprim_cmd_thread_;
  std::atomic_bool async_moprim_thread_shutdown_;
  realtime_tools::LockFreeSPSCQueue<std::array<double, 25>, 1024> moprim_cmd_queue_;
  std::array<double, 25> current_moprim_command_;

  // Status for communication with controller
  bool motion_primitives_forward_controller_running_;
  using MoprimExecutionState = motion_primitives_controllers::ExecutionState;
  std::atomic<MoprimExecutionState> current_moprim_execution_status_;
  std::atomic_bool ready_for_new_moprim_;

  // Command and state interfaces for the motion primitives
  // 25 Commands: motion_type + 6 joints + 2*7 positions (goal and via) + blend_radius + velocity + acceleration +
  // move_time
  std::array<double, 25> hw_moprim_commands_;
  // 2 States: execution_status, ready_for_new_primitive
  std::array<double, 2> hw_moprim_states_;

  // flag to put all following primitives into a motion sequence instead of sending single primitives
  std::atomic_bool build_moprim_sequence_{ false };
  std::vector<std::shared_ptr<urcl::control::MotionPrimitive>> moprim_sequence_;

  void handleMoprimCommands();
  void resetMoprimCmdInterfaces();
  void asyncMoprimCmdThread();
  void processMoprimMotionCmd(const std::array<double, 25>& command);
  bool getMoprimTimeOrVelAndAcc(const std::array<double, 25>& command, double& velocity, double& acceleration,
                                double& move_time);
  bool getMoprimVelAndAcc(const std::array<double, 25>& command, double& velocity, double& acceleration,
                          double& move_time);
  void quaternionToRotVec(double qx, double qy, double qz, double qw, double& rx, double& ry, double& rz);

  const std::string HW_IF_MOTION_PRIMITIVES = "motion_primitive";
  //*************** End Motion primitives stuff ***************

  // copy of non double values
  std::array<double, DIGITAL_OUTPUT_COUNT> actual_dig_out_bits_copy_;
  std::array<double, DIGITAL_INPUT_COUNT> actual_dig_in_bits_copy_;
  std::array<double, 4> analog_io_types_copy_;
  double tool_mode_copy_;
  std::array<double, 2> tool_analog_input_types_copy_;
  double tool_output_voltage_copy_;
  double tool_flange_type_{ static_cast<double>(urcl::ToolFlangeType::UNKNOWN) };
  double tool_output_voltage_2_copy_{ std::numeric_limits<double>::quiet_NaN() };
  double robot_mode_copy_;
  double safety_mode_copy_;
  std::array<double, 4> robot_status_bits_copy_;
  std::array<double, 11> safety_status_bits_copy_;

  std::atomic<bool> robot_program_running_;
  std::atomic<bool> stop_requested_;
  bool non_blocking_read_;
  double robot_program_running_copy_;

  /* Vectors used to store the trajectory received from the passthrough trajectory controller. The whole trajectory is
   * received before it is sent to the robot. */
  std::vector<std::array<double, 6>> trajectory_joint_positions_;
  std::vector<std::array<double, 6>> trajectory_joint_velocities_;
  std::vector<std::array<double, 6>> trajectory_joint_accelerations_;
  std::vector<double> trajectory_times_;
  // Progress of check_passthrough_trajectory_controller()
  double last_point_time_ = 0.0;
  size_t point_index_received_ = 0;
  size_t point_index_sent_ = 0;
  bool trajectory_started_ = false;
  // Number of write cycles since a cancel was sent that the robot has not answered, yet. 0 if there is none.
  size_t passthrough_cancel_cycles_ = 0;
  // Latest result from trajectory_done_callback(), applied in write()
  static constexpr int NO_TRAJECTORY_RESULT = -1;
  std::atomic<int> trajectory_result_{ NO_TRAJECTORY_RESULT };

  PausingState pausing_state_;
  double pausing_ramp_up_increment_;

  // resources switching aux vars
  std::vector<std::vector<uint32_t>> stop_modes_;
  std::vector<std::set<std::string>> start_modes_;
  bool position_controller_running_;
  bool velocity_controller_running_;
  bool torque_controller_running_;
  bool force_mode_controller_running_ = false;

  std::shared_ptr<urcl::UrDriver> ur_driver_;  // changed to shared_ptr for instruction_executer
  std::shared_ptr<std::thread> async_thread_;

  std::atomic_bool rtde_comm_has_been_started_ = false;

  urcl::RobotReceiveTimeout receive_timeout_ = urcl::RobotReceiveTimeout::millisec(20);

  const std::string PASSTHROUGH_GPIO = "trajectory_passthrough";
  const std::string FORCE_MODE_GPIO = "force_mode";
  const std::string FREEDRIVE_MODE_GPIO = "freedrive_mode";
  const std::string TOOL_CONTACT_GPIO = "tool_contact";
  const std::string TWIST_GPIO = "twist";

  std::unordered_map<std::string, std::unordered_map<std::string, bool>> mode_compatibility_;

  std::unique_ptr<urcl::rtde_interface::DataPackage> data_package_buffer_;
  std::function<bool()> get_data_package;

  bool use_currents_as_efforts_ = false;

  FtSensorSource ft_sensor_source_ = FtSensorSource::INTERNAL;

  urcl::ControlBoxType control_box_type_ = urcl::ControlBoxType::UNKNOWN;
};
}  // namespace ur_robot_driver

#endif  // UR_ROBOT_DRIVER__HARDWARE_INTERFACE_HPP_
