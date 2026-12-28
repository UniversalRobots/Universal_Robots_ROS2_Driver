cmake_minimum_required(VERSION 3.28.3)
project(ur_robot_driver)

# Default to off as this only works in environments where a new docker container can be started with the appropriate networking, which
# might not be possible e.g. inside the buildfarm
option(
  UR_ROBOT_DRIVER_BUILD_INTEGRATION_TESTS
  "Build integration tests using the start_ursim script"
  OFF
)

# This test spins up a fresh URSim container for every supported robot model
# (and one model-mismatch case), which takes a long time. It is therefore kept
# behind its own flag so a normal integration-test run is not slowed down by it.
option(
  UR_ROBOT_DRIVER_RUN_ROBOT_MODELS_TEST
  "Run the integration test that runs the driver against URSim for every supported robot model"
  OFF
)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall)
  add_compile_options(-Wextra)
  add_compile_options(-Wno-unused-parameter)
endif()
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  message("${PROJECT_NAME}: You did not request a specific build type: selecting 'RelWithDebInfo'.")
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(controller_manager REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ur_client_library REQUIRED)
find_package(ur_dashboard_msgs REQUIRED)
find_package(ur_msgs REQUIRED)
find_package(motion_primitives_controllers REQUIRED)
find_package(control_msgs REQUIRED)

include_directories(include)

add_library(ur_robot_driver_plugin
  SHARED
  src/dashboard_client_ros.cpp
  src/hardware_interface.cpp
  src/mode_compatibility.cpp
  src/urcl_log_handler.cpp
)
target_link_libraries(ur_robot_driver_plugin PUBLIC
  ${controller_manager_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${ur_dashboard_msgs_TARGETS}
  ${ur_msgs_TARGETS}
  ${control_msgs_TARGETS}
  controller_manager::controller_manager
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ur_client_library::urcl
)
# NOTE: only headers (enums) are used from motion_primitives_controllers. Linking
# against its shared library causes it to be eagerly loaded as a DT_NEEDED
# dependency of this plugin, which breaks class_loader's registration of the
# MotionPrimitivesForwardController controller (results in
# "MultiLibraryClassLoader: no factory exists for it" at runtime).
target_include_directories(
  ur_robot_driver_plugin
  PRIVATE
  include
  ${motion_primitives_controllers_INCLUDE_DIRS}
)
pluginlib_export_plugin_description_file(hardware_interface hardware_interface_plugin.xml)

add_library(ur_robot_driver_log_handler
  SHARED
  src/urcl_log_handler.cpp
)
target_include_directories(ur_robot_driver_log_handler
  PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(ur_robot_driver_log_handler PUBLIC
  rclcpp::rclcpp
  ur_client_library::urcl
)

#
# dashboard_client
#
add_executable(dashboard_client
  src/dashboard_client_ros.cpp
  src/dashboard_client_node.cpp
  src/urcl_log_handler.cpp
)
target_link_libraries(dashboard_client PRIVATE
  ${std_srvs_TARGETS}
  ${ur_dashboard_msgs_TARGETS}
  rclcpp::rclcpp
  ur_client_library::urcl
)

#
# controller_stopper_node
#
add_executable(controller_stopper_node
  src/controller_stopper.cpp
  src/controller_stopper_node.cpp
)
target_link_libraries(controller_stopper_node PRIVATE
  ${std_msgs_TARGETS}
  ${controller_manager_msgs_TARGETS}
  rclcpp::rclcpp
  ur_client_library::urcl
)

#
# robot_state_helper
#
add_library(robot_state_helper_lib SHARED
  src/robot_state_helper.cpp
  src/urcl_log_handler.cpp
)
target_include_directories(robot_state_helper_lib PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(robot_state_helper_lib PUBLIC
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${ur_dashboard_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ur_client_library::urcl
)
add_executable(robot_state_helper
  src/robot_state_helper_node.cpp
)
target_link_libraries(robot_state_helper
  robot_state_helper_lib
)

add_executable(urscript_interface
  src/urscript_interface.cpp
  src/urcl_log_handler.cpp
)
target_link_libraries(urscript_interface PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${std_msgs_TARGETS}
  ${ur_msgs_TARGETS}
  rclcpp::rclcpp
  ur_client_library::urcl
)

#
# trajectory_until_node
#
add_executable(trajectory_until_node
  src/trajectory_until_node.cpp
)
target_link_libraries(trajectory_until_node PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  rclcpp_action::rclcpp_action
  ${ur_msgs_TARGETS}
)

install(
  TARGETS
    dashboard_client
    controller_stopper_node
    urscript_interface
    robot_state_helper
    trajectory_until_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS robot_state_helper_lib
  EXPORT export_${PROJECT_NAME}
  DESTINATION lib
)

# INSTALL
install(
  TARGETS
    ur_robot_driver_log_handler
    ur_robot_driver_plugin
  EXPORT export_${PROJECT_NAME}
  DESTINATION lib
)
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

## EXPORTS
ament_export_include_directories(
  include
)
ament_export_libraries(
  ur_robot_driver_log_handler
  ur_robot_driver_plugin
)
# Export modern CMake targets
ament_export_targets(export_${PROJECT_NAME})

install(DIRECTORY resources
  DESTINATION share/${PROJECT_NAME}
  REGEX "/ursim/" EXCLUDE
)


ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  controller_manager
  controller_manager_msgs
  geometry_msgs
  std_msgs
  std_srvs
  tf2_geometry_msgs
  ur_client_library
  ur_dashboard_msgs
  ur_msgs
)

# Install Python execs
ament_python_install_package(${PROJECT_NAME})

# Install executables
install(PROGRAMS
  scripts/tool_communication.py
  scripts/wait_for_robot_description
  scripts/example_move.py
  scripts/start_ursim.sh
  examples/examples.py
  examples/force_mode.py
  examples/send_dummy_motion_primitives_ur10e.py
  examples/move_until_example.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/wait_dashboard_server.sh
  DESTINATION bin
)

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ur_controllers REQUIRED)
  find_package(ur_description REQUIRED)
  find_package(ur_msgs REQUIRED)
  find_package(launch_testing_ament_cmake)

  ament_add_gmock(test_mode_compatibility_symmetry
    test/test_mode_compatibility_symmetry.cpp
  )
  target_link_libraries(test_mode_compatibility_symmetry
    ur_robot_driver_plugin
  )

  ament_add_gmock(test_tool_contact_request
    test/test_tool_contact_request.cpp
  )
  target_include_directories(test_tool_contact_request PRIVATE include)

  ament_add_gmock(test_hardware_interface_exports
    test/test_hardware_interface_exports.cpp
  )
  target_link_libraries(test_hardware_interface_exports
    ur_robot_driver_plugin
    hardware_interface::hardware_interface
  )
  target_include_directories(test_hardware_interface_exports PRIVATE
    include
    ${motion_primitives_controllers_INCLUDE_DIRS}
  )

  ament_add_gmock(test_tool_voltage_t2_startup
    test/test_tool_voltage_t2_startup.cpp
  )
  target_link_libraries(test_tool_voltage_t2_startup
    ur_robot_driver_plugin
  )
  target_include_directories(test_tool_voltage_t2_startup PRIVATE
    include
    ${motion_primitives_controllers_INCLUDE_DIRS}
  )

  ament_add_gmock(test_motion_primitive_handover
    test/test_motion_primitive_handover.cpp
  )
  target_link_libraries(test_motion_primitive_handover
    ur_robot_driver_plugin
  )
  target_include_directories(test_motion_primitive_handover PRIVATE
    include
    ${motion_primitives_controllers_INCLUDE_DIRS}
  )

  ament_add_gmock(test_passthrough_trajectory_cancel
    test/test_passthrough_trajectory_cancel.cpp
  )
  target_link_libraries(test_passthrough_trajectory_cancel
    ur_robot_driver_plugin
  )
  target_include_directories(test_passthrough_trajectory_cancel PRIVATE
    include
    ${motion_primitives_controllers_INCLUDE_DIRS}
  )

  ament_add_gmock(test_robot_state_helper
    test/test_robot_state_helper.cpp
  )
  target_link_libraries(test_robot_state_helper
    robot_state_helper_lib
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    ${std_srvs_TARGETS}
  )

  add_launch_test(test/test_mock_hardware.py
    TIMEOUT
      800
  )

  add_launch_test(test/urscript_interface_interruptible_startup.py
    TIMEOUT
      30
  )

  add_launch_test(test/dashboard_client_interruptible_startup.py
    TIMEOUT
      30
  )

  if(${UR_ROBOT_DRIVER_BUILD_INTEGRATION_TESTS})
    # Labelled "ursim" so they can be explicitly
    # - skipped  using `ctest -LE ursim`
    # - executed using `ctest -L ursim`
    # Tests that need CB3 / PolyScope 5 dashboard features (power cycle via
    # start_robot / reset_ursim_state) also carry "dashboard_g5" so PolyScope X
    # CI can exclude them with `ctest -L ursim -LE dashboard_g5`.
    add_launch_test(test/launch_args.py
      TIMEOUT
        260
      LABELS
        ursim
    )
    add_launch_test(test/integration_test_component_lifecycle.py
      TIMEOUT
        180
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/dashboard_client.py
      TIMEOUT
        180
      LABELS
        ursim
    )
    add_launch_test(test/example_move.py
      TIMEOUT
        180
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_scaled_joint_controller.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_controller_switch.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_force_mode.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_friction_model.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/urscript_interface.py
      TIMEOUT
        500
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_config_controller.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_passthrough_controller.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_io_controller.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_joint_efforts.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_hand_back_control.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_tool_contact.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_twist_controller.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )
    add_launch_test(test/integration_test_trajectory_until.py
      TIMEOUT
        800
      LABELS
        ursim
        dashboard_g5
    )

    if(${UR_ROBOT_DRIVER_RUN_ROBOT_MODELS_TEST})
      add_launch_test(test/integration_test_robot_models.py
        TIMEOUT
          2700
      )
    endif()
  endif()
endif()
