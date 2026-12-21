# Copyright 2023, FZI Forschungszentrum Informatik
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
import logging
import os
import time

import rclpy
from controller_manager_msgs.srv import (
    ListControllers,
    SwitchController,
    LoadController,
    UnloadController,
    SetHardwareComponentState,
    ListHardwareComponents,
)
from launch import LaunchDescription
from launch.action import Action
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
from launch_testing.actions import ReadyToTest
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from ur_dashboard_msgs.msg import RobotMode
from ur_dashboard_msgs.srv import (
    DownloadProgram,
    DownloadSupportFile,
    GetLoadedProgram,
    GetProgramState,
    GetPrograms,
    GetRobotMode,
    IsInRemoteControl,
    IsProgramRunning,
    Load,
    UploadProgram,
    GenerateSupportFile,
    GenerateFlightReport,
    GetUserRole,
    GetSerialNumber,
    GetPolyScopeVersion,
    GetRobotModel,
    GetOperationalMode,
    GetSafetyStatus,
    SetOperationalMode,
    SetUserRole,
    AddToLog,
    Popup,
)
from ur_msgs.srv import (
    SetIO,
    SetPayload,
    GetRobotSoftwareVersion,
    SetForceMode,
    SetFrictionModelParameters,
)
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

TIMEOUT_WAIT_SERVICE = 10
# Booting URSim (and possibly pulling the image) plus starting the dashboard client can take
# several minutes. This must outlast wait_robot_booted's default 180s timeout on humble, where
# ReadyToTest cannot be delayed via ready_to_test_action_timeout.
TIMEOUT_WAIT_SERVICE_INITIAL = 240
TIMEOUT_WAIT_ACTION = 10
TIMEOUT_EXECUTE_TRAJECTORY = 30

ROBOT_JOINTS = [
    "elbow_joint",
    "shoulder_lift_joint",
    "shoulder_pan_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

DEFAULT_ROBOT_IP = "192.168.56.101"

# PolyScope family identifiers used by dashboard tests.
CB3 = "cb3"
POLYSCOPE_5 = "polyscope5"
POLYSCOPE_X = "polyscopex"


def _robot_ip():
    return os.environ.get("UR_CI_ROBOT_IP", DEFAULT_ROBOT_IP)


def _ci_ur_type(default="ur5e"):
    return os.environ.get("UR_CI_UR_TYPE", default)


def _wait_for_service(node, srv_name, srv_type, timeout):
    client = node.create_client(srv_type, srv_name)

    logging.info("Waiting for service '%s' with timeout %fs...", srv_name, timeout)
    if client.wait_for_service(timeout) is False:
        raise Exception(f"Could not reach service '{srv_name}' within timeout of {timeout}")
    logging.info("  Successfully connected to service '%s'", srv_name)

    return client


def _wait_for_action(node, action_name, action_type, timeout):
    client = ActionClient(node, action_type, action_name)

    logging.info("Waiting for action server '%s' with timeout %fs...", action_name, timeout)
    if client.wait_for_server(timeout) is False:
        raise Exception(
            f"Could not reach action server '{action_name}' within timeout of {timeout}"
        )

    logging.info("  Successfully connected to action server '%s'", action_name)
    return client


def _call_service(node, client, request):
    logging.info("Calling service client '%s' with request '%s'", client.srv_name, request)
    future = client.call_async(request)

    rclpy.spin_until_future_complete(node, future)

    if future.result() is not None:
        response_str = str(future.result())
        if type(future.result()).__name__ == "ListControllers_Response":
            controllers_str_list = [f"{c.name}: {c.state}" for c in future.result().controller]
            response_str = f"controllers: [{', '.join(controllers_str_list)}]"
        logging.info("  Received result: %s", response_str)
        return future.result()

    raise Exception(f"Error while calling service '{client.srv_name}': {future.exception()}")


class _ServiceInterface:
    def __init__(
        self, node, initial_timeout=TIMEOUT_WAIT_SERVICE_INITIAL, timeout=TIMEOUT_WAIT_SERVICE
    ):
        self.__node = node

        self.__service_clients = {
            srv_name: (
                _wait_for_service(self.__node, srv_name, srv_type, initial_timeout),
                srv_type,
            )
            for srv_name, srv_type in self.__initial_services.items()
        }
        self.__service_clients.update(
            {
                srv_name: (_wait_for_service(self.__node, srv_name, srv_type, timeout), srv_type)
                for srv_name, srv_type in self.__services.items()
            }
        )

    def __init_subclass__(mcs, namespace="", initial_services={}, services={}, **kwargs):
        super().__init_subclass__(**kwargs)

        mcs.__initial_services = {
            namespace + "/" + srv_name: srv_type for srv_name, srv_type in initial_services.items()
        }
        mcs.__services = {
            namespace + "/" + srv_name: srv_type for srv_name, srv_type in services.items()
        }

        for srv_name, srv_type in list(initial_services.items()) + list(services.items()):
            full_srv_name = namespace + "/" + srv_name

            setattr(
                mcs,
                srv_name,
                lambda s, full_srv_name=full_srv_name, *args, **kwargs: _call_service(
                    s.__node,
                    s.__service_clients[full_srv_name][0],
                    s.__service_clients[full_srv_name][1].Request(*args, **kwargs),
                ),
            )


class ActionInterface:
    def __init__(self, node, action_name, action_type, timeout=TIMEOUT_WAIT_ACTION):
        self.__node = node

        self.__action_name = action_name
        self.__action_type = action_type
        self.__action_client = _wait_for_action(node, action_name, action_type, timeout)

    def send_goal(self, *args, **kwargs):
        goal = self.__action_type.Goal(*args, **kwargs)

        logging.info("Sending goal to action server '%s': %s", self.__action_name, goal)
        future = self.__action_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self.__node, future)

        if future.result() is not None:
            logging.info("  Received result: %s", future.result())
            return future.result()
        pass

    def get_result(self, goal_handle, timeout):
        future_res = goal_handle.get_result_async()

        logging.info(
            "Waiting for action result from '%s' with timeout %fs", self.__action_name, timeout
        )
        rclpy.spin_until_future_complete(self.__node, future_res, timeout_sec=timeout)

        if future_res.result() is not None:
            logging.info("  Received result: %s", future_res.result().result)
            return future_res.result().result
        else:
            raise Exception(
                f"Exception while calling action '{self.__action_name}': {future_res.exception()}"
            )

    def cancel_goal(self, goal_handle, timeout=2):
        future_res = goal_handle.cancel_goal_async()
        logging.info("Canceling goal from '%s' with timeout %fs", self.__action_name, timeout)
        rclpy.spin_until_future_complete(self.__node, future_res, timeout_sec=timeout)
        if future_res.result() is not None:
            logging.info("  Received result: %s", future_res.result())
            return future_res.result()
        else:
            raise Exception(
                f"Exception while calling action '{self.__action_name}': {future_res.exception()}"
            )


def connect_dashboard_client(node, timeout=TIMEOUT_WAIT_SERVICE_INITIAL):
    """Call ~/connect until it succeeds. Used when the dashboard client is launched with autoconnect disabled."""
    connect_client = _wait_for_service(node, "/dashboard_client/connect", Trigger, timeout)
    end_time = time.time() + timeout
    last_result = None
    while time.time() < end_time:
        last_result = _call_service(node, connect_client, Trigger.Request())
        if last_result.success:
            return last_result
        time.sleep(1.0)
    raise Exception(
        "Failed to connect to dashboard client with autoconnect disabled"
        + (f": {last_result.message}" if last_result is not None else "")
    )


class DashboardInterface(
    _ServiceInterface,
    namespace="/dashboard_client",
    initial_services={
        "power_on": Trigger,
    },
    services={
        "power_off": Trigger,
        "brake_release": Trigger,
        "unlock_protective_stop": Trigger,
        "restart_safety": Trigger,
        "get_robot_mode": GetRobotMode,
        "load_installation": Load,
        "load_program": Load,
        "close_popup": Trigger,
        "close_safety_popup": Trigger,
        "get_loaded_program": GetLoadedProgram,
        "program_state": GetProgramState,
        "program_running": IsProgramRunning,
        "play": Trigger,
        "stop": Trigger,
        "is_in_remote_control": IsInRemoteControl,
        "get_programs": GetPrograms,
        "upload_program": UploadProgram,
        "update_program": UploadProgram,
        "download_program": DownloadProgram,
        "download_support_file": DownloadSupportFile,
        "clear_operational_mode": Trigger,
        "generate_flight_report": GenerateFlightReport,
        "generate_support_file": GenerateSupportFile,
        "get_operational_mode": GetOperationalMode,
        "get_polyscope_version": GetPolyScopeVersion,
        "get_robot_model": GetRobotModel,
        "get_safety_status": GetSafetyStatus,
        "get_serial_number": GetSerialNumber,
        "get_user_role": GetUserRole,
        "set_operational_mode": SetOperationalMode,
        "set_user_role": SetUserRole,
        "add_to_log": AddToLog,
        "popup": Popup,
        "shutdown": Trigger,
    },
):
    def start_robot(self):
        # close_popup / close_safety_popup are not implemented on PolyScope X.
        self._try_call(self.close_popup)
        self._try_call(self.close_safety_popup)
        self._check_call(self.stop())
        self._check_call(self.power_off())
        self._check_call(self.power_on())
        self._check_call(self.brake_release())
        self._check_call(self.unlock_protective_stop())

        time.sleep(1)

        robot_mode = self.get_robot_mode()
        start_time = time.time()
        while time.time() - start_time < TIMEOUT_WAIT_SERVICE:
            self._check_call(robot_mode)
            if robot_mode.robot_mode.mode == RobotMode.RUNNING:
                self._check_call(self.stop())
                return
            time.sleep(0.1)
        raise Exception(
            f"Incorrect robot mode: Expected {RobotMode.RUNNING}, got {robot_mode.robot_mode.mode}"
        )

    def _check_call(self, result):
        if not result.success:
            raise Exception("Service call not successful")

    def _try_call(self, action):
        """Call a dashboard action, ignoring failure (e.g. unsupported on PolyScope X)."""
        try:
            result = action()
            if not getattr(result, "success", True):
                logging.info(
                    "Optional dashboard call was not successful; continuing",
                )
                return False
            return True
        except Exception as exc:
            logging.info(
                "Optional dashboard call failed (%s); continuing",
                exc,
            )
            return False

    def detect_polyscope_family(self):
        """
        Detect CB3 / PolyScope 5 / PolyScope X via the dashboard.

        ``get_polyscope_version`` is supported on CB3, PolyScope 5, and PolyScope X >= 10.14.
        Older PolyScope X builds fail the call, which we also treat as PolyScope X.
        """
        resp = self.get_polyscope_version()
        if not resp.success:
            return POLYSCOPE_X
        if resp.version.major == 3:
            return CB3
        if resp.version.major == 5:
            return POLYSCOPE_5
        if resp.version.major >= 10:
            return POLYSCOPE_X
        logging.warning(
            "Unexpected PolyScope major version %s; treating as PolyScope 5",
            resp.version.major,
        )
        return POLYSCOPE_5


def reset_ursim_state(node=None):
    """
    Return the robot/URSim to a clean idle state between tests.

    ``close_popup`` / ``close_safety_popup`` are best-effort (unsupported on PolyScope X).

    :return: True if the reset succeeded, False otherwise.
    """
    if node is None:
        return False
    try:
        dashboard = DashboardInterface(node)
        dashboard._try_call(dashboard.close_popup)
        dashboard._try_call(dashboard.close_safety_popup)
        for action in (
            dashboard.stop,
            dashboard.power_off,
        ):
            try:
                result = action()
                if not getattr(result, "success", True):
                    logging.error("reset_ursim_state: Service call was not successful")
                    return False
            except Exception as exc:
                logging.error("reset_ursim_state: Service call failed: %s", exc)
                return False
    except Exception as exc:
        logging.error("reset_ursim_state via ROS dashboard failed: %s", exc)
        return False
    return True


class ControllerManagerInterface(
    _ServiceInterface,
    namespace="/controller_manager",
    initial_services={
        "switch_controller": SwitchController,
        "load_controller": LoadController,
        "unload_controller": UnloadController,
    },
    services={
        "list_controllers": ListControllers,
        "set_hardware_component_state": SetHardwareComponentState,
        "list_hardware_components": ListHardwareComponents,
    },
):
    def wait_for_controller(self, controller_name, target_state=None, timeout=TIMEOUT_WAIT_SERVICE):
        start_time = time.time()
        while time.time() - start_time < timeout:
            controllers = self.list_controllers().controller
            for controller in controllers:
                if controller.name == controller_name:
                    if (target_state is None) or (controller.state == target_state):
                        return
            time.sleep(1)
        raise Exception(
            "Controller '%s' not found or not in state '%s' within %fs"
            % (controller_name, target_state, timeout)
        )


class IoStatusInterface(
    _ServiceInterface,
    namespace="/io_and_status_controller",
    initial_services={"set_io": SetIO},
    services={
        "resend_robot_program": Trigger,
        "set_payload": SetPayload,
        "hand_back_control": Trigger,
    },
):
    pass


class ConfigurationInterface(
    _ServiceInterface,
    namespace="/ur_configuration_controller",
    initial_services={"get_robot_software_version": GetRobotSoftwareVersion},
    services={},
):
    pass


class ForceModeInterface(
    _ServiceInterface,
    namespace="/force_mode_controller",
    initial_services={},
    services={"start_force_mode": SetForceMode, "stop_force_mode": Trigger},
):
    pass


class FrictionModelInterface(
    _ServiceInterface,
    namespace="/friction_model_controller",
    initial_services={},
    services={"set_friction_model_parameters": SetFrictionModelParameters},
):
    pass


def sjtc_trajectory_test(tester, tf_prefix):
    """Test robot movement."""
    tester.assertTrue(
        tester._controller_manager_interface.switch_controller(
            strictness=SwitchController.Request.BEST_EFFORT,
            deactivate_controllers=["passthrough_trajectory_controller"],
            activate_controllers=["scaled_joint_trajectory_controller"],
        ).ok
    )
    # Construct test trajectory
    test_trajectory = [
        (Duration(sec=6, nanosec=0), [0.0 for j in ROBOT_JOINTS]),
        (Duration(sec=9, nanosec=0), [-0.5 for j in ROBOT_JOINTS]),
        (Duration(sec=12, nanosec=0), [-1.0 for j in ROBOT_JOINTS]),
    ]

    trajectory = JointTrajectory(
        joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
        points=[
            JointTrajectoryPoint(positions=test_pos, time_from_start=test_time)
            for (test_time, test_pos) in test_trajectory
        ],
    )

    # Sending trajectory goal
    logging.info("Sending simple goal")
    goal_handle = tester._scaled_follow_joint_trajectory.send_goal(trajectory=trajectory)
    tester.assertTrue(goal_handle.accepted)

    # Verify execution
    result = tester._scaled_follow_joint_trajectory.get_result(
        goal_handle, TIMEOUT_EXECUTE_TRAJECTORY
    )
    tester.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)


def sjtc_illegal_trajectory_test(tester, tf_prefix):
    """
    Test trajectory server.

    This is more of a validation test that the testing suite does the right thing
    """
    tester.assertTrue(
        tester._controller_manager_interface.switch_controller(
            strictness=SwitchController.Request.BEST_EFFORT,
            deactivate_controllers=["passthrough_trajectory_controller"],
            activate_controllers=["scaled_joint_trajectory_controller"],
        ).ok
    )
    # Construct test trajectory, the second point wrongly starts before the first
    test_trajectory = [
        (Duration(sec=6, nanosec=0), [0.0 for j in ROBOT_JOINTS]),
        (Duration(sec=3, nanosec=0), [-0.5 for j in ROBOT_JOINTS]),
    ]

    trajectory = JointTrajectory(
        joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
        points=[
            JointTrajectoryPoint(positions=test_pos, time_from_start=test_time)
            for (test_time, test_pos) in test_trajectory
        ],
    )

    # Send illegal goal
    logging.info("Sending illegal goal")
    goal_handle = tester._scaled_follow_joint_trajectory.send_goal(
        trajectory=trajectory,
    )

    # Verify the failure is correctly detected
    tester.assertFalse(goal_handle.accepted)


def _declare_launch_arguments():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e",
            description="Type/series of used UR robot.",
            choices=[
                "ur3",
                "ur5",
                "ur10",
                "ur3e",
                "ur5e",
                "ur7e",
                "ur10e",
                "ur12e",
                "ur16e",
                "ur8long",
                "ur15",
                "ur18",
                "ur20",
                "ur30",
            ],
        )
    )

    return declared_arguments


def _wait_robot_booted_action():
    """Wait until dashboard or Robot API is reachable. Not a ROS node."""
    return ExecuteProcess(
        cmd=[
            PathJoinSubstitution(
                [
                    FindPackagePrefix("ur_client_library"),
                    "lib",
                    "ur_client_library",
                    "wait_robot_booted.py",
                ]
            ),
            _robot_ip(),
            # launch_args.py's ReadyToTest timeout is sized for 180 s (URCL's default is 120 s)
            "--timeout",
            "180",
        ],
        name="wait_robot_booted",
        output="screen",
    )


class _StartWhenBooted(Action):
    """
    Run the given actions only when the readiness check exits with code 0.

    ``wait_robot_booted.py`` returns nonzero on timeout. ``OnProcessExit`` runs
    for every exit code, so a failed check must not start the driver.

    launch_testing only discovers ``ReadyToTest`` actions that are part of the
    description, so this action advertises them without executing them.
    """

    def __init__(self, *actions):
        super().__init__()
        self.__actions = list(actions)

    def get_sub_entities(self):
        return [action for action in self.__actions if isinstance(action, ReadyToTest)]

    def execute(self, context):
        returncode = context.locals.event.returncode
        if returncode != 0:
            return [
                Shutdown(
                    reason=(
                        "wait_robot_booted failed with exit code "
                        f"{returncode}; not starting the driver"
                    )
                )
            ]
        return self.__actions


def _register_driver_on_ready(wait_robot_booted, *on_ready):
    """Run ``on_ready`` (e.g. the driver and ``ReadyToTest``) once the robot has booted."""
    return RegisterEventHandler(
        OnProcessExit(target_action=wait_robot_booted, on_exit=_StartWhenBooted(*on_ready))
    )


def _ursim_action(
    ursim_version="latest",
    ur_type="ur5e",
    container_name=None,
    program_folder=None,
    urcap_folder=None,
):
    """Start URSim via ur_client_library. Used by robot-model tests in the ICI stage."""
    cmd = [
        PathJoinSubstitution(
            [
                FindPackagePrefix("ur_client_library"),
                "lib",
                "ur_client_library",
                "start_ursim.sh",
            ]
        ),
        "-m",
        ur_type,
        "-v",
        ursim_version,
    ]
    if container_name is not None:
        cmd += ["-n", container_name]
    if program_folder is not None:
        cmd += ["-p", program_folder]
    if urcap_folder is not None:
        cmd += ["-u", urcap_folder]
    return ExecuteProcess(
        cmd=cmd,
        name="start_ursim",
        output="screen",
    )


def generate_dashboard_test_description(autoconnect="true"):
    """Launch the dashboard client against an externally started robot/URSim."""
    dashboard_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_robot_driver"),
                    "launch",
                    "ur_dashboard_client.launch.py",
                ]
            )
        ),
        launch_arguments={
            "robot_ip": _robot_ip(),
            "autoconnect": autoconnect,
        }.items(),
    )
<<<<<<< HEAD
    wait_robot_booted = _wait_robot_booted_action()

    # On humble, ReadyToTest cannot be given an extended timeout via
    # launch_testing.ready_to_test_action_timeout. Start the test runner immediately and let
    # service waits (TIMEOUT_WAIT_SERVICE_INITIAL) cover robot boot; only delay the dashboard
    # client until the robot is reachable.
    starter = RegisterEventHandler(
        OnProcessExit(target_action=wait_robot_booted, on_exit=dashboard_client)
    )

    return (
        LaunchDescription(
            _declare_launch_arguments()
            + [ReadyToTest(), wait_robot_booted, starter, _ursim_action(ursim_version, ur_type)]
        ),
        {"wait_robot_booted": wait_robot_booted},
    )
=======
    return LaunchDescription(_declare_launch_arguments() + [ReadyToTest(), dashboard_client])
>>>>>>> c0ed29c (Split build and tests to reduce number of URSim startups (#1910))


def generate_mock_hardware_test_description(
    tf_prefix="",
    initial_joint_controller="scaled_joint_trajectory_controller",
    controller_spawner_timeout=TIMEOUT_WAIT_SERVICE_INITIAL,
):

    ur_type = LaunchConfiguration("ur_type")

    launch_arguments = {
        "robot_ip": "0.0.0.0",
        "ur_type": ur_type,
        "launch_rviz": "false",
        "controller_spawner_timeout": str(controller_spawner_timeout),
        "initial_joint_controller": initial_joint_controller,
        "headless_mode": "true",
        "launch_dashboard_client": "true",
        "start_joint_controller": "false",
        "use_fake_hardware": "true",
        "fake_sensor_commands": "true",
    }
    if tf_prefix:
        launch_arguments["tf_prefix"] = tf_prefix

    robot_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_control.launch.py"]
            )
        ),
        launch_arguments=launch_arguments.items(),
    )

    return LaunchDescription(_declare_launch_arguments() + [ReadyToTest(), robot_driver])


def generate_driver_test_description(
    tf_prefix="",
    initial_joint_controller="scaled_joint_trajectory_controller",
    controller_spawner_timeout=TIMEOUT_WAIT_SERVICE_INITIAL,
    headless_mode=True,
    ur_type=None,
    use_currents_as_efforts=None,
):
    """Launch the driver against an externally started robot/URSim."""
    if ur_type is None:
        ur_type = _ci_ur_type()
    if use_currents_as_efforts is None and ur_type in ("ur3", "ur5", "ur10"):
        use_currents_as_efforts = "true"

    launch_arguments = {
        "robot_ip": _robot_ip(),
        "ur_type": ur_type,
        "launch_rviz": "false",
        "controller_spawner_timeout": str(controller_spawner_timeout),
        "initial_joint_controller": initial_joint_controller,
        "headless_mode": "true" if headless_mode else "false",
        "launch_dashboard_client": "true",
        "start_joint_controller": "false",
    }
    if use_currents_as_efforts is not None:
        launch_arguments["use_currents_as_efforts"] = use_currents_as_efforts
    if tf_prefix:
        launch_arguments["tf_prefix"] = tf_prefix

    robot_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_control.launch.py"]
            )
        ),
        launch_arguments=launch_arguments.items(),
    )
    wait_robot_booted = _wait_robot_booted_action()
    driver_starter = _register_driver_on_ready(wait_robot_booted, robot_driver)

    return LaunchDescription(
        _declare_launch_arguments() + [ReadyToTest(), wait_robot_booted, driver_starter]
    )


def generate_driver_test_description_for_model(
    ur_type,
    hw_name="ur",
    ursim_version="latest",
    ursim_type=None,
    use_currents_as_efforts=None,
):
    """
    Bring up URSim and the driver for an explicit ``ur_type``.

    Unlike the other integration helpers, this starts its own URSim container so it
    can be parametrized over robot models in the industrial_ci build job.

    The optional ``ursim_type`` argument allows the URSim model to differ from the
    driver's ``ur_type`` for negative mismatch tests.
    """
    if ursim_type is None:
        ursim_type = ur_type

<<<<<<< HEAD
    script_filename = PathJoinSubstitution(
        [FindPackageShare("ur_client_library"), "resources", "external_control.urscript"]
    )
    input_recipe_filename = PathJoinSubstitution(
        [FindPackageShare("ur_robot_driver"), "resources", "rtde_input_recipe.txt"]
    )
    output_recipe_filename = PathJoinSubstitution(
        [FindPackageShare("ur_robot_driver"), "resources", "rtde_output_recipe.txt"]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([FindPackageShare("ur_description"), "urdf", "ur.urdf.xacro"]),
            " ",
            "robot_ip:=",
            "192.168.56.101",
            " ",
            "name:=",
            hw_name,
            " ",
            "script_filename:=",
            script_filename,
            " ",
            "input_recipe_filename:=",
            input_recipe_filename,
            " ",
            "output_recipe_filename:=",
            output_recipe_filename,
            " ",
            "headless_mode:=true",
            " ",
            "ur_type:=",
            ur_type,
            " ",
            "verify_robot_model:=true",
            " ",
            "use_currents_as_efforts:=",
            use_currents_as_efforts if use_currents_as_efforts is not None else "true",
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(value=robot_description_content, value_type=str)
    }
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            {"update_rate": 125},  # that fits all models
            {"hardware_components_initial_state": {"unconfigured": ["ur"]}},
        ],
        output="screen",
    )

    wait_robot_booted = _wait_robot_booted_action()
    driver_starter = RegisterEventHandler(
        OnProcessExit(target_action=wait_robot_booted, on_exit=control_node)
    )

    # Use a per-model container name so leftover containers from a previous
    # parametrization can never be confused with the current one.
=======
    launch_arguments = {
        "robot_ip": _robot_ip(),
        "ur_type": ur_type,
        "launch_rviz": "false",
        "controller_spawner_timeout": str(controller_spawner_timeout),
        "initial_joint_controller": initial_joint_controller,
        "headless_mode": "true",
        "launch_dashboard_client": "true",
        "start_joint_controller": "false",
    }
    if use_currents_as_efforts is not None:
        launch_arguments["use_currents_as_efforts"] = use_currents_as_efforts
    if tf_prefix:
        launch_arguments["tf_prefix"] = tf_prefix

    robot_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_control.launch.py"]
            )
        ),
        launch_arguments=launch_arguments.items(),
    )
    wait_robot_booted = _wait_robot_booted_action()
    # ReadyToTest only once URSim has booted, so its startup doesn't count against the test timeouts
    driver_starter = _register_driver_on_ready(wait_robot_booted, ReadyToTest(), robot_driver)

    # Per-model container name so leftover containers from a previous
    # parametrization are never confused with the current one.
>>>>>>> c0ed29c (Split build and tests to reduce number of URSim startups (#1910))
    container_name = f"ursim_{ursim_type}"

    return LaunchDescription(
        [
            ReadyToTest(),
            wait_robot_booted,
            _ursim_action(
                ursim_version=ursim_version,
                ur_type=ursim_type,
                container_name=container_name,
            ),
            driver_starter,
        ]
    )
