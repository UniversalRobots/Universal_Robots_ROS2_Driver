#!/usr/bin/env python
# Copyright 2026, Universal Robots A/S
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

"""Check that ur_control.launch.py works when it is launched inside a ROS namespace."""

import os
import sys
import time
import unittest

import pytest
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch_ros.actions import PushRosNamespace
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.append(os.path.dirname(__file__))
from test_common import (  # noqa: E402
    ROBOT_JOINTS,
    TIMEOUT_EXECUTE_TRAJECTORY,
    ActionInterface,
    _ServiceInterface,
    generate_mock_hardware_test_description,
)

TIMEOUT_WAIT_CONTROLLERS = 60


class NamespacedControllerManagerInterface(
    _ServiceInterface,
    namespace="/arm/controller_manager",
    initial_services={
        "get_parameters": GetParameters,
        "list_controllers": ListControllers,
    },
):
    pass


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription(
        [PushRosNamespace("arm"), *generate_mock_hardware_test_description().entities]
    )


class NamespacedMockHWTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("namespaced_mock_hardware_test")
        cls.controller_manager = NamespacedControllerManagerInterface(cls.node)
        cls.wait_for_controllers()

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def wait_for_controllers(cls):
        """Wait until both spawners are done."""
        deadline = time.monotonic() + TIMEOUT_WAIT_CONTROLLERS
        while time.monotonic() < deadline:
            controllers = cls.controller_manager.list_controllers().controller
            states = {c.name: c.state for c in controllers}
            if (
                states.get("joint_trajectory_controller") == "active"
                and states.get("twist_controller") == "inactive"
            ):
                return
            time.sleep(1)
        raise RuntimeError(f"Controllers did not come up in the namespace: {states}")

    def test_update_rate_is_applied(self):
        result = self.controller_manager.get_parameters(names=["update_rate"])
        self.assertEqual(result.values[0].integer_value, 500)

    def test_trajectory_until_node_uses_namespaced_controller(self):
        clients = self.node.get_client_names_and_types_by_node("trajectory_until_node", "/arm")
        self.assertIn(
            "/arm/joint_trajectory_controller/follow_joint_trajectory/_action/send_goal",
            [name for name, _ in clients],
        )

    def test_trajectory(self):
        follow_joint_trajectory = ActionInterface(
            self.node,
            "/arm/joint_trajectory_controller/follow_joint_trajectory",
            FollowJointTrajectory,
        )
        goal_handle = follow_joint_trajectory.send_goal(
            trajectory=JointTrajectory(
                joint_names=ROBOT_JOINTS,
                points=[
                    JointTrajectoryPoint(
                        positions=[0.0] * len(ROBOT_JOINTS), time_from_start=Duration(sec=2)
                    )
                ],
            )
        )
        self.assertTrue(goal_handle.accepted)
        result = follow_joint_trajectory.get_result(goal_handle, TIMEOUT_EXECUTE_TRAJECTORY)
        self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)
