#!/usr/bin/env python
# Copyright 2025, Universal Robots A/S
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

import os
import sys
import time
import unittest

from math import pi
import launch_testing
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from controller_manager_msgs.srv import SwitchController
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.append(os.path.dirname(__file__))
from test_common import (  # noqa: E402
    reset_ursim_state,
    ActionInterface,
    ControllerManagerInterface,
    DashboardInterface,
    IoStatusInterface,
    generate_driver_test_description,
    ROBOT_JOINTS,
    TIMEOUT_EXECUTE_TRAJECTORY,
)


# Mock hardware does not work with passthrough controller, so dont test with it
@pytest.mark.launch_test
@launch_testing.parametrize("tf_prefix", [(""), ("my_ur_")])
def generate_test_description(tf_prefix):
    return generate_driver_test_description(tf_prefix=tf_prefix)


HOME = {
    "elbow_joint": 0.0,
    "shoulder_lift_joint": -1.5708,
    "shoulder_pan_joint": 0.0,
    "wrist_1_joint": -1.5708,
    "wrist_2_joint": 0.0,
    "wrist_3_joint": 0.0,
}
waypts = [[HOME[joint] + i * pi / 4 for joint in ROBOT_JOINTS] for i in [0, -1, 1]]
time_vec = [
    Duration(sec=4, nanosec=0),
    Duration(sec=8, nanosec=0),
    Duration(sec=12, nanosec=0),
]
TEST_TRAJECTORY = [(time_vec[i], waypts[i]) for i in range(len(waypts))]


class PassthroughControllerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Initialize the ROS context
        rclpy.init()
        cls.node = Node("passthrough_controller_test")
        assert reset_ursim_state(cls.node), "Failed to reset URSim state"
        time.sleep(1)
        cls.init_robot(cls)

    @classmethod
    def tearDownClass(cls):
        # Shutdown the ROS context
        cls.node.destroy_node()
        rclpy.shutdown()

    def init_robot(self):

        self._dashboard_interface = DashboardInterface(self.node)

        self._controller_manager_interface = ControllerManagerInterface(self.node)
        self._io_status_controller_interface = IoStatusInterface(self.node)

        self._passthrough_forward_joint_trajectory = ActionInterface(
            self.node,
            "/passthrough_trajectory_controller/follow_joint_trajectory",
            FollowJointTrajectory,
        )

        # Wait for all controllers needed below, as controller manager services might fail
        # e.g. when attempting to deactivate an unknown controller
        self._controller_manager_interface.wait_for_controller("scaled_joint_trajectory_controller")

    def setUp(self):
        self._dashboard_interface.start_robot()
        time.sleep(1)
        self.assertTrue(self._io_status_controller_interface.resend_robot_program().success)

    def _activate_passthrough_controller(self):
        self.assertTrue(
            self._controller_manager_interface.switch_controller(
                strictness=SwitchController.Request.BEST_EFFORT,
                activate_controllers=["passthrough_trajectory_controller"],
                deactivate_controllers=["scaled_joint_trajectory_controller"],
            ).ok
        )

    def _get_current_joint_positions(self, tf_prefix, timeout=5.0):
        last_joint_state = None

        def js_cb(msg):
            nonlocal last_joint_state
            last_joint_state = msg

        joint_state_sub = self.node.create_subscription(JointState, "/joint_states", js_cb, 1)
        end_time = time.time() + timeout
        while last_joint_state is None and time.time() < end_time:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_subscription(joint_state_sub)
        self.assertIsNotNone(last_joint_state)

        joint_names = [tf_prefix + joint for joint in ROBOT_JOINTS]
        return [
            last_joint_state.position[last_joint_state.name.index(name)] for name in joint_names
        ]

    def _send_single_point_trajectory_at_current_pose(self, tf_prefix):
        joint_names = [tf_prefix + joint for joint in ROBOT_JOINTS]
        positions = self._get_current_joint_positions(tf_prefix)
        trajectory = JointTrajectory(
            joint_names=joint_names,
            points=[
                JointTrajectoryPoint(
                    positions=positions,
                    time_from_start=Duration(sec=0, nanosec=0),
                )
            ],
        )
        goal_tolerance = [JointTolerance(position=0.01, name=name) for name in joint_names]
        goal_time_tolerance = Duration(sec=1, nanosec=0)
        goal_handle = self._passthrough_forward_joint_trajectory.send_goal(
            trajectory=trajectory,
            goal_time_tolerance=goal_time_tolerance,
            goal_tolerance=goal_tolerance,
        )
        self.assertTrue(goal_handle.accepted)
        result = self._passthrough_forward_joint_trajectory.get_result(
            goal_handle, TIMEOUT_EXECUTE_TRAJECTORY
        )
        self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)

    def _send_wrist_goal(self, tf_prefix, start, offset, seconds):
        """Send a goal that moves wrist_3_joint to offset from start. Returns the future of the goal handle."""
        positions = list(start)
        positions[ROBOT_JOINTS.index("wrist_3_joint")] += offset
        return self._passthrough_forward_joint_trajectory.send_goal_async(
            trajectory=JointTrajectory(
                joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
                points=[
                    JointTrajectoryPoint(
                        positions=positions, time_from_start=Duration(sec=seconds, nanosec=0)
                    )
                ],
            )
        )

    def _wait_for(self, future):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT_EXECUTE_TRAJECTORY)
        self.assertTrue(future.done(), "Timeout while waiting for the action server")
        return future.result()

    def _assert_wrist_goal_executed(self, tf_prefix, goal_handle, start, offset):
        self.assertTrue(goal_handle.accepted)
        self.assertEqual(
            self._wait_for(goal_handle.get_result_async()).status, GoalStatus.STATUS_SUCCEEDED
        )
        wrist = ROBOT_JOINTS.index("wrist_3_joint")
        self.assertAlmostEqual(
            self._get_current_joint_positions(tf_prefix)[wrist], start[wrist] + offset, delta=0.01
        )

    #
    # Test functions
    #

    def test_start_passthrough_controller(self):
        self._activate_passthrough_controller()

    def test_passthrough_trajectory(self, tf_prefix):
        self._activate_passthrough_controller()

        goal_tolerance = [
            JointTolerance(position=0.01, name=tf_prefix + joint) for joint in ROBOT_JOINTS
        ]
        goal_time_tolerance = Duration(sec=1, nanosec=0)
        trajectory = JointTrajectory(
            points=[
                JointTrajectoryPoint(positions=pos, time_from_start=times)
                for (times, pos) in TEST_TRAJECTORY
            ],
            joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
        )
        goal_handle = self._passthrough_forward_joint_trajectory.send_goal(
            trajectory=trajectory,
            goal_time_tolerance=goal_time_tolerance,
            goal_tolerance=goal_tolerance,
        )
        self.assertTrue(goal_handle.accepted)
        if goal_handle.accepted:
            result = self._passthrough_forward_joint_trajectory.get_result(
                goal_handle, TIMEOUT_EXECUTE_TRAJECTORY
            )
            self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)

    def test_single_point_trajectory_at_current_pose(self, tf_prefix):
        """A trajectory with only one point at time 0.0 at the current pose should succeed."""
        self._activate_passthrough_controller()
        self._send_single_point_trajectory_at_current_pose(tf_prefix)

    def test_consecutive_single_point_trajectories(self, tf_prefix):
        """Two consecutive single-point trajectories at time 0.0 should both succeed."""
        self._activate_passthrough_controller()
        self._send_single_point_trajectory_at_current_pose(tf_prefix)
        self._send_single_point_trajectory_at_current_pose(tf_prefix)

    def test_goal_right_after_cancel_is_executed(self, tf_prefix):
        """The end of the canceled trajectory must not be taken for the end of the next one."""
        self._activate_passthrough_controller()
        start = self._get_current_joint_positions(tf_prefix)
        wrist = ROBOT_JOINTS.index("wrist_3_joint")

        canceled_goal = self._wait_for(self._send_wrist_goal(tf_prefix, start, 1.0, 4))
        self.assertTrue(canceled_goal.accepted)
        end_time = time.time() + TIMEOUT_EXECUTE_TRAJECTORY
        while self._get_current_joint_positions(tf_prefix)[wrist] < start[wrist] + 0.3:
            self.assertLess(time.time(), end_time, "The robot did not start to move")

        cancel_time = time.time()
        cancel_response = self._wait_for(canceled_goal.cancel_goal_async())
        self.assertEqual(len(cancel_response.goals_canceling), 1)
        new_goal_future = self._send_wrist_goal(tf_prefix, start, -0.2, 4)
        gap = time.time() - cancel_time
        self.assertLess(gap, 0.2, "The next goal was sent too late to test anything")
        new_goal = self._wait_for(new_goal_future)

        self._assert_wrist_goal_executed(tf_prefix, new_goal, start, -0.2)
        self.assertEqual(
            self._wait_for(canceled_goal.get_result_async()).status, GoalStatus.STATUS_CANCELED
        )

    def test_trajectory_refused_by_robot_is_aborted(self, tf_prefix):
        """The robot refuses a point at time 0.0 that is not the current pose."""
        self._activate_passthrough_controller()
        start = self._get_current_joint_positions(tf_prefix)
        refused_goal = self._wait_for(self._send_wrist_goal(tf_prefix, start, 0.2, 0))
        self.assertTrue(refused_goal.accepted)
        response = self._wait_for(refused_goal.get_result_async())
        self.assertEqual(response.status, GoalStatus.STATUS_ABORTED)
        self.assertNotEqual(response.result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)

        # The next trajectory is not affected
        new_goal = self._wait_for(self._send_wrist_goal(tf_prefix, start, 0.3, 4))
        self._assert_wrist_goal_executed(tf_prefix, new_goal, start, 0.3)

    def test_quintic_trajectory(self, tf_prefix):
        # Full quintic trajectory
        self._activate_passthrough_controller()
        trajectory = JointTrajectory(
            points=[
                JointTrajectoryPoint(
                    positions=pos,
                    time_from_start=times,
                    velocities=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    accelerations=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                )
                for (times, pos) in TEST_TRAJECTORY
            ],
            joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
        )
        goal_time_tolerance = Duration(sec=1, nanosec=0)
        goal_tolerance = [
            JointTolerance(position=0.01, velocity=0.01, acceleration=0.01, name=tf_prefix + joint)
            for joint in ROBOT_JOINTS
        ]
        goal_handle = self._passthrough_forward_joint_trajectory.send_goal(
            trajectory=trajectory,
            goal_time_tolerance=goal_time_tolerance,
            goal_tolerance=goal_tolerance,
        )

        self.assertTrue(goal_handle.accepted)
        if goal_handle.accepted:
            result = self._passthrough_forward_joint_trajectory.get_result(
                goal_handle, TIMEOUT_EXECUTE_TRAJECTORY
            )
            self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)

    def test_impossible_goal_tolerance_fails(self, tf_prefix):
        # Test impossible goal tolerance, should fail.
        self._activate_passthrough_controller()
        trajectory = JointTrajectory(
            points=[
                JointTrajectoryPoint(positions=pos, time_from_start=times)
                for (times, pos) in TEST_TRAJECTORY
            ],
            joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
        )
        goal_tolerance = [
            JointTolerance(position=0.000000001, name=tf_prefix + joint) for joint in ROBOT_JOINTS
        ]
        goal_time_tolerance = Duration(sec=1, nanosec=0)
        goal_handle = self._passthrough_forward_joint_trajectory.send_goal(
            trajectory=trajectory,
            goal_time_tolerance=goal_time_tolerance,
            goal_tolerance=goal_tolerance,
        )
        self.assertTrue(goal_handle.accepted)
        if goal_handle.accepted:
            result = self._passthrough_forward_joint_trajectory.get_result(
                goal_handle, TIMEOUT_EXECUTE_TRAJECTORY
            )
            self.assertEqual(
                result.error_code, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            )

    def test_impossible_goal_time_tolerance_fails(self, tf_prefix):
        # Test impossible goal time
        self._activate_passthrough_controller()

        goal_tolerance = [
            JointTolerance(position=0.01, name=tf_prefix + joint) for joint in ROBOT_JOINTS
        ]
        goal_time_tolerance = Duration(sec=0, nanosec=10)
        trajectory = JointTrajectory(
            points=[
                JointTrajectoryPoint(positions=pos, time_from_start=times)
                for (times, pos) in TEST_TRAJECTORY
            ],
            joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
        )
        goal_handle = self._passthrough_forward_joint_trajectory.send_goal(
            trajectory=trajectory,
            goal_time_tolerance=goal_time_tolerance,
            goal_tolerance=goal_tolerance,
        )
        self.assertTrue(goal_handle.accepted)
        if goal_handle.accepted:
            result = self._passthrough_forward_joint_trajectory.get_result(
                goal_handle, TIMEOUT_EXECUTE_TRAJECTORY
            )
            self.assertEqual(
                result.error_code, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            )
        self.assertTrue(
            self._controller_manager_interface.switch_controller(
                strictness=SwitchController.Request.BEST_EFFORT,
                deactivate_controllers=["passthrough_trajectory_controller"],
                activate_controllers=["scaled_joint_trajectory_controller"],
            ).ok
        )

    def test_trajectory_with_disabled_tolerances(self, tf_prefix):
        # Should always succeed
        self.assertTrue(
            self._controller_manager_interface.switch_controller(
                strictness=SwitchController.Request.BEST_EFFORT,
                activate_controllers=["passthrough_trajectory_controller"],
                deactivate_controllers=["scaled_joint_trajectory_controller"],
            ).ok
        )
        trajectory = JointTrajectory(
            points=[
                JointTrajectoryPoint(
                    positions=pos,
                    time_from_start=times,
                    velocities=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    accelerations=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                )
                for (times, pos) in TEST_TRAJECTORY
            ],
            joint_names=[tf_prefix + joint for joint in ROBOT_JOINTS],
        )
        goal_time_tolerance = Duration(sec=0, nanosec=0)
        goal_tolerance = [
            JointTolerance(position=0.00, velocity=0.00, acceleration=0.00, name=tf_prefix + joint)
            for joint in ROBOT_JOINTS
        ]
        goal_handle = self._passthrough_forward_joint_trajectory.send_goal(
            trajectory=trajectory,
            goal_time_tolerance=goal_time_tolerance,
            goal_tolerance=goal_tolerance,
        )

        self.assertTrue(goal_handle.accepted)
        if goal_handle.accepted:
            result = self._passthrough_forward_joint_trajectory.get_result(
                goal_handle, TIMEOUT_EXECUTE_TRAJECTORY
            )
            self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)
