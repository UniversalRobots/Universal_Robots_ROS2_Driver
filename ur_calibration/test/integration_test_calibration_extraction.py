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

"""
Integration test for the calibration extraction.

Runs ``calibration_correction.launch.py`` against an externally started robot/URSim and compares the
written file with the kinematics that ur_description ships for the same model. A simulated robot has
no individual calibration, so it reports the plain DH parameters those files are made from.
"""

import math
import os
import tempfile
import unittest

import launch_testing.markers
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
from launch_testing.actions import ReadyToTest
from launch_testing.asserts import assertExitCodes

ROBOT_IP = os.environ.get("UR_CI_ROBOT_IP", "192.168.56.101")
UR_TYPE = os.environ.get("UR_CI_UR_TYPE", "ur5e")

TIMEOUT_ROBOT_BOOTED = 180
TIMEOUT_EXTRACTION = 60

LINKS = ["shoulder", "upper_arm", "forearm", "wrist_1", "wrist_2", "wrist_3"]


def _rotation_matrix(link):
    """Return the row-major rotation matrix of a link's URDF (fixed-axis) roll, pitch and yaw."""
    sr, cr = math.sin(link["roll"]), math.cos(link["roll"])
    sp, cp = math.sin(link["pitch"]), math.cos(link["pitch"])
    sy, cy = math.sin(link["yaw"]), math.cos(link["yaw"])
    return [
        cy * cp,
        cy * sp * sr - sy * cr,
        cy * sp * cr + sy * sr,
        sy * cp,
        sy * sp * sr + cy * cr,
        sy * sp * cr - cy * sr,
        -sp,
        cp * sr,
        cp * cr,
    ]


@pytest.mark.launch_test
# The extraction exits once it is done, which must not end the test.
@launch_testing.markers.keep_alive
def generate_test_description():
    output_dir = tempfile.TemporaryDirectory()
    calibration_file = os.path.join(output_dir.name, "robot_calibration.yaml")

    wait_robot_booted = ExecuteProcess(
        cmd=[
            PathJoinSubstitution(
                [
                    FindPackagePrefix("ur_client_library"),
                    "lib",
                    "ur_client_library",
                    "wait_robot_booted.py",
                ]
            ),
            ROBOT_IP,
            "--timeout",
            str(TIMEOUT_ROBOT_BOOTED),
        ],
        name="wait_robot_booted",
        output="screen",
    )
    calibration_correction = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_calibration"),
                    "launch",
                    "calibration_correction.launch.py",
                ]
            )
        ),
        launch_arguments={"robot_ip": ROBOT_IP, "target_filename": calibration_file}.items(),
    )

    return LaunchDescription(
        [
            ReadyToTest(),
            wait_robot_booted,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=wait_robot_booted,
                    # wait_robot_booted.py returns nonzero when the robot isn't reachable.
                    on_exit=lambda event, _: (
                        [calibration_correction] if event.returncode == 0 else []
                    ),
                )
            ),
        ]
    ), {"output_dir": output_dir, "calibration_file": calibration_file}


class CalibrationExtractionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls, proc_info, output_dir, calibration_file):
        cls.addClassCleanup(output_dir.cleanup)

        proc_info.assertWaitForShutdown("wait_robot_booted", timeout=TIMEOUT_ROBOT_BOOTED + 10)
        assertExitCodes(proc_info, process="wait_robot_booted")
        # Without a connection to the robot, the extraction retries forever.
        proc_info.assertWaitForShutdown("calibration_correction", timeout=TIMEOUT_EXTRACTION)
        assertExitCodes(proc_info, process="calibration_correction")

        # The extraction also exits with 0 after some errors, so a clean exit doesn't imply a file.
        assert os.path.isfile(calibration_file), f"{calibration_file} has not been written"
        with open(calibration_file) as f:
            cls.calibration = yaml.safe_load(f)

        default_kinematics_file = os.path.join(
            get_package_share_directory("ur_description"),
            "config",
            UR_TYPE,
            "default_kinematics.yaml",
        )
        with open(default_kinematics_file) as f:
            cls.expected = yaml.safe_load(f)

    def test_file_structure(self):
        self.assertEqual(list(self.calibration), ["kinematics"])
        kinematics = self.calibration["kinematics"]
        self.assertCountEqual(kinematics, LINKS + ["hash"])
        for link in LINKS:
            self.assertCountEqual(
                kinematics[link], ["x", "y", "z", "roll", "pitch", "yaw"], msg=link
            )

    def test_link_transforms_match_default_kinematics(self):
        for link in LINKS:
            actual = self.calibration["kinematics"][link]
            expected = self.expected["kinematics"][link]
            for axis in ["x", "y", "z"]:
                self.assertAlmostEqual(
                    actual[axis], expected[axis], places=6, msg=f"{axis} of {link}"
                )
            # Different roll, pitch and yaw values can describe the same rotation.
            for a, e in zip(_rotation_matrix(actual), _rotation_matrix(expected)):
                self.assertAlmostEqual(a, e, places=6, msg=f"rotation of {link}")

    def test_hash_matches_default_kinematics(self):
        # The driver compares this hash to detect a calibration that belongs to another robot.
        self.assertEqual(
            self.calibration["kinematics"]["hash"], self.expected["kinematics"]["hash"]
        )
