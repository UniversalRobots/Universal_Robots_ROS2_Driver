# Copyright (c) 2021, PickNik, Inc.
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


<<<<<<< HEAD:ur_bringup/launch/ur_dashboard_client.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
=======
import rclpy
from rclpy.node import Node as ROSNode

sys.path.append(os.path.dirname(__file__))
from test_common import (  # noqa: E402
    reset_ursim_state,
    generate_driver_test_description,
    DashboardInterface,
    IoStatusInterface,
)
>>>>>>> c0ed29c (Split build and tests to reduce number of URSim startups (#1910)):ur_robot_driver/test/example_move.py


def generate_launch_description():
    print(
        "\033[91m"
        "DEPRECATION WARNING: "
        "Launch files from the ur_bringup package are deprecated and will be removed from Iron "
        "Irwini on. Please use the same launch files from the ur_robot_driver package."
        "\033[0m"
    )

    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_ip",
            description="IP address by which the robot can be reached.",
        )
    )

<<<<<<< HEAD:ur_bringup/launch/ur_dashboard_client.launch.py
    # Initialize Arguments
    robot_ip = LaunchConfiguration("robot_ip")
=======
class ExampleMoveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Initialize the ROS context
        rclpy.init()
        cls.node = ROSNode("example_move_test")
        assert reset_ursim_state(cls.node), "Failed to reset URSim state"
        time.sleep(1)
        cls.init_robot(cls)
>>>>>>> c0ed29c (Split build and tests to reduce number of URSim startups (#1910)):ur_robot_driver/test/example_move.py

    dashboard_client_node = Node(
        package="ur_robot_driver",
        executable="dashboard_client",
        name="dashboard_client",
        output="screen",
        emulate_tty=True,
        parameters=[{"robot_ip": robot_ip}],
    )

    return LaunchDescription(declared_arguments + [dashboard_client_node])
