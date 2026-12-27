:github_url: https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_robot_driver/doc/setup_tool_communication.rst

.. _setup-tool-communication:

Setting up the tool communication on an e-Series / UR Series robot
==================================================================

.. note::
   Currently, there seems to be issues with having the tool communication setup from this guide and
   the "Robotiq Grippers" URCap running in parallel. If you are planning to use the "Robotiq
   Grippers" URCap then currently please refrain from installing the rs485 URCap.

   See
   `this issue <https://github.com/UniversalRobots/Universal_Robots_ToolComm_Forwarder_URCap/issues/9>`_
   for details and the current state.

From the e-Series on, Universal Robots provide an rs485 based interface at the tool flange that can be used
to attach an rs485-based device to the robot's tcp without the need to wire a separate cable along
the robot.

This driver enables forwarding this tool communication interface to an external machine for example
to start a device's ROS driver on a remote PC.

This document will guide you through installing the URCap needed for this and setting up your ROS
launch files to utilize the robot's tool communication.

Robot setup
-----------

For **PolyScope 5**, please install the **rs485-1.0.urcap** found in the **resources** folder.
Installing a URCap is explained in the :ref:`setup guide <install_urcap>` for the **external-control** URCap.

For **PolyScope X**, you can download the latest tool-comm-forwarder URCapX from its `release
page <https://github.com/UniversalRobots/Universal_Robots_ToolComm_Forwarder_URCapX/releases>`_.
After installation, please make sure to activate tool forwarding in the URCap's application screen.

After installing the URCap the robot will expose its tool communication device to the network.

.. note::
   If you cannot connect to the network-exposed tool communication port, please make sure that the
   robot isn't configured to block inbound connections. To check if this is the case, go to the
   **Hamburger Menu** -> **Settings** -> **Security** -> **General**, and ensure port 54321 is not
   disabled in the fields under **Inbound Connections**.

   Both fields can be cleared to remove all restrictions and enable all ports.

   .. image:: resources/inbound.png
      :alt: Screenshot showing the inbound connections menu screen.


Setup the ROS side
------------------

In order to use the tool communication in ROS, simply pass the correct parameters to the bringup
launch files:

.. code-block:: bash

   $ ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=yyy.yyy.yyy.yyy use_tool_communication:=true use_mock_hardware:=false launch_rviz:=false
     # remember that your user needs to have the rights to write that file handle to /tmp/ttyUR

Following parameters can be set `ur.ros2_control.xacro <https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/ros2/urdf/ur.ros2_control.xacro>`_\ :


* ``tool_voltage``
* ``tool_parity``
* ``tool_baud_rate``
* ``tool_stop_bits``
* ``tool_rx_idle_chars``
* ``tool_tx_idle_chars``
* ``tool_device_name``
* ``tool_tcp_port``

The ``tool_device_name`` is an arbitrary name for the device file at which the device will be
accessible in the local file system. Most ROS drivers for rs485 devices accept an argument to
specify the device file path. With the example above you could run the ``rs485_node`` from the package
``imaginary_drivers`` using the following command:

.. code-block:: bash

   $ ros2 run imaginary_drivers rs485_node --ros-args -p device:=/tmp/ttyUR

You can basically choose any device name, but your user has to have the correct rights to actually
create a new file handle inside this directory. Therefore, we didn't use the ``/dev`` folder in the
example, as users usually don't have the access rights to create new files there.

For all the other tool parameters seen above, please refer to the Universal Robots user manual.

The device file is created by the hardware interface itself while the
hardware component is being configured. It exists as soon as the hardware component is configured
and stays in place until it is cleaned up / shut down. The TCP connection to the robot's
ToolComm Forwarder URCap is established in the background and re-established automatically if it
drops (e.g. robot reboot). While disconnected, data written to the device is discarded.
Configuration fails if the robot address cannot be resolved. While the relay is running, it holds a
lock on ``<tool_device_name>.lock``, so that only one relay can use the device at a time.

If a device driver must not start before the device exists, start it after the hardware component
has been configured, e.g. after a controller spawner has finished, or let it retry opening the device.

More information can be found at `Universal_Robots_ToolComm_Forwarder_URCap <https://github.com/UniversalRobots/Universal_Robots_ToolComm_Forwarder_URCap>`_.
For setups without the ROS driver, the standalone ``socat`` based ``tool_communication.py`` script
from ``ur_client_library`` can be used. Do not run it in parallel to the driver with
``use_tool_communication`` enabled:

.. code-block:: bash

   $ ros2 run ur_client_library tool_communication.py 192.168.56.101 --device-name /tmp/ttyUR

Connector T2 (48 V)
-------------------

Tool Flange V2, on PolyScope X 10.15 and later, has a second power connector, T2, with 0, 24 and 48 V. Connector T0 is unchanged and still accepts only 0, 12 and 24 V.

``tool_voltage_t2`` sets the T2 voltage when the robot program starts, whether or not ``use_tool_communication`` is true. A robot that does not report Tool Flange V2 refuses to start rather than ignoring the request.

At runtime, call ``/io_and_status_controller/set_io`` with ``fun`` set to ``FUN_SET_TOOL_VOLTAGE_T2`` and ``state`` set to 0, 24 or 48. This does not require tool communication. ``/io_and_status_controller/tool_data_t2`` publishes the measured ``tool_output_voltage`` and ``tool_current`` only while the robot reports that connector T2 is present. No message means the connector is not present.

A custom robot description must declare ``tool_voltage_t2_cmd``, ``tool_flange_type``, ``tool_output_voltage_2`` and ``tool_output_current_2`` in its gpio component, as ``ur.ros2_control.xacro`` does.
