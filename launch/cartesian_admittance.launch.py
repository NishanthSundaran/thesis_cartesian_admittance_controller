"""Spawn the C++ Cartesian admittance controller on a running controller_manager.

Prereqs:
  * The UR driver (real or sim) is already running.
  * /robot_description is published (transient-local latched).
  * The `force_torque_sensor_broadcaster` is loaded (default in the UR bringup).

Typical usage:

    # Terminal 1 (your existing bringup):
    ros2 launch ur3e_moveit_config hybridControl.launch.py

    # Terminal 2:
    ros2 launch nishanth_cartesian_admittance_controller cartesian_admittance.launch.py

Switch it on (after verifying it loaded as inactive):

    ros2 control switch_controllers \
        --deactivate forward_velocity_controller \
        --activate   cartesian_admittance_controller
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = FindPackageShare("nishanth_cartesian_admittance_controller")

    controller_config = PathJoinSubstitution(
        [pkg_share, "config", "cartesian_admittance.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "controller_name",
                default_value="cartesian_admittance_controller",
                description="Name under which to register the controller.",
            ),
            DeclareLaunchArgument(
                "controller_manager",
                default_value="/controller_manager",
                description="Controller manager node name.",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    LaunchConfiguration("controller_name"),
                    "--controller-manager",
                    LaunchConfiguration("controller_manager"),
                    "--controller-type",
                    "nishanth_cartesian_admittance_controller/"
                    "CartesianAdmittanceController",
                    "--param-file",
                    controller_config,
                    "--inactive",  # load inactive; user switches in manually
                ],
                output="screen",
            ),
        ]
    )
