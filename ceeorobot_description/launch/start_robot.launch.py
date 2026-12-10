from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    TextSubstitution,
)


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    robot_ip = LaunchConfiguration("robot_ip")
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur_type",
            description="Type/series of used UR robot.",
            choices=[
                "ur3",
                "ur3e",
                "ur5",
                "ur5e",
                "ur10",
                "ur10e",
                "ur16e",
                "ur20",
                "ur30",
            ],
            default_value="ur3e",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_ip",
            default_value="130.64.17.95",  # put your robot's IP address here
            description="IP address by which the robot can be reached.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument("launch_rviz", default_value="false", description="Launch RViz?")
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "kinematics_params_file",
            # This arm's own calibration (checksum calib_13668640781438216689,
            # which the driver checks against the robot on startup).
            default_value=PathJoinSubstitution(
                [FindPackageShare("ceeorobot_description"), "config", "my_robot_calibration.yaml"]
            ),
            description="Kinematics calibration YAML passed to ur_robot_driver.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "include_gripper",
            default_value="true",
            description=(
                "Also start springcontroller's hande_gripper_node (Hand-E over the "
                "Robotiq URCap socket): /hande_gripper/gripper_command (SetBool, "
                "true closes) and /hande_gripper/activate. It never moves the jaws "
                "until the first command."
            ),
        )
    )

    # The Hand-E is geometry only in the cell model (mock ros2_control
    # hardware); this node is what actually drives it.
    gripper_node = Node(
        package="springcontroller",
        executable="hande_gripper_node",
        output="screen",
        parameters=[{"robot_ip": robot_ip}],
        condition=IfCondition(LaunchConfiguration("include_gripper")),
    )

    return LaunchDescription(
        declared_arguments
        + [
            gripper_node,
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        PathJoinSubstitution(
                            [
                                FindPackageShare("ur_robot_driver"),
                                "launch",
                                "ur_control.launch.py",
                            ]
                        )
                    ]
                ),
                launch_arguments={
                    "ur_type": ur_type,
                    "robot_ip": robot_ip,
                    "kinematics_params_file": LaunchConfiguration("kinematics_params_file"),
                    "headless_mode": "true",
                    "tf_prefix": [LaunchConfiguration("ur_type"), "_"],
                    "rviz_config_file": PathJoinSubstitution(
                        [
                            FindPackageShare("ceeorobot_description"),
                            "rviz",
                            "urdf.rviz",
                        ]
                    ),
                    
                    "description_package": "ceeorobot_description",
                    "description_file": PathJoinSubstitution(
                        [
                            FindPackageShare("ceeorobot_description"),
                            "urdf",
                            "ceeorobot_cell.urdf.xacro",
                            ]
                        ),
                    # No description_launchfile: ur_robot_driver's own
                    # ur_rsp.launch.py runs xacro on description_file with
                    # the full argument set (script_filename, recipe files,
                    # ports...). This package's rsp.launch.py passes only
                    # six of them, which leaves script_filename empty.
                }.items(),
            ),
        ]
    )
