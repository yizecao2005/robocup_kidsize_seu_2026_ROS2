from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mock_mode_arg = DeclareLaunchArgument(
        "mock_mode",
        default_value="false",
        description="Use mock mode for motor node",
    )
    device_name_arg = DeclareLaunchArgument(
        "device_name",
        default_value="/dev/ttyUSB0",
        description="Serial port for Dynamixel bus",
    )
    baudrate_arg = DeclareLaunchArgument(
        "baudrate",
        default_value="3000000",
        description="Dynamixel baudrate",
    )

    scan_engine_node = Node(
        package="maxwell_scan_engine",
        executable="scan_engine_node",
        name="scan_engine_node",
        output="screen",
    )

    adapter_node = Node(
        package="adapter",
        executable="adapter_node",
        name="adapter_node",
        output="screen",
        parameters=[{
            "control_rate": 100.0,
            "action_timeout_ms": 5000,
        }],
        remappings=[
            ("walk/joint_commands", "/walk/joint_commands"),
            ("action/joint_commands", "/action/joint_commands"),
            ("scan/joint_commands", "/scan/joint_commands"),
            ("action/finished", "/action/finished"),
            ("joint_commands", "/joint_commands"),
        ],
    )

    motor_node = Node(
        package="motor_driver",
        executable="motor_node",
        name="motor_node",
        output="screen",
        parameters=[{
            "mock_mode": LaunchConfiguration("mock_mode"),
            "device_name": LaunchConfiguration("device_name"),
            "baudrate": LaunchConfiguration("baudrate"),
            "control_rate": 100.0,
            "max_speed": 360.0,
        }],
    )

    action_engine_node = Node(
        package="maxwell_action_engine",
        executable="action_engine_node",
        name="action_engine_node",
        output="screen",
        parameters=[{
            "control_rate": 100.0,
        }],
    )

    return LaunchDescription([
        mock_mode_arg,
        device_name_arg,
        baudrate_arg,
        scan_engine_node,
        adapter_node,
        motor_node,
        action_engine_node,
    ])
