from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB_BATTERY'),
        DeclareLaunchArgument('design_capacity', default_value='50.0'),
        DeclareLaunchArgument('data_timeout', default_value='5.0'),
        Node(
            package='victron_energy_bmv_700', executable='battery_monitor',
            name='victron_energy_bmv_700', output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'design_capacity': ParameterValue(LaunchConfiguration('design_capacity'), value_type=float),
                'data_timeout': ParameterValue(LaunchConfiguration('data_timeout'), value_type=float),
            }],
        ),
    ])
