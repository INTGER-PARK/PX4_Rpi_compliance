from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xc330_config = PathJoinSubstitution([
        FindPackageShare('quadrotor_controller'),
        'config',
        'xc330_m288t.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('device_name', default_value='/dev/ttyU2D2'),
        DeclareLaunchArgument('baudrate', default_value='1000000'),
        DeclareLaunchArgument('update_rate_hz', default_value='100.0'),
        DeclareLaunchArgument('torque_on_startup', default_value='true'),
        DeclareLaunchArgument('enable_payload', default_value='false'),
        DeclareLaunchArgument('strict_model_check', default_value='true'),
        Node(
            package='quadrotor_controller',
            executable='dynamixel_xc330',
            name='dynamixel_xc330',
            output='screen',
            parameters=[xc330_config, {
                'device_name': LaunchConfiguration('device_name'),
                'baudrate': ParameterValue(
                    LaunchConfiguration('baudrate'), value_type=int),
                'update_rate_hz': ParameterValue(
                    LaunchConfiguration('update_rate_hz'), value_type=float),
                'torque_on_startup': ParameterValue(
                    LaunchConfiguration('torque_on_startup'), value_type=bool),
                'enable_payload': ParameterValue(
                    LaunchConfiguration('enable_payload'), value_type=bool),
                'strict_model_check': ParameterValue(
                    LaunchConfiguration('strict_model_check'), value_type=bool),
            }],
        ),
    ])
