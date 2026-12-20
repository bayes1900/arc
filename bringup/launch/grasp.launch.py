from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    configFile = LaunchConfiguration('config')
    useSimTime = LaunchConfiguration('use_sim_time')

    defaultConfig = PathJoinSubstitution([
        FindPackageShare('arc_bringup'), 'config', 'grasp.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=defaultConfig,
            description='Grasp node nested YAML config file'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'
        ),
        Node(
            package='arc_sim',
            executable='grasp_node',
            name='grasp_node',
            output='screen',
            parameters=[{
                'config_file': ParameterValue(configFile, value_type=str),
                'use_sim_time': ParameterValue(useSimTime, value_type=bool),
            }],
        ),
    ])
