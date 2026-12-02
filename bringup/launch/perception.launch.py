from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    configFile = LaunchConfiguration('config')
    defaultConfig = PathJoinSubstitution([
        FindPackageShare('arc_bringup'), 'config', 'perception.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=defaultConfig,
            description='Target pose bridge parameter file'
        ),
        Node(
            package='arc_sim',
            executable='isaac_ros_target_bridge.py',
            name='target_pose_bridge',
            output='screen',
            parameters=[configFile],
        ),
    ])
