import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('amphix_forge_bridge'), 'config', 'amphix_forge_bridge.yaml')

    config = LaunchConfiguration('config')
    token = LaunchConfiguration('auth_token')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Parameter file'),
        DeclareLaunchArgument('auth_token', default_value='',
                              description='Overrides auth_token from the parameter file when set'),
        Node(
            package='amphix_forge_bridge',
            executable='amphix_forge_bridge',
            name='amphix_forge_bridge',
            output='screen',
            parameters=[config],
            # An empty launch argument must not wipe a token set in the YAML file.
            additional_env={'AMPHIX_FORGE_TOKEN': token},
        ),
    ])
