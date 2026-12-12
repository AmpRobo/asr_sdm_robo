import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Launch arguments that override the parameter file only when given a non-empty value.
OVERRIDES = ('broker_url', 'broker_username', 'robot_id', 'robot_name', 'topic_prefix')


def _bridge(context):
    config = LaunchConfiguration('config').perform(context)
    overrides = {}
    for name in OVERRIDES:
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = value
    env = {}
    password = LaunchConfiguration('broker_password').perform(context)
    if password:
        # Passed through the environment so it does not show up in `ros2 param dump`.
        env['AMPHIX_FORGE_MQTT_PASSWORD'] = password
    return [
        Node(
            package='amphix_forge_bridge',
            executable='amphix_forge_bridge',
            name='amphix_forge_bridge',
            output='screen',
            parameters=[config, overrides] if overrides else [config],
            additional_env=env,
        )
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('amphix_forge_bridge'), 'config', 'amphix_forge_bridge.yaml')
    args = [
        DeclareLaunchArgument(
            'config', default_value=default_config, description='Parameter file'),
        DeclareLaunchArgument(
            'broker_password', default_value='',
            description='MQTT password (else AMPHIX_FORGE_MQTT_PASSWORD / broker_password)'),
    ]
    args += [
        DeclareLaunchArgument(name, default_value='', description=f'Overrides {name} when set')
        for name in OVERRIDES
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_bridge)])
