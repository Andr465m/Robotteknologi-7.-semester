"""ROS side of the simulation (started by scripts/start.sh): bridge, estimation, pilot, Foxglove bridge."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('stereo_attitude')
    launch_dir = os.path.join(share, 'launch')
    params = os.path.join(share, 'config', 'params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.environ.get('PX4_GZ_WORLD', 'stereo_field')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir, 'bridge.launch.py')),
                                 launch_arguments={'world': LaunchConfiguration('world')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir,
                                                                            'estimation.launch.py'))),
        Node(package='stereo_attitude', executable='pilot', name='pilot', output='screen',
             emulate_tty=True, parameters=[params, {'use_sim_time': True}]),
        # UDP: the images do not fit in Docker's shared memory
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             output='screen', parameters=[{'port': 8765, 'use_sim_time': True}],
             additional_env={'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'}),
    ])
