"""Monte Carlo vision test (Section 5.4.7) on worlds/vision_bench.sdf.

Start Gazebo first:  gz sim -r /workspace/Simulation/worlds/vision_bench.sdf
Then:                ros2 launch stereo_attitude bench.launch.py samples:=200
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('stereo_attitude')
    params = os.path.join(share, 'config', 'params.yaml')
    log_dir = os.environ.get('STEREO_LOG_DIR', '~/stereo_attitude_logs')

    return LaunchDescription([
        DeclareLaunchArgument('samples', default_value='200'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'bridge.launch.py')),
            launch_arguments={'world': 'vision_bench', 'model': 'stereo_rig'}.items()),
        Node(package='stereo_attitude', executable='stereo_vision', name='stereo_vision',
             parameters=[params], output='screen'),
        Node(package='stereo_attitude', executable='vision_bench', name='vision_bench',
             parameters=[{'samples': ParameterValue(LaunchConfiguration('samples'), value_type=int),
                          'log_dir': log_dir}],
             output='screen', emulate_tty=True),
    ])
