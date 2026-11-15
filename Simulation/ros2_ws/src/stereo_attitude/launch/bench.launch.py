"""Monte Carlo vision test (Section 5.4.7) on worlds/vision_bench.sdf.

Start Gazebo first:  gz sim -r /workspace/Simulation/worlds/vision_bench.sdf   (-s: no window)
Then:                ros2 launch stereo_attitude bench.launch.py samples:=200
Options:             detector:=sift  image_noise:=10  min_alt:=10 max_alt:=120
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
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
        DeclareLaunchArgument('detector', default_value='orb'),
        DeclareLaunchArgument('image_noise', default_value='0.0'),
        DeclareLaunchArgument('min_alt', default_value='20.0'),
        DeclareLaunchArgument('max_alt', default_value='50.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'bridge.launch.py')),
            launch_arguments={'world': 'vision_bench', 'model': 'stereo_rig'}.items()),
        Node(package='stereo_attitude', executable='stereo_vision', name='stereo_vision',
             parameters=[params, {'detector': LaunchConfiguration('detector'),
                                  'image_noise': ParameterValue(LaunchConfiguration('image_noise'),
                                                                value_type=float)}],
             output='screen'),
        Node(package='stereo_attitude', executable='vision_bench', name='vision_bench',
             parameters=[{'samples': ParameterValue(LaunchConfiguration('samples'), value_type=int),
                          'min_altitude': ParameterValue(LaunchConfiguration('min_alt'), value_type=float),
                          'max_altitude': ParameterValue(LaunchConfiguration('max_alt'), value_type=float),
                          'tag': ParameterValue([LaunchConfiguration('detector'), '_noise',
                                                 LaunchConfiguration('image_noise')], value_type=str),
                          'log_dir': log_dir}],
             output='screen', emulate_tty=True, on_exit=Shutdown()),   # done -> stop all
    ])
