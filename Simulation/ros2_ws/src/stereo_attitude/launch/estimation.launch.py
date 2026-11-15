"""The estimation stack (Figure 5.10), GNSS-free:

    imu_drift  -> attitude_ekf <- stereo_vision
    mag_iron   ->      |       <- barometer (bridge)
                    monitor  (ground truth, errors, CSV log)
                    nav      (dead reckoning with each estimate, 2-D top view)

Needs the bridge (bridge.launch.py). sim.launch.py starts both.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('stereo_attitude'), 'config')
    params = [os.path.join(config, 'params.yaml')]
    # Generated overrides: the plane (baseline, scripts/make_plane.py) and the
    # site of a generated world (Earth field, scripts/make_terrain.py)
    world = 'world_%s.yaml' % os.environ.get('PX4_GZ_WORLD', 'stereo_field')
    for name in ('plane.yaml', world):
        if os.path.exists(os.path.join(config, name)):
            params.append(os.path.join(config, name))
    common = params + [{'use_sim_time': True}]
    log_dir = os.environ.get('STEREO_LOG_DIR', '~/stereo_attitude_logs')

    def node(executable, extra=()):
        return Node(package='stereo_attitude', executable=executable, name=executable,
                    parameters=common + list(extra), output='screen', emulate_tty=True)

    return LaunchDescription([
        node('imu_drift'),
        node('mag_iron'),
        node('stereo_vision'),
        node('attitude_ekf'),
        node('monitor', [{'log_dir': log_dir}]),
        node('nav', [{'log_dir': log_dir}]),
    ])
