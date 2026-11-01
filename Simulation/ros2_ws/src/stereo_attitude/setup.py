from glob import glob

from setuptools import setup

package_name = 'stereo_attitude'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AAU ROB7 group 761',
    maintainer_email='Andre_vester@yahoo.com',
    description='GNSS-free attitude estimation (stereo + magnetometer + gyro) for the rc_cessna_stereo',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_drift = stereo_attitude.imu_drift_node:main',
            'mag_iron = stereo_attitude.mag_iron_node:main',
            'stereo_vision = stereo_attitude.stereo_vision_node:main',
            'attitude_ekf = stereo_attitude.attitude_ekf_node:main',
            'monitor = stereo_attitude.monitor_node:main',
            'vision_bench = stereo_attitude.vision_bench_node:main',
            'fly = stereo_attitude.fly:main',
        ],
    },
)
