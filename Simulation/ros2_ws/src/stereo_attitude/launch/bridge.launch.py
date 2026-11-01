"""Gazebo -> ROS 2 bridge with short, fixed ROS topic names.

    ros2 launch stereo_attitude bridge.launch.py                       # PX4 flight
    ros2 launch stereo_attitude bridge.launch.py world:=vision_bench model:=stereo_rig
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def bridge(context):
    world = LaunchConfiguration('world').perform(context)
    model = LaunchConfiguration('model').perform(context)
    m = f'/world/{world}/model/{model}/link'

    # (gz topic, ROS topic, ROS type, gz type)
    topics = [
        (f'{m}/left_camera_link/sensor/left_camera/image', '/stereo/left/image_raw',
         'sensor_msgs/msg/Image', 'gz.msgs.Image'),
        (f'{m}/left_camera_link/sensor/left_camera/camera_info', '/stereo/left/camera_info',
         'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
        (f'{m}/right_camera_link/sensor/right_camera/image', '/stereo/right/image_raw',
         'sensor_msgs/msg/Image', 'gz.msgs.Image'),
        (f'{m}/right_camera_link/sensor/right_camera/camera_info', '/stereo/right/camera_info',
         'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
        (f'{m}/base_link/sensor/imu_sensor/imu', '/imu/raw',
         'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
        (f'{m}/base_link/sensor/magnetometer_sensor/magnetometer', '/mag/raw',
         'sensor_msgs/msg/MagneticField', 'gz.msgs.Magnetometer'),
        (f'{m}/base_link/sensor/air_pressure_sensor/air_pressure', '/baro/pressure',
         'sensor_msgs/msg/FluidPressure', 'gz.msgs.FluidPressure'),
        # PX4's motor command (read only), for the throttle-dependent iron offset
        (f'/{model}/command/motor_speed', '/motor/speed',
         'actuator_msgs/msg/Actuators', 'gz.msgs.Actuators'),
        (f'/model/{model}/odometry', '/ground_truth/odom',
         'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
        (f'/world/{world}/clock', '/clock',
         'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock'),
    ]
    return [Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        arguments=[f'{gz}@{ros_type}[{gz_type}' for gz, _, ros_type, gz_type in topics],
        remappings=[(gz, ros) for gz, ros, _, _ in topics],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='stereo_field'),
        DeclareLaunchArgument('model', default_value='rc_cessna_stereo_0'),
        OpaqueFunction(function=bridge),
    ])
