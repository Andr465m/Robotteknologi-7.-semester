"""Stereo vision: roll and pitch from the disparity plane (Section 5.4.3).

    sub  /stereo/left/image_raw, /stereo/right/image_raw   sensor_msgs/Image
    sub  /stereo/left/camera_info                         sensor_msgs/CameraInfo
    pub  /vision/attitude     geometry_msgs/Vector3Stamped  x=roll, y=pitch [rad], z=height [m]
    pub  /vision/quality      geometry_msgs/Vector3Stamped  x=RANSAC inliers, y=disparity
                              residual std [px], z=processing time per frame [ms]
    pub  /vision/debug_image  sensor_msgs/Image  matched features coloured by disparity
    srv  /vision/enable       std_srvs/SetBool   camera outage test (false = no measurements)

The simulated cameras are ideal pinhole cameras with parallel axes, so the
images are already rectified and undistorted. On real hardware, calibration
(Zhang, Section 5.2.1) and cv2.stereoRectify would be done first.
`image_noise` adds Gaussian pixel noise (grey levels) for robustness tests.
"""
import time

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import SetBool

from .disparity_plane import StereoMatcher, fit_disparity_plane


class StereoVisionNode(Node):
    def __init__(self):
        super().__init__('stereo_vision')
        par = self.declare_parameter
        detector = par('detector', 'orb').value
        n_features = par('n_features', 1500).value
        self.min_features = par('min_features', 30).value              # N_min
        self.baseline = par('baseline', 0.70).value                    # [m]
        self.ransac_threshold = par('ransac_threshold_px', 0.5).value
        self.ransac_iterations = par('ransac_iterations', 100).value
        par('image_noise', 0.0)                                         # read per frame

        self.matcher = StereoMatcher(detector, n_features)
        self.bridge = CvBridge()
        seed = par('seed', 1).value                                     # RANSAC + image noise; < 0: random
        self.rng = np.random.default_rng(seed if seed >= 0 else None)
        self.K = None   # (f, cx, cy) from camera_info
        self.enabled = True

        self.create_subscription(CameraInfo, 'stereo/left/camera_info', self.on_info, 1)
        left = message_filters.Subscriber(self, Image, 'stereo/left/image_raw',
                                          qos_profile=qos_profile_sensor_data)
        right = message_filters.Subscriber(self, Image, 'stereo/right/image_raw',
                                           qos_profile=qos_profile_sensor_data)
        sync = message_filters.ApproximateTimeSynchronizer([left, right], queue_size=5, slop=0.02)
        sync.registerCallback(self.on_images)

        self.pub = self.create_publisher(Vector3Stamped, 'vision/attitude', 10)
        self.pub_quality = self.create_publisher(Vector3Stamped, 'vision/quality', 10)
        self.pub_debug = self.create_publisher(Image, 'vision/debug_image', 1)
        self.create_service(SetBool, 'vision/enable', self.on_enable)
        self.get_logger().info(f'stereo vision running with {detector.upper()} features + RANSAC')

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[2], msg.k[5])

    def on_enable(self, request, response):
        self.enabled = request.data
        response.success = True
        response.message = f'vision {"ON" if self.enabled else "OFF (simulated camera outage)"}'
        self.get_logger().warn(response.message)
        return response

    def noisy(self, image):
        sigma = self.get_parameter('image_noise').value
        if sigma <= 0:
            return image
        noise = self.rng.normal(0.0, sigma, image.shape)
        return np.clip(image + noise, 0, 255).astype(np.uint8)

    def on_images(self, left_msg, right_msg):
        if self.K is None or not self.enabled:
            return
        t0 = time.perf_counter()
        f, cx, cy = self.K
        left = self.noisy(self.bridge.imgmsg_to_cv2(left_msg, 'mono8'))
        right = self.noisy(self.bridge.imgmsg_to_cv2(right_msg, 'mono8'))

        col, row, d = self.matcher.match(left, right)
        if len(d) < self.min_features:
            self.get_logger().warn(f'only {len(d)} matches, skipping frame', throttle_duration_sec=2)
            return

        # pixel -> report axes: u right, v forward (image up is the nose)
        fit = fit_disparity_plane(col - cx, -(row - cy), d, f, self.baseline,
                                  self.ransac_threshold, self.ransac_iterations, self.rng)
        if fit is None or fit.n_used < self.min_features:
            return
        ms = 1000.0 * (time.perf_counter() - t0)

        out = Vector3Stamped()
        out.header = left_msg.header
        out.vector.x, out.vector.y, out.vector.z = fit.roll, fit.pitch, fit.height
        self.pub.publish(out)
        quality = Vector3Stamped()
        quality.header = left_msg.header
        quality.vector.x, quality.vector.y, quality.vector.z = float(fit.n_used), fit.residual_std, ms
        self.pub_quality.publish(quality)

        if self.pub_debug.get_subscription_count() > 0:
            self.publish_debug(left, col, row, d, left_msg.header)

    def publish_debug(self, left, col, row, d, header):
        img = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
        lo, hi = np.percentile(d, [5, 95])
        for x, y, di in zip(col, row, d):
            k = int(np.clip(255 * (di - lo) / max(hi - lo, 1e-3), 0, 255))
            colour = cv2.applyColorMap(np.uint8([[k]]), cv2.COLORMAP_JET)[0, 0].tolist()
            cv2.circle(img, (int(x), int(y)), 3, colour, -1)
        msg = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        msg.header = header
        self.pub_debug.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(StereoVisionNode())


if __name__ == '__main__':
    main()
