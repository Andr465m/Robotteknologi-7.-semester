"""Stereo roll/pitch from the disparity plane. The simulated cameras are already rectified.

    sub /stereo/{left,right}/image_raw, /stereo/left/camera_info
    pub /vision/attitude (x roll, y pitch [rad], z height [m])
        /vision/quality (x inliers, y residual [full-size px], z time [ms]), /vision/debug_image
        /vision/preview/compressed (small JPEG of the left camera with the corners, for the rosbag)
    srv /vision/enable (camera outage test)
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
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import SetBool

from .disparity_plane import fit_disparity_plane, make_matcher


class StereoVisionNode(Node):
    def __init__(self):
        super().__init__('stereo_vision')
        par = self.declare_parameter
        detector = par('detector', 'sift').value
        self.matcher = make_matcher(detector, par('n_features', 1500).value)
        self.image_scale = par('image_scale', 0.5).value    # images are matched at this size
        self.min_features = par('min_features', 30).value
        self.baseline = par('baseline', 0.70).value
        self.ransac_threshold = par('ransac_threshold_px', 0.5).value
        self.ransac_iterations = par('ransac_iterations', 100).value
        par('image_noise', 0.0)                     # grey levels, read per frame
        seed = par('seed', 1).value
        self.rng = np.random.default_rng(seed if seed >= 0 else None)
        self.bridge = CvBridge()
        self.K = None                               # (f, cx, cy)
        self.enabled = True
        rate = par('preview_rate', 1.0).value                           # [Hz] of sim time, 0 = off
        self.preview_every = 1.0 / rate if rate > 0 else 0.0
        self.preview_width = par('preview_width', 960).value
        self.last_preview = -np.inf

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
        self.pub_preview = self.create_publisher(CompressedImage, 'vision/preview/compressed', 1)
        self.create_service(SetBool, 'vision/enable', self.on_enable)
        self.get_logger().info(f'stereo vision: {detector} + RANSAC')

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[2], msg.k[5])

    def on_enable(self, request, response):
        self.enabled = request.data
        response.success = True
        response.message = f'vision {"ON" if self.enabled else "OFF"}'
        self.get_logger().warn(response.message)
        return response

    def noisy(self, image):
        sigma = self.get_parameter('image_noise').value
        if sigma <= 0:
            return image
        return np.clip(image + self.rng.normal(0.0, sigma, image.shape), 0, 255).astype(np.uint8)

    def on_images(self, left_msg, right_msg):
        if self.K is None or not self.enabled:
            return
        t0 = time.perf_counter()
        f, cx, cy = self.K
        left = self.noisy(self.bridge.imgmsg_to_cv2(left_msg, 'mono8'))
        right = self.noisy(self.bridge.imgmsg_to_cv2(right_msg, 'mono8'))
        s = self.image_scale
        if s != 1.0:
            left = cv2.resize(left, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
            right = cv2.resize(right, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
            f, cx, cy = f * s, (cx + 0.5) * s - 0.5, (cy + 0.5) * s - 0.5

        col, row, d = self.matcher.match(left, right)
        self.publish_preview(left_msg, col / s, row / s, d)
        if len(d) < self.min_features:
            self.get_logger().warn(f'only {len(d)} matches, skipping frame', throttle_duration_sec=2)
            return
        fit = fit_disparity_plane(col - cx, -(row - cy), d, f, self.baseline,
                                  self.ransac_threshold * s, self.ransac_iterations, self.rng)
        if fit is None or fit.n_used < self.min_features:
            return
        ms = 1000.0 * (time.perf_counter() - t0)

        out = Vector3Stamped()
        out.header = left_msg.header
        out.vector.x, out.vector.y, out.vector.z = fit.roll, fit.pitch, fit.height
        self.pub.publish(out)
        quality = Vector3Stamped()
        quality.header = left_msg.header
        quality.vector.x, quality.vector.y, quality.vector.z = float(fit.n_used), fit.residual_std / s, ms
        self.pub_quality.publish(quality)
        if self.pub_debug.get_subscription_count() > 0:
            self.publish_debug(left, col, row, d, left_msg.header)

    @staticmethod
    def draw_corners(image, col, row, d, scale=1.0):
        """Image (grey or BGR) with the matched features coloured by disparity."""
        img = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
        if scale != 1.0:
            img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        if len(d) == 0:
            return img
        lo, hi = np.percentile(d, [5, 95])
        k = np.clip(255 * (d - lo) / max(hi - lo, 1e-3), 0, 255).astype(np.uint8)
        colours = cv2.applyColorMap(k.reshape(-1, 1), cv2.COLORMAP_JET).reshape(-1, 3)
        for x, y, c in zip(col * scale, row * scale, colours):
            cv2.circle(img, (int(x), int(y)), 3, c.tolist(), -1)
        return img

    def publish_debug(self, left, col, row, d, header):
        msg = self.bridge.cv2_to_imgmsg(self.draw_corners(left, col, row, d), 'bgr8')
        msg.header = header
        self.pub_debug.publish(msg)

    def publish_preview(self, left_msg, col, row, d):
        """Small colour JPEG at preview_rate (sim time), small enough for every rosbag.
        col, row are in full-resolution pixels."""
        t = left_msg.header.stamp.sec + 1e-9 * left_msg.header.stamp.nanosec
        if self.preview_every <= 0 or t - self.last_preview < self.preview_every:
            return
        self.last_preview = t
        colour = self.bridge.imgmsg_to_cv2(left_msg, 'bgr8')
        img = self.draw_corners(colour, col, row, d, self.preview_width / colour.shape[1])
        msg = CompressedImage()
        msg.header = left_msg.header
        msg.format = 'jpeg'
        msg.data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        self.pub_preview.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(StereoVisionNode())


if __name__ == '__main__':
    main()
