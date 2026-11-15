#!/usr/bin/env python3
"""Save the next image of a topic to a file (for the report: screenshots of the
top view or the cameras without Foxglove).

    python3 grab_image.py /nav/topdown/compressed topview.png
    python3 grab_image.py /vision/debug_image matches.png
"""
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def main():
    topic, out = sys.argv[1], sys.argv[2]
    rclpy.init()
    node = rclpy.create_node('grab_image')
    compressed = topic.endswith('compressed')
    got = []

    def on_msg(msg):
        if compressed:
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            img = CvBridge().imgmsg_to_cv2(msg, 'bgr8')
        cv2.imwrite(out, img)
        got.append(out)

    node.create_subscription(CompressedImage if compressed else Image, topic, on_msg,
                             qos_profile_sensor_data if not compressed else 1)
    while rclpy.ok() and not got:
        rclpy.spin_once(node, timeout_sec=1.0)
    print(f'saved {out}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
