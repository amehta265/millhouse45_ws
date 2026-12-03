#!/usr/bin/env python3
"""
Brian Huntley
Ankit Mehta
Final - view_sign
"""

# Debug window for the sign classifier. Run on the laptop (needs a screen) while the robot camera is running:
#   ros2 run millhouse45_maze_runner view_sign.py
# Shows the live camera with the blob our classifier crops and the label it predicts.
# Press 0-5 to save the current frame with that label into ./captures (labels.txt in the Lab 6 format),
# so photos taken at the real stop pose can be added to the training data. Press q to quit.

import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import CompressedImage

from knn import load_model, predict_image
from sign_features import find_sign

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    durability=QoSDurabilityPolicy.VOLATILE,
    depth=1
)
NAMES = ['empty', 'left', 'right', 'do not enter', 'stop', 'goal']
CAPTURE_DIR = 'captures'


class ViewSign(Node):
    def __init__(self):
        super().__init__('view_sign')
        self.declare_parameter('camera_topic', '/image_raw/compressed')
        self.declare_parameter('model_path', '')
        model_path = self.get_parameter('model_path').value or os.path.join(
            get_package_share_directory('millhouse45_maze_runner'), 'model', 'sign_knn.npz')
        self.model = load_model(model_path)
        self.create_subscription(CompressedImage, self.get_parameter('camera_topic').value,
                                 self.image_callback, SENSOR_QOS)

    def image_callback(self, msg):
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return
        label = predict_image(self.model, image)

        shown = image.copy()
        found = find_sign(image)
        if found is not None:
            x, y, w, h = found[2]
            cv2.rectangle(shown, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(shown, f'{label}: {NAMES[label]}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
        cv2.imshow('view_sign (0-5 = save with label, q = quit)', shown)

        key = cv2.waitKey(1) & 0xFF
        if ord('0') <= key <= ord('5'):
            self.save(image, key - ord('0'))
        elif key == ord('q'):
            raise KeyboardInterrupt

    def save(self, image, label):
        os.makedirs(CAPTURE_DIR, exist_ok=True)
        name = f'{sum(f.endswith(".png") for f in os.listdir(CAPTURE_DIR)):03d}'
        cv2.imwrite(os.path.join(CAPTURE_DIR, name + '.png'), image)
        with open(os.path.join(CAPTURE_DIR, 'labels.txt'), 'a') as f:
            f.write(f'{name}, {label}\n')
        self.get_logger().info(f'saved {CAPTURE_DIR}/{name}.png as {label} ({NAMES[label]})')


def main():
    rclpy.init()
    node = ViewSign()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
