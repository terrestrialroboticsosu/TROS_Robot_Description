"""Astronaut pose: body keypoints of the tracked astronaut, for gesture recognition.

    ros2 run tros_sldworks_pkg astronaut_pose --ros-args -p model:=yolo26s-pose.engine

On the real rover this replaces the stand-in keypoints that astronaut_sim publishes in the
sim (Gazebo's blocky figure isn't recognised by pose models), so don't run both.

In:
- image_topic (sensor_msgs/Image, default the chassis camera), rgb8 or bgr8.
- /astronaut/image_box (std_msgs/String, JSON {x, y, w, h, stamp}) from astronaut_tracker:
  where the astronaut in the lime suit is in the image. Only that person is posed, so
  nobody else can command the rover.
Out:
- /astronaut/keypoints (std_msgs/String, JSON): {"stamp", "source": "pose", "width",
  "height", "score", "box": [x0, y0, x1, y1], "keypoints": {"left_shoulder": [u, v,
  confidence], ...}} with the 17 COCO keypoints, for gesture_recognizer.

The model runs at most rate_hz, on the newest image, and only while the tracker's box is
fresh (box_max_age_s). On the Jetson, export the model to TensorRT first (see
docs/PERCEPTION.md) and pass the .engine file as model.
"""
import json
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from tros_sldworks_pkg.pose_estimator import PoseEstimator


class AstronautPose(Node):

    def __init__(self):
        super().__init__('astronaut_pose')
        p = self.declare_parameter
        p('image_topic', '/chassis_camera/image_raw')
        p('model', 'yolo26s-pose.pt')
        p('imgsz', 640)
        # Low on purpose: the tracker has already found a person-shaped cluster in the suit
        # colour there, and suited people (bulky suit, helmet, backpack) often score 0.3-0.6
        p('conf', 0.15)
        p('device', '')                  # '' = automatic (GPU if there is one), 'cpu', '0'
        p('rate_hz', 10.0)
        p('box_max_age_s', 0.5)
        g = self.get_parameter
        self.est = PoseEstimator(g('model').value, imgsz=g('imgsz').value,
                                 conf=g('conf').value, device=g('device').value or None)
        self.image = None
        self.box = None                  # (box dict, receive time)
        self.busy = False
        self.pub = self.create_publisher(String, '/astronaut/keypoints', 10)
        self.create_subscription(Image, g('image_topic').value,
                                 lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        self.create_subscription(String, '/astronaut/image_box', self.on_box, 10)
        self.create_timer(1.0 / g('rate_hz').value, self.step)
        self.slow_warned = False
        self.get_logger().info(f"Astronaut pose ready: {g('model').value}, "
                               f"imgsz {g('imgsz').value}, on {g('image_topic').value}")

    def on_box(self, msg):
        try:
            box = json.loads(msg.data)
            float(box['x']), float(box['y']), float(box['w']), float(box['h'])
        except (ValueError, TypeError, KeyError):
            return
        self.box = (box, time.monotonic())

    def step(self):
        if self.busy or self.image is None or self.box is None:
            return
        box, got = self.box
        if time.monotonic() - got > self.get_parameter('box_max_age_s').value:
            return
        msg = self.image
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unsupported image encoding {msg.encoding}', once=True)
            return
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
        img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]            # Ultralytics expects BGR, like OpenCV
        self.busy = True
        t0 = time.monotonic()
        try:
            found = self.est.person(img, box)
        finally:
            self.busy = False
        dt = time.monotonic() - t0
        if dt > 2.0 / self.get_parameter('rate_hz').value and not self.slow_warned:
            self.slow_warned = True
            self.get_logger().warn(f'pose model took {dt * 1000:.0f} ms: lower rate_hz or imgsz, '
                                   'or use a TensorRT engine')
        if found is None:
            return
        kp, pbox, score = found
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pub.publish(String(data=json.dumps({
            'stamp': round(stamp, 3), 'source': 'pose', 'width': msg.width,
            'height': msg.height, 'score': round(score, 3),
            'box': [round(v, 1) for v in pbox], 'keypoints': kp})))


def main(args=None):
    rclpy.init(args=args)
    node = AstronautPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
