"""Astronaut gesture recogniser: keypoints of the tracked astronaut -> astronaut commands.

    ros2 run tros_sldworks_pkg gesture_recognizer --ros-args -p use_sim_time:=true

In:
- /astronaut/keypoints (std_msgs/String, JSON): {"stamp": s, "keypoints": {"left_shoulder":
  [u, v, confidence], ...}}, from the pose model on the real rover, or from astronaut_sim.
- /astronaut/status: frames only count while the tracker is "tracking" the astronaut
  (require_tracking), so nobody else can command the rover.
- /robot/state: keeps the classifier's "expected next command" in step with the state
  machine, whichever way the last command was given.
Out:
- /astronaut/command: "follow gesture", "stay gesture", ... for robot_state_machine.
- /astronaut/gesture: the pose seen in the latest frame (T, Y, L, X, up, down or none),
  when it changes, for the operators and debugging.

The gestures and the rules for recognising them are in gesture_classifier.py and
docs/PERCEPTION.md.
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from tros_sldworks_pkg.gesture_classifier import COMMAND_ORDER, GestureClassifier, Params, pose_of


class GestureRecognizer(Node):

    def __init__(self):
        super().__init__('gesture_recognizer')
        self.declare_parameter('keypoints_topic', '/astronaut/keypoints')
        self.declare_parameter('require_tracking', True)
        self.declare_parameter('hold_s', Params.hold_s)
        self.declare_parameter('unexpected_hold_s', Params.unexpected_hold_s)
        self.declare_parameter('beckon_cycles', Params.beckon_cycles)
        g = self.get_parameter
        self.params = Params(hold_s=g('hold_s').value, unexpected_hold_s=g('unexpected_hold_s').value,
                             beckon_cycles=g('beckon_cycles').value)
        self.clf = GestureClassifier(self.params)
        self.tracking = False
        self.seen = None
        self.cmd_pub = self.create_publisher(String, '/astronaut/command', 10)
        self.pose_pub = self.create_publisher(String, '/astronaut/gesture', 10)
        self.create_subscription(String, g('keypoints_topic').value, self.on_keypoints, 10)
        self.create_subscription(String, '/astronaut/status',
                                 lambda m: setattr(self, 'tracking', m.data.startswith('tracking')), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot/state', self.on_state, latched)
        self.get_logger().info('Gesture recogniser ready: beckon=follow, T=stay, Y=come, L=fetch, X=give')

    def on_state(self, msg):
        parts = msg.data.split('.')
        if len(parts) == 3 and parts[1] == 'astro' and parts[2] in COMMAND_ORDER:
            self.clf.last_command = parts[2]

    def on_keypoints(self, msg):
        try:
            data = json.loads(msg.data)
            kp = {k: tuple(v) for k, v in data.get('keypoints', {}).items()}
        except (ValueError, TypeError, AttributeError):
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.get_parameter('require_tracking').value and not self.tracking:
            kp = None
        seen = pose_of(kp, self.params)[0] if kp else None
        if seen != self.seen:
            self.seen = seen
            self.pose_pub.publish(String(data=seen or 'none'))
        command = self.clf.update(t, kp)
        if command:
            self.get_logger().info(f'gesture: {command}')
            self.cmd_pub.publish(String(data=f'{command} gesture'))


def main(args=None):
    rclpy.init(args=args)
    node = GestureRecognizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
