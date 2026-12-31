"""Moves the simulated astronaut (models/astronaut and its four arm segments) along a scripted
walk with scripted gestures, for testing the tracker and the gesture recogniser.

    ros2 run tros_sldworks_pkg astronaut_sim --ros-args -p use_sim_time:=true

The script is config/astronaut_scenario.yaml:
- keyframes: time, x, y in world metres. The astronaut walks straight between them; a
  repeated position means standing still.
- motions: time from, time to, motion. Motions are the five gestures (beckon, T, Y, L, X)
  and everyday ones that must not trigger anything (wave, scratch, hips). See astronaut_body.py.
The astronaut stands on the terrain (models/urc_terrain/height_m.npy). It faces the way it
walks, and turns to face the rover when standing still, as a real astronaut giving commands
would.

Published:
- /astronaut/true_pose  (PoseStamped, map frame = world frame in the sim), for scoring the
  tracker.
- /astronaut/keypoints  (String, JSON), stand-in for the pose model: the astronaut's joints
  projected into the chassis camera, with pixel noise, while in view and within
  keypoint_range_m. Format: {"stamp": s, "source": "sim", "width": W, "height": H,
  "keypoints": {"left_shoulder": [u, v, confidence], ...}}. The real pose model node
  publishes the same.

Gazebo is moved through /world/<world>/set_pose_vector (gz-transport, Python bindings), all
five models at once.
"""
import json
import math
import os
import random

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
import tf2_ros
import yaml

from tros_sldworks_pkg import astronaut_body as body

SEGMENTS = ('upper_l', 'fore_l', 'upper_r', 'fore_r')


class AstronautSim(Node):

    def __init__(self):
        super().__init__('astronaut_sim')
        share = get_package_share_directory('tros_sldworks_pkg')
        p = self.declare_parameter
        p('scenario', os.path.join(share, 'config', 'astronaut_scenario.yaml'))
        p('world', 'autonomy')
        p('model', 'astronaut')
        p('rate_hz', 15.0)
        p('camera_info_topic', '/chassis_camera/camera_info')
        p('rover_frame', 'base_link')
        p('keypoint_range_m', 25.0)
        p('keypoint_noise_px', 1.5)
        p('face_rover', True)
        p('base_link_height_m', 0.30)     # base_link above the ground under the rover
        with open(self.get_parameter('scenario').value) as f:
            sc = yaml.safe_load(f)
        self.keys = [tuple(map(float, k)) for k in sc['keyframes']]
        self.motions = [(float(a), float(b), str(m)) for a, b, m in sc.get('motions', [])]
        self.delay = float(sc.get('start_delay_s', 0.0))
        terrain = os.path.join(share, 'models', 'urc_terrain')
        self.ground = np.load(os.path.join(terrain, 'height_m.npy'))
        with open(os.path.join(terrain, 'terrain.yaml')) as f:
            self.step = float(yaml.safe_load(f)['point_spacing_m'])
        self.mid = self.ground.shape[0] // 2
        self.gz = GzNode()
        self.service = f'/world/{self.get_parameter("world").value}/set_pose_vector'
        self.pub = self.create_publisher(PoseStamped, '/astronaut/true_pose', 10)
        self.kp_pub = self.create_publisher(String, '/astronaut/keypoints', 10)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.info = None
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 lambda m: setattr(self, 'info', m), 1)
        self.rng = random.Random(0)
        self.t0 = None
        self.yaw = math.pi
        self.last_motion = None
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.tick)
        self.get_logger().info(f'Astronaut script: {len(self.keys)} keyframes, {len(self.motions)} motions, '
                               f'{self.keys[-1][0]:.0f} s, starting after {self.delay:.0f} s')

    def height(self, x, y):
        """Terrain height, bilinear between the 1 m grid points."""
        c, r = self.mid + x / self.step, self.mid - y / self.step
        c0, r0 = int(math.floor(c)), int(math.floor(r))
        fc, fr = c - c0, r - r0
        g = self.ground
        return float((g[r0, c0] * (1 - fc) + g[r0, c0 + 1] * fc) * (1 - fr)
                     + (g[r0 + 1, c0] * (1 - fc) + g[r0 + 1, c0 + 1] * fc) * fr)

    def where(self, t):
        if t <= self.keys[0][0]:
            return self.keys[0][1:], False
        for (ta, xa, ya), (tb, xb, yb) in zip(self.keys[:-1], self.keys[1:]):
            if ta <= t < tb:
                f = (t - ta) / (tb - ta)
                moving = (xa, ya) != (xb, yb)
                if moving:
                    self.yaw = math.atan2(yb - ya, xb - xa)
                return (xa + (xb - xa) * f, ya + (yb - ya) * f), moving
        return self.keys[-1][1:], False

    def motion(self, t, moving):
        for a, b, m in self.motions:
            if a <= t < b:
                return m, t - a
        return ('walk' if moving else 'idle'), t

    def lookup(self, target, source):
        try:
            tf = self.tf.lookup_transform(target, source, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        q, tr = tf.transform.rotation, tf.transform.translation
        return Rotation.from_quat([q.x, q.y, q.z, q.w]), np.array([tr.x, tr.y, tr.z])

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:
            return                              # sim clock not running yet
        if self.t0 is None:
            self.t0 = now + self.delay
        t = now - self.t0
        (x, y), moving = self.where(t)
        z = self.height(x, y)
        motion, mt = self.motion(t, moving)
        if motion != self.last_motion:
            self.get_logger().info(f't={t:5.1f} s: {motion}')
            self.last_motion = motion
        rover = self.lookup('map', self.get_parameter('rover_frame').value)
        if not moving and self.get_parameter('face_rover').value:
            if rover is not None:
                want = math.atan2(rover[1][1] - y, rover[1][0] - x)
                turn = math.remainder(want - self.yaw, 2 * math.pi)
                self.yaw += max(-0.15, min(0.15, turn))           # turns at about 2 rad/s
        left, right = body.arm_angles(motion, mt)
        body_rot = Rotation.from_euler('z', self.yaw)
        origin = np.array([x, y, z])

        req = Pose_V()
        poses = [(self.get_parameter('model').value, origin, body_rot)]
        joint_pts = body.joints(left, right)
        attach = (joint_pts['left_shoulder'], joint_pts['left_elbow'],
                  joint_pts['right_shoulder'], joint_pts['right_elbow'])
        for seg, at, angle in zip(SEGMENTS, attach, body.segment_angles(left, right)):
            poses.append((f'astronaut_{seg}', origin + body_rot.apply(at),
                          body_rot * Rotation.from_euler('x', angle)))
        for name, pos, rot in poses:
            pose = req.pose.add()
            pose.name = name
            pose.position.x, pose.position.y, pose.position.z = map(float, pos)
            qx, qy, qz, qw = rot.as_quat()
            pose.orientation.x, pose.orientation.y = float(qx), float(qy)
            pose.orientation.z, pose.orientation.w = float(qz), float(qw)
        self.gz.request(self.service, req, Pose_V, Boolean, 200)

        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        qx, qy, qz, qw = body_rot.as_quat()
        msg.pose.orientation.z, msg.pose.orientation.w = float(qz), float(qw)
        self.pub.publish(msg)
        if rover is not None:
            # The map frame is level at the rover's own height (2D localisation), not at the
            # Gazebo world height: put the astronaut there by the terrain height difference.
            rx, ry, rz = rover[1]
            z_map = rz - self.get_parameter('base_link_height_m').value + z - self.height(rx, ry)
            self.publish_keypoints(now, np.array([x, y, z_map]), body_rot, joint_pts)

    def publish_keypoints(self, now, origin, body_rot, joint_pts):
        """Project the joints into the chassis camera: the stand-in for a pose model."""
        if self.info is None:
            return
        cam = self.lookup(self.info.header.frame_id, 'map')
        if cam is None:
            return
        rot, trans = cam
        k = self.info.k
        noise = self.get_parameter('keypoint_noise_px').value
        far = self.get_parameter('keypoint_range_m').value
        out = {}
        for name, pt in joint_pts.items():
            pc = rot.apply(origin + body_rot.apply(pt)) + trans
            if pc[2] < 0.5 or pc[2] > far:
                return                                   # behind the camera or too far
            u = k[0] * pc[0] / pc[2] + k[2] + self.rng.gauss(0, noise)
            v = k[4] * pc[1] / pc[2] + k[5] + self.rng.gauss(0, noise)
            inside = 0 <= u < self.info.width and 0 <= v < self.info.height
            # Like a pose model: joints outside the image come with confidence 0
            conf = 0.0 if not inside else 0.9 if pc[2] < 0.8 * far else 0.6
            out[name] = [round(u, 1), round(v, 1), conf]
        if not any(c > 0 for _, _, c in out.values()):
            return
        self.kp_pub.publish(String(data=json.dumps({
            'stamp': round(now, 3), 'source': 'sim', 'width': self.info.width,
            'height': self.info.height, 'keypoints': out})))


def main(args=None):
    rclpy.init(args=args)
    node = AstronautSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
