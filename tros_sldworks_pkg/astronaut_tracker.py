"""Tracks the team's astronaut with the lidar and the colour camera (Astronaut Assistance).

    ros2 run tros_sldworks_pkg astronaut_tracker --ros-args -p use_sim_time:=true

1. People from the lidar (all round, any light):
   - the point cloud goes into the odom frame (TF), which is level;
   - the ground is the lowest point in each ground_cell_m cell, so slopes are fine;
   - points well above the ground, or in a column of points standing 0.3 m or more (which
     keeps far-away people hit by only two or three lidar rings), are grouped into
     clusters on a grid;
   - a cluster is a candidate if it shows 0.5 to 2.4 m of height and is under 1 m across.
     Judges, spectators and ArUco posts pass too: the suit colour (step 2) decides.
2. Which person is ours, from the camera: each candidate inside the camera's view is
   projected into the image, and the share of its box in the suit colour (HSV range,
   default fluorescent lime green) is its colour score. A candidate scoring at least
   min_colour_score is the astronaut. The rules let the team choose the suit's colours
   (Q&A Autonomy Q12).
3. Tracking: once found, the astronaut is followed from lidar scan to scan with a
   constant-velocity filter and a distance gate, also outside the camera's view. The track
   is dropped if no matching cluster is seen for lost_after_s, or if the camera clearly
   sees the predicted spot without the suit colour (someone else).

Published:
    /astronaut/pose     geometry_msgs/PoseStamped (odom), while tracked: input for the
                        state machine's Follow and Come
    /astronaut/status   std_msgs/String: "tracking (colour 0.4 s ago, 3 candidates)", "lost", ...
    /astronaut/image_box  std_msgs/String JSON {x, y, w, h, stamp} of the astronaut in the
                        camera image, for gesture recognition
    /astronaut/markers  visualization_msgs/MarkerArray: candidates (grey) and the astronaut (green)

The ground removal and clusters are meant to be reused for finding objects to pick up.
"""
import json
import math

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import label
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray


def transform_matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    m[:3, 3] = [t.x, t.y, t.z]
    return m


class AstronautTracker(Node):

    def __init__(self):
        super().__init__('astronaut_tracker')
        p = self.declare_parameter
        p('cloud_topic', '/velodyne_points')
        p('image_topic', '/chassis_camera/image_raw')
        p('camera_info_topic', '/chassis_camera/camera_info')
        p('odom_frame', 'odom')
        p('max_range_m', 40.0)
        p('ground_cell_m', 1.0)
        p('cluster_cell_m', 0.2)
        p('min_points', 4)
        p('person_width_m', [0.15, 1.0])
        # Suit colour, OpenCV HSV (H 0-180): fluorescent lime green by default.
        p('suit_hsv_low', [30, 120, 90])
        p('suit_hsv_high', [55, 255, 255])
        p('min_colour_score', 0.08)
        p('gate_m', 1.5)
        p('lost_after_s', 3.0)
        g = lambda n: self.get_parameter(n).value      # noqa: E731
        self.g = g

        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.image = None
        self.cam = None
        self.create_subscription(PointCloud2, g('cloud_topic'), self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Image, g('image_topic'), self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/astronaut/pose', 10)
        self.status_pub = self.create_publisher(String, '/astronaut/status', 10)
        self.box_pub = self.create_publisher(String, '/astronaut/image_box', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/astronaut/markers', 10)

        self.track = None           # dict(x, y, vx, vy, t, last_seen, last_colour)
        self.last_status = None

    # ------------------------------------------------------------------ inputs
    def on_image(self, msg):
        self.image = msg

    def on_info(self, msg):
        self.cam = msg

    # ------------------------------------------------------------------ lidar
    def candidates(self, msg):
        """Person-sized clusters: list of dict(x, y, z0, z1, n) in odom, plus the stamp."""
        g = self.g
        try:
            tf = self.tf.lookup_transform(g('odom_frame'), msg.header.frame_id,
                                          Time.from_msg(msg.header.stamp), Duration(seconds=0.1))
        except tf2_ros.TransformException:
            try:
                tf = self.tf.lookup_transform(g('odom_frame'), msg.header.frame_id, Time())
            except tf2_ros.TransformException:
                return None
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(pts) == 0:
            return []
        r = np.linalg.norm(pts[:, :2], axis=1)
        pts = pts[(r > 0.9) & (r < g('max_range_m'))]
        if len(pts) == 0:
            return []
        m = transform_matrix(tf)
        w = pts @ m[:3, :3].T + m[:3, 3]

        # Ground: lowest point in each ground cell and its neighbours. A point belongs to an
        # object if it is well above that, or if its column of points (cluster cell) stands
        # tall. The second test keeps far-away people, where only two or three lidar rings
        # hit them and no beam reaches the ground next to them.
        gc = g('ground_cell_m')
        ij = np.floor(w[:, :2] / gc).astype(int)
        ij -= ij.min(0)
        shape = ij.max(0) + 1
        ground = np.full(shape, np.inf)
        np.minimum.at(ground, (ij[:, 0], ij[:, 1]), w[:, 2])
        padded = np.pad(ground, 1, constant_values=np.inf)
        neigh = np.min([padded[1 + di:1 + di + shape[0], 1 + dj:1 + dj + shape[1]]
                        for di in (-1, 0, 1) for dj in (-1, 0, 1)], axis=0)
        h = w[:, 2] - neigh[ij[:, 0], ij[:, 1]]
        cc = g('cluster_cell_m')
        cij = np.floor(w[:, :2] / cc).astype(int)
        cij -= cij.min(0)
        cshape = cij.max(0) + 1
        ctop = np.full(cshape, -np.inf)
        cbot = np.full(cshape, np.inf)
        np.maximum.at(ctop, (cij[:, 0], cij[:, 1]), w[:, 2])
        np.minimum.at(cbot, (cij[:, 0], cij[:, 1]), w[:, 2])
        tall = (ctop - cbot)[cij[:, 0], cij[:, 1]] > 0.3
        keep = ((h > 0.25) | tall) & (h < 2.5)
        if not keep.any():
            return []
        obj, oij = w[keep], cij[keep]

        # clusters: connected occupied cells
        occ = np.zeros(cshape, bool)
        occ[oij[:, 0], oij[:, 1]] = True
        labels, n = label(occ, structure=np.ones((3, 3)))
        lab = labels[oij[:, 0], oij[:, 1]]
        wmin, wmax = g('person_width_m')
        out = []
        for k in range(1, n + 1):
            sel = lab == k
            if sel.sum() < g('min_points'):
                continue
            c = obj[sel]
            width = float(max(np.ptp(c[:, :2], axis=0)))
            z0, z1 = float(c[:, 2].min()), float(c[:, 2].max())
            # Loose person shape: at least 0.5 m of height seen, at most 2.4 m, narrow.
            # The suit colour decides which candidate is the astronaut.
            if z1 - z0 >= 0.5 and z1 - z0 <= 2.4 and wmin * 0.5 <= width <= wmax:
                x, y = c[:, :2].mean(0)
                out.append(dict(x=float(x), y=float(y), z0=z0, z1=max(z1 + 0.1, z0 + 1.7), n=int(sel.sum())))
        return out

    # ------------------------------------------------------------------ camera
    def colour_score(self, cand, stamp):
        """Share of suit-coloured pixels in the candidate's image box; None if not in view."""
        import cv2
        if self.image is None or self.cam is None:
            return None, None
        try:
            tf = self.tf.lookup_transform(self.cam.header.frame_id or 'camera_optical_link',
                                          self.g('odom_frame'), Time())
        except tf2_ros.TransformException:
            return None, None
        m = transform_matrix(tf)
        k = np.array(self.cam.k).reshape(3, 3)
        corners = np.array([[cand['x'] + dx, cand['y'] + dy, z]
                            for dx in (-0.3, 0.3) for dy in (-0.3, 0.3) for z in (cand['z0'], cand['z1'])])
        c = corners @ m[:3, :3].T + m[:3, 3]
        if np.any(c[:, 2] < 0.3):
            return None, None
        uv = (c @ k.T)[:, :2] / c[:, 2:3]
        W, H = self.image.width, self.image.height
        u0, v0 = np.clip(uv.min(0), 0, [W - 1, H - 1]).astype(int)
        u1, v1 = np.clip(uv.max(0), 0, [W - 1, H - 1]).astype(int)
        if u1 - u0 < 3 or v1 - v0 < 3:
            return None, None
        if (uv[:, 0].max() < 0) or (uv[:, 0].min() > W) or (uv[:, 1].max() < 0) or (uv[:, 1].min() > H):
            return None, None
        img = np.frombuffer(bytes(self.image.data), np.uint8).reshape(H, W, -1)[v0:v1, u0:u1]
        code = cv2.COLOR_RGB2HSV if self.image.encoding == 'rgb8' else cv2.COLOR_BGR2HSV
        hsv = cv2.cvtColor(np.ascontiguousarray(img[:, :, :3]), code)
        mask = cv2.inRange(hsv, np.array(self.g('suit_hsv_low')), np.array(self.g('suit_hsv_high')))
        return float(mask.mean() / 255.0), dict(x=int(u0), y=int(v0), w=int(u1 - u0), h=int(v1 - v0))

    # ------------------------------------------------------------------ tracking
    def on_cloud(self, msg):
        cands = self.candidates(msg)
        if cands is None:
            return
        now = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        scored = []
        for c in cands:
            s, box = self.colour_score(c, now)
            scored.append((c, s, box))
        g = self.g
        chosen = None
        if self.track is not None:
            dt = max(0.0, now - self.track['t'])
            px, py = self.track['x'] + self.track['vx'] * dt, self.track['y'] + self.track['vy'] * dt
            best = None
            for c, s, box in scored:
                d = math.hypot(c['x'] - px, c['y'] - py)
                if d <= g('gate_m') + 1.5 * dt and (best is None or d < best[0]):
                    best = (d, c, s, box)
            if best is not None:
                _, c, s, box = best
                if s is not None and s < g('min_colour_score') * 0.25 and box is not None:
                    self.track['bad_colour'] = self.track.get('bad_colour', 0) + 1
                else:
                    self.track['bad_colour'] = 0
                if self.track['bad_colour'] < 5:
                    chosen = (c, s, box)
        if chosen is None:
            coloured = [x for x in scored if x[1] is not None and x[1] >= g('min_colour_score')]
            if coloured:
                chosen = max(coloured, key=lambda x: x[1])
                if self.track is None or chosen is not None:
                    self.track = dict(x=chosen[0]['x'], y=chosen[0]['y'], vx=0.0, vy=0.0, t=now,
                                      last_seen=now, last_colour=now, bad_colour=0)
        if chosen is not None:
            c, s, box = chosen
            dt = now - self.track['t']
            if dt > 1e-3:
                a = 0.4
                self.track['vx'] = (1 - a) * self.track['vx'] + a * (c['x'] - self.track['x']) / dt
                self.track['vy'] = (1 - a) * self.track['vy'] + a * (c['y'] - self.track['y']) / dt
            self.track.update(x=c['x'], y=c['y'], t=now, last_seen=now)
            if s is not None and s >= g('min_colour_score'):
                self.track['last_colour'] = now
            if box is not None and s is not None and s >= g('min_colour_score') * 0.5:
                self.box_pub.publish(String(data=json.dumps(dict(box, stamp=now))))
        elif self.track is not None and now - self.track['last_seen'] > g('lost_after_s'):
            self.track = None

        if self.track is not None and self.track['last_seen'] == now:
            out = PoseStamped()
            out.header.frame_id = g('odom_frame')
            out.header.stamp = msg.header.stamp
            out.pose.position.x, out.pose.position.y = self.track['x'], self.track['y']
            out.pose.orientation.w = 1.0
            self.pose_pub.publish(out)
            status = (f'tracking (colour {now - self.track["last_colour"]:.1f} s ago, '
                      f'{len(cands)} candidates)')
        elif self.track is not None:
            status = f'coasting ({now - self.track["last_seen"]:.1f} s without a match)'
        else:
            status = f'lost ({len(cands)} person-sized candidates, none in the suit colour)'
        self.status_pub.publish(String(data=status))
        if status.split()[0] != (self.last_status or '').split(' ')[0]:
            self.get_logger().info(f'astronaut: {status}')
        self.last_status = status
        self.publish_markers(scored, msg.header.stamp)

    def publish_markers(self, scored, stamp):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, (c, s, _) in enumerate(scored):
            mk = Marker()
            mk.header.frame_id = self.g('odom_frame')
            mk.header.stamp = stamp
            mk.ns, mk.id, mk.type = 'candidates', i, Marker.CYLINDER
            mk.pose.position.x, mk.pose.position.y = c['x'], c['y']
            mk.pose.position.z = (c['z0'] + c['z1']) / 2
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = 0.5
            mk.scale.z = c['z1'] - c['z0']
            ours = (self.track is not None and abs(c['x'] - self.track['x']) < 1e-6
                    and abs(c['y'] - self.track['y']) < 1e-6)
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = (0.2, 1.0, 0.2, 0.8) if ours else (0.6, 0.6, 0.6, 0.5)
            arr.markers.append(mk)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = AstronautTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
