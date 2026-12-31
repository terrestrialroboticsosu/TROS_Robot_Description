"""What the robot state machine runs: one behaviour at a time, in a worker thread.

Each behaviour returns ('DONE', result), ('FAILED', reason) or ('LOST', None) and stops
early when cancelled. Driving goes to cmd_vel_nav (through Nav2's velocity smoother),
like the route mission.

    route_prepare       stow the arm, wait for Nav2, load the mission and route
    route_target        drive to a post and do the tag approach (gps_mission)
    route_return        retrace the driven path, or drive to the mission start
    goto_gnss           drive to a lat/lon point
    hold                stay still (Stay!, waiting for a command, stopped by itself)
    follow              keep follow_distance_m from the astronaut until cancelled
    come                drive to the astronaut and stop within come_distance_m
    watch_astronaut     wait facing the astronaut, backing off to watch_distance_m (move=True)
    search_astronaut    turn on the spot until the astronaut is seen again
    search_area         sweep an area in lanes until /search/found reports the object
    arm_pose            move the arm to a named MoveIt pose (config/moveit/tros_rover.srdf)
    panorama            turn on the spot, saving a frame and the compass heading per step
    site_record         average the GPS (lat, lon, elevation, accuracy), save a close-up
    pick, place         pick up / put down an object with the arm  (not implemented yet)
    typing_locate,      find the keyboard, type the launch key     (not implemented yet)
    type_text
    sample, analyse,    dig a sub-surface sample, run the assays,  (not implemented yet:
    cache_seal          seal the cache                              depend on the hardware)

Saved data (panoramas, site records) goes under data_dir (default ~/urc_data).

The astronaut's position comes from /astronaut/pose (geometry_msgs/PoseStamped, any
frame with a TF path to odom), which the person tracker is to publish. If it is older
than astronaut_timeout_s the astronaut counts as lost.
"""
import json
import math
import os
import threading
import time

from geographic_msgs.msg import GeoPose
from nav2_simple_commander.robot_navigator import TaskResult
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.duration import Duration
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped with tf2)
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import String
import tf2_ros

from tros_sldworks_pkg.arm_pose import move_to_named_pose
from tros_sldworks_pkg.gps_mission import EARTH_RADIUS_M, Mission


class Behaviours:

    def __init__(self, post_result):
        """post_result(id, event, value) is called from the worker thread with the outcome."""
        self.post_result = post_result
        self.tk = Mission(node_name='robot_behaviours')     # driving, Nav2, tags, TF
        p = self.tk.declare_parameter
        p('follow_distance_m', 2.0)       # rule: stop within 3 m of the astronaut
        p('come_distance_m', 2.0)
        p('watch_distance_m', 3.5)        # astronaut fully in the chassis camera, arms raised (camera ~0.8 m up)
        p('astronaut_timeout_s', 2.0)
        p('max_speed', 0.8)
        p('data_dir', os.path.expanduser('~/urc_data'))
        p('panorama_image_topic', '/chassis_camera/image_raw')
        p('closeup_image_topic', '/arm_camera/image_raw')
        p('search_lane_m', 8.0)           # about the range the cameras can spot an object at
        self.astronaut = None             # (PoseStamped, receive time)
        self.tk.create_subscription(PoseStamped, '/astronaut/pose', self._on_astronaut, 10)
        self.found = None                 # (object name, time) from a detector
        self.tk.create_subscription(String, '/search/found', self._on_found, 10)
        self.fix = []                     # recent NavSatFix messages
        self.tk.create_subscription(NavSatFix, '/gps/fix', self._on_fix, 10)
        self.images = {}
        for topic in {self.param('panorama_image_topic'), self.param('closeup_image_topic')}:
            self.tk.create_subscription(Image, topic, lambda m, t=topic: self.images.__setitem__(t, m), 2)
        self.thread = None
        self.current = None
        self.lock = threading.Lock()

    def param(self, name):
        return self.tk.get_parameter(name).value

    # ------------------------------------------------------------------ control
    def start(self, bid, name, args):
        self.cancel()
        fn = getattr(self, f'b_{name}', None)
        if fn is None:
            self.post_result(bid, 'FAILED', f'no behaviour "{name}"')
            return

        def run():
            try:
                event, value = fn(**args)
            except Exception as e:      # a behaviour crashing must not take the node down
                event, value = 'FAILED', f'{name} crashed: {e}'
            self.tk.drive(0, 0)
            if not self.tk.aborted():
                self.post_result(bid, event, value)

        with self.lock:
            self.tk._abort.clear()
            self.current = (bid, name)
            self.thread = threading.Thread(target=run, name=f'behaviour-{name}', daemon=True)
            self.thread.start()

    def cancel(self):
        with self.lock:
            thread, self.thread = self.thread, None
        if thread is not None and thread.is_alive():
            self.tk.abort()
            thread.join(timeout=10.0)
        self.tk.drive(0, 0)

    def shutdown(self):
        self.cancel()
        self.tk.destroy_node()

    # ------------------------------------------------------------------ helpers
    def _on_astronaut(self, msg):
        self.astronaut = (msg, self.tk.get_clock().now())

    def _on_found(self, msg):
        self.found = (msg.data.strip(), time.monotonic())

    def _on_fix(self, msg):
        self.fix.append(msg)
        del self.fix[:-200]

    def save_image(self, topic, path):
        """Save the newest frame from topic as PNG. Returns the path or None."""
        import cv2
        self.images.pop(topic, None)
        end = time.monotonic() + 5.0
        while not self.tk.aborted() and topic not in self.images and time.monotonic() < end:
            self.spin()
        m = self.images.get(topic)
        if m is None:
            return None
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        if m.encoding == 'rgb8':
            a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        cv2.imwrite(path, a)
        return path

    def heading_deg(self):
        """Compass heading (0 = north, 90 = east) from the rover's yaw (ENU, 0 = east)."""
        return (90.0 - math.degrees(self.tk.local_pose[2])) % 360.0

    def astronaut_xy(self):
        """Astronaut (x, y) in odom, or None if not seen recently."""
        if self.astronaut is None:
            return None
        msg, stamp = self.astronaut
        if (self.tk.get_clock().now() - stamp).nanoseconds * 1e-9 > self.param('astronaut_timeout_s'):
            return None
        odom = self.tk.get_parameter('odom_frame').value
        if msg.header.frame_id != odom:
            # Newest transform rather than the message's stamp: a walking person barely moves
            # in the gap, and the tracker's clock may not match TF's (e.g. sim time).
            latest = PoseStamped()
            latest.header.frame_id = msg.header.frame_id
            latest.pose = msg.pose
            try:
                msg = self.tk.tf_buffer.transform(latest, odom, timeout=Duration(seconds=0.1))
            except tf2_ros.TransformException:
                return None
        p = msg
        return p.pose.position.x, p.pose.position.y

    def spin(self):
        rclpy.spin_once(self.tk, timeout_sec=0.05)

    def steer_to(self, xy, keep):
        """One control step towards xy, stopping `keep` metres short. Returns the distance."""
        x, y, yaw = self.tk.local_pose
        dx, dy = xy[0] - x, xy[1] - y
        dist = math.hypot(dx, dy)
        error = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
        if dist <= keep:
            self.tk.drive(0.0, 0.0 if abs(error) < 0.3 else 0.5 * math.copysign(1, error))
        elif abs(error) > 0.6:
            self.tk.drive(0.0, 0.6 * math.copysign(1, error))
        else:
            v = min(self.param('max_speed'), 0.6 * (dist - keep))
            self.tk.drive(max(0.1, v), 1.5 * error)
        return dist

    def _ready(self):
        while not self.tk.aborted() and self.tk.local_pose is None:
            self.spin()
        return not self.tk.aborted()

    # ------------------------------------------------------------------ behaviours
    def b_route_prepare(self):
        self.tk.stow()
        return 'DONE', self.tk.setup()

    def b_route_target(self, index):
        if self.tk.route is None:
            self.tk.setup()
        ok, message = self.tk.go_to_target(index)
        return ('DONE', message) if ok else ('FAILED', message)

    def b_route_return(self, kind):
        ok, message = self.tk.return_along(kind)
        return ('DONE', message) if ok else ('FAILED', message)

    def b_goto_gnss(self, point, radius=1.0, stop_short_m=0.0):
        """Drive to a lat/lon point; with stop_short_m, stop that far before it (e.g. 2 m
        before the astronaut standing on the point, inside the rules' 3 m)."""
        if point is None:
            return 'FAILED', 'no point given'
        self.tk.waitUntilNav2Active(localizer='robot_localization')
        goal = GeoPose()
        goal.position.latitude, goal.position.longitude = float(point[0]), float(point[1])
        goal.orientation.w = 1.0
        target = self.tk.to_map(*point) if stop_short_m > 0 else None
        close = (lambda: self.tk.odom is not None and target is not None             # noqa: E731
                 and math.hypot(target[0] - self.tk.odom.x, target[1] - self.tk.odom.y) <= stop_short_m)
        self.tk.followGpsWaypoints([goal])
        if not self.tk._wait_task(stop_when=close if stop_short_m > 0 else None):
            if close():
                dist = math.hypot(target[0] - self.tk.odom.x, target[1] - self.tk.odom.y)
                return 'DONE', f'{dist:.1f} m from the point'
            return 'FAILED', 'cancelled'
        result = self.tk.getResult()
        dist = self.tk.estimated_distance_to(*point) if self.tk.from_ll.service_is_ready() else None
        if result != TaskResult.SUCCEEDED:
            return 'FAILED', (f'Nav2 ended with {result.name}, '
                              f'{"?" if dist is None else f"{dist:.1f}"} m from the point')
        if dist is not None and dist > radius:
            return 'FAILED', f'stopped {dist:.1f} m from the point'
        return 'DONE', f'at the point ({"?" if dist is None else f"{dist:.1f}"} m by GPS)'

    def b_hold(self):
        while not self.tk.aborted():
            self.tk.drive(0, 0)
            self.spin()
        return 'DONE', None

    def b_watch_astronaut(self, move=True):
        """Wait for a command watching the astronaut: keep facing them, and (move) back off
        to watch_distance_m if closer, so gestures with raised arms stay in the camera.
        Never gives up: if the astronaut is out of sight it just holds still."""
        if not self._ready():
            return 'FAILED', 'cancelled'
        keep = self.param('watch_distance_m')
        while not self.tk.aborted():
            self.spin()
            xy = self.astronaut_xy()
            if xy is None:
                self.tk.drive(0, 0)
                continue
            x, y, yaw = self.tk.local_pose
            dist = math.hypot(xy[0] - x, xy[1] - y)
            error = math.remainder(math.atan2(xy[1] - y, xy[0] - x) - yaw, 2 * math.pi)
            turn = 0.0 if abs(error) < 0.15 else max(-0.5, min(0.5, 1.2 * error))
            back = -0.3 if move and dist < keep - 0.4 and abs(error) < 0.5 else 0.0
            self.tk.drive(back, turn)
        self.tk.drive(0, 0)
        return 'DONE', None

    def b_follow(self):
        if not self._ready():
            return 'FAILED', 'cancelled'
        while not self.tk.aborted():
            self.spin()
            xy = self.astronaut_xy()
            if xy is None:
                return 'LOST', None
            self.steer_to(xy, self.param('follow_distance_m'))
        return 'DONE', None

    def b_come(self):
        if not self._ready():
            return 'FAILED', 'cancelled'
        while not self.tk.aborted():
            self.spin()
            xy = self.astronaut_xy()
            if xy is None:
                return 'LOST', None
            if self.steer_to(xy, self.param('come_distance_m')) <= self.param('come_distance_m'):
                self.tk.drive(0, 0)
                return 'DONE', 'at the astronaut'
        return 'FAILED', 'cancelled'

    def b_search_astronaut(self, max_turn=2 * math.pi):
        if not self._ready():
            return 'FAILED', 'cancelled'
        turned, last = 0.0, self.tk.local_pose[2]
        while not self.tk.aborted() and turned < max_turn:
            self.spin()
            xy = self.astronaut_xy()
            if xy is not None:
                return self.face(xy)
            yaw = self.tk.local_pose[2]
            turned += abs(math.remainder(yaw - last, 2 * math.pi))
            last = yaw
            self.tk.drive(0.0, 0.4)
        return 'FAILED', 'astronaut not seen after a full turn'

    def face(self, xy, timeout_s=15.0):
        """Turn on the spot to face xy (the astronaut, kept up to date)."""
        end = time.monotonic() + timeout_s
        while not self.tk.aborted() and time.monotonic() < end:
            self.spin()
            xy = self.astronaut_xy() or xy
            x, y, yaw = self.tk.local_pose
            error = math.remainder(math.atan2(xy[1] - y, xy[0] - x) - yaw, 2 * math.pi)
            if abs(error) < 0.12:
                self.tk.drive(0, 0)
                return 'DONE', f'facing the astronaut, {math.hypot(xy[0] - x, xy[1] - y):.1f} m away'
            self.tk.drive(0.0, max(0.25, min(0.6, abs(error))) * math.copysign(1, error))
        self.tk.drive(0, 0)
        return 'DONE', 'astronaut seen'

    def b_search_area(self, point, radius=15.0, object=''):
        """Lanes across a square of side 2*radius around point, watching /search/found."""
        self.tk.waitUntilNav2Active(localizer='robot_localization')
        lat0, lon0 = float(point[0]), float(point[1])
        lane, r = self.param('search_lane_m'), float(radius)
        goals, east, flip = [], -r, False
        while east <= r + 1e-6:
            for north in ((r, -r) if flip else (-r, r)):
                goal = GeoPose()
                goal.position.latitude = lat0 + math.degrees(north / EARTH_RADIUS_M)
                goal.position.longitude = lon0 + math.degrees(
                    east / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
                goal.orientation.w = 1.0
                goals.append(goal)
            east += lane
            flip = not flip
        self.found = None
        start = time.monotonic()
        wanted = lambda: (self.found is not None and self.found[1] >= start      # noqa: E731
                          and (not object or self.found[0] == object))
        self.tk.followGpsWaypoints(goals)
        if not self.tk._wait_task(stop_when=wanted):
            if wanted():
                return 'FOUND', self.found[0]
            return 'FAILED', 'cancelled'
        return 'DONE', f'searched {len(goals) // 2} lanes'

    def b_arm_pose(self, pose):
        ok, message = move_to_named_pose(self.tk, pose)
        return ('DONE', message) if ok else ('FAILED', message)

    def b_panorama(self, site='site', steps=8):
        """Turn on the spot in `steps` stops, saving a frame and its compass heading at each."""
        if not self._ready():
            return 'FAILED', 'cancelled'
        folder = os.path.join(self.param('data_dir'), str(site), time.strftime('panorama_%H%M%S'))
        frames, step = [], 2 * math.pi / int(steps)
        for i in range(int(steps)):
            if self.tk.aborted():
                return 'FAILED', 'cancelled'
            self.tk.wait(1.0)                                # let the image settle
            heading = self.heading_deg()
            path = self.save_image(self.param('panorama_image_topic'),
                                   os.path.join(folder, f'{i:02d}_heading_{heading:03.0f}.png'))
            if path is None:
                return 'FAILED', 'no camera image'
            frames.append({'file': os.path.basename(path), 'heading_deg': round(heading, 1)})
            start = self.tk.local_pose[2]
            while not self.tk.aborted() and abs(math.remainder(self.tk.local_pose[2] - start,
                                                              2 * math.pi)) < step:
                self.tk.drive(0.0, 0.4)
                self.spin()
            self.tk.drive(0, 0)
        with open(os.path.join(folder, 'panorama.json'), 'w') as f:
            json.dump({'site': site, 'frames': frames,
                       'note': 'stitch, and mark N/E/S/W and a scale for the judges (1.b.iii)'},
                      f, indent=1)
        return 'DONE', f'{len(frames)} frames in {folder}'

    def b_site_record(self, name='site', seconds=5.0):
        """Average the GPS fix and save it with its accuracy, plus a close-up photo."""
        self.fix = []
        end = time.monotonic() + float(seconds)
        while not self.tk.aborted() and time.monotonic() < end:
            self.spin()
        if not self.fix:
            return 'FAILED', 'no GPS fix'
        lat = float(np.mean([f.latitude for f in self.fix]))
        lon = float(np.mean([f.longitude for f in self.fix]))
        alt = float(np.mean([f.altitude for f in self.fix]))
        cov = self.fix[-1].position_covariance
        folder = os.path.join(self.param('data_dir'), str(name))
        photo = self.save_image(self.param('closeup_image_topic'),
                                os.path.join(folder, time.strftime('closeup_%H%M%S.png')))
        record = {'site': name, 'latitude': round(lat, 8), 'longitude': round(lon, 8),
                  'elevation_m': round(alt, 2),
                  'accuracy_horizontal_m': round(math.sqrt(max(cov[0], cov[4])), 3),
                  'accuracy_vertical_m': round(math.sqrt(cov[8]), 3),
                  'fix_status': int(self.fix[-1].status.status), 'samples': len(self.fix),
                  'datum': 'WGS 84', 'closeup': photo and os.path.basename(photo),
                  'time': time.strftime('%Y-%m-%d %H:%M:%S')}
        os.makedirs(folder, exist_ok=True)
        with open(os.path.join(folder, 'site.json'), 'w') as f:
            json.dump(record, f, indent=1)
        return 'DONE', (f'{name}: {lat:.7f}, {lon:.7f}, {alt:.1f} m, '
                        f'+-{record["accuracy_horizontal_m"]} m')

    def b_pick(self, object='', **_):
        return 'FAILED', f'not implemented yet: picking up "{object}" needs detection and a gripper interface'

    def b_place(self, object='', **_):
        return 'FAILED', f'not implemented yet: placing "{object}" needs a gripper interface'

    def b_sample(self, **_):
        return 'FAILED', 'not implemented yet: depends on the sampling hardware (>= 10 cm, >= 5 g)'

    def b_analyse(self, **_):
        return 'FAILED', 'not implemented yet: depends on the life-detection instruments'

    def b_cache_seal(self, **_):
        return 'FAILED', 'not implemented yet: depends on the cache mechanism'

    def b_typing_locate(self):
        return 'FAILED', 'not implemented yet: needs keyboard marker localisation'

    def b_type_text(self, text):
        return 'FAILED', 'not implemented yet: needs key pressing with MoveIt'
