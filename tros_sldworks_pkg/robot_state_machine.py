"""The rover's state machine node: runs robot_logic.RobotLogic and its behaviours.

    ros2 run tros_sldworks_pkg robot_state_machine --ros-args -p use_sim_time:=true

Operator commands (std_msgs/String on /robot/command), e.g. from the base station:

  Mission (any of the four):
    mission autonomy|equipment|delivery|astrobiology|none   choose; starts the setup phase
    mission start [MINUTES]      start the mission clock (default from the rules)
    mission end                  mission over
    check ITEM [done|attempted|todo|skipped]   tick a checklist item (see /robot/mission)
    intervention [NOTE]          someone touched the rover in the field (-20%, rule 3.e)

  Control:
    stop                         operator stop (counts as an operator signal)
    teleop                       hand control to the operator's driving
    continue                     end an arrival hold early
    return retrace|start         autonomous return along the driven path / to the C2 station
    return astronaut             Astronaut Assistance: drive back to the astronaut

  Autonomous tasks (only those allowed in the chosen mission):
    start route [reset]          Route-Finding; continues with the next post unless reset
    start astro [reset] [LAT LON]   Astronaut Assistance
    start typing KEY             Autonomous Typing of the launch key
    start goto LAT LON           drive to a GNSS point
    start search LAT LON RADIUS [OBJECT]   sweep an area until /search/found reports OBJECT
    start pick OBJECT / start place OBJECT  with the arm
    start arm POSE               named MoveIt pose
    start panorama [SITE]        panorama frames with headings (astrobiology)
    start site [NAME]            GNSS with elevation and accuracy, close-up photo
    start sample [DEPTH_CM]      sub-surface sample
    start analyse                on-board life detection
    start cache                  store and seal the sample

Astronaut commands (std_msgs/String on /astronaut/command), from whatever recognises them
(sign, voice, gesture or a device): "follow", "stay", "fetch", "come", "give", optionally
followed by the source, e.g. "follow gesture".

Faults (std_msgs/String on /robot/fault): any text; the rover stops itself.
Radio link: /mission/mode from rover_link containing "link lost" means the link is down.

Outputs:
    /robot/state           std_msgs/String  current state, e.g. "auto.route.goto"  (latched)
    /robot/mission         std_msgs/String  JSON: mission, phase, minutes, checklist (latched)
    /robot/led             std_msgs/String  off | blue | red | green_flash           (latched)
    /robot/status          std_msgs/String  what is happening, for the operators
    /mission/mode_request  std_msgs/String  stop | teleop | auto, for rover_link

The decisions and the rules behind them are in robot_logic.py and docs/STATE_MACHINE.md.
"""
import json
import os
import queue

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml

from tros_sldworks_pkg.robot_logic import ASTRO_COMMANDS, RobotLogic, Settings


class RobotStateMachine(Node):

    def __init__(self):
        super().__init__('robot_state_machine')
        p = self.declare_parameter
        default_file = os.path.join(
            get_package_share_directory('tros_sldworks_pkg'), 'config', 'mission_2027.yaml')
        p('mission_file', default_file)
        p('arrived_hold_s', 10.0)
        p('astro_arrived_hold_s', 3.0)
        p('stop_on_link_loss', False)
        p('route_retries', 1)
        p('astronaut_lat', 0.0)
        p('astronaut_lon', 0.0)
        p('c2_lat', 0.0)                   # C2 station / start, default: the route start
        p('c2_lon', 0.0)
        p('mission', 'none')               # mission to select at start-up
        p('has_drone', False)              # the team fields no drone
        g = lambda n: self.get_parameter(n).value     # noqa: E731

        try:
            with open(g('mission_file')) as f:
                layout = yaml.safe_load(f)
        except OSError:
            layout = {}

        def point(lat, lon, *path):
            if g(lat) or g(lon):
                return (g(lat), g(lon))
            try:
                d = layout
                for k in path:
                    d = d[k]
                return (d['lat'], d['lon'])
            except (KeyError, TypeError):
                return None
        astro = point('astronaut_lat', 'astronaut_lon', 'astronaut_assistance', 'astronaut_start')
        c2 = point('c2_lat', 'c2_lon', 'route_finding', 'start')
        self.logic = RobotLogic(Settings(
            arrived_hold_s=g('arrived_hold_s'), astro_arrived_hold_s=g('astro_arrived_hold_s'),
            stop_on_link_loss=g('stop_on_link_loss'), route_retries=g('route_retries'),
            astronaut_gnss=astro, c2_gnss=c2, has_drone=g('has_drone')))

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/robot/state', latched)
        self.mission_pub = self.create_publisher(String, '/robot/mission', latched)
        self.led_pub = self.create_publisher(String, '/robot/led', latched)
        self.status_pub = self.create_publisher(String, '/robot/status', 10)
        self.mode_pub = self.create_publisher(String, '/mission/mode_request', 10)
        self.create_subscription(String, '/robot/command', self.on_command, 10)
        self.create_subscription(String, '/astronaut/command', self.on_astronaut, 10)
        self.create_subscription(String, '/robot/fault', self.on_fault, 10)
        self.create_subscription(String, '/mission/mode', self.on_mode, 10)

        self.events = queue.Queue()      # everything goes through here, handled in order
        self.one_shots = {}
        from tros_sldworks_pkg.robot_behaviours import Behaviours
        self.behaviours = Behaviours(lambda bid, ev, val: self.events.put(
            (ev, {'id': bid, 'result' if ev in ('DONE', 'FOUND') else 'reason': val})))
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.publish_state)
        self.carry_out([('led', self.logic.led()), ('mode', self.logic.mode()),
                        ('mission', self.logic.summary())])
        if g('mission') != 'none':
            self.events.put(('MISSION', {'name': g('mission')}))
        self.publish_state()
        self.get_logger().info('Robot state machine ready: stopped (operator control)')

    # ------------------------------------------------------------------ inputs
    def on_command(self, msg):
        words = msg.data.strip().split()
        if not words:
            return
        cmd, rest = words[0].lower(), words[1:]
        try:
            event = self.parse(cmd, rest)
        except (ValueError, IndexError):
            event = None
        if event is None:
            self.say(f'cannot understand command "{msg.data}"')
        else:
            self.events.put(event)

    @staticmethod
    def parse(cmd, rest):
        """Operator command words -> (event, data), or None."""
        if cmd in ('stop', 'teleop', 'continue'):
            return cmd.upper(), {}
        if cmd == 'return' and rest:
            return 'RETURN', {'kind': rest[0].lower()}
        if cmd == 'mission' and rest:
            if rest[0] == 'start':
                return 'MISSION_START', {'minutes': float(rest[1])} if len(rest) > 1 else {}
            if rest[0] == 'end':
                return 'MISSION_END', {}
            return 'MISSION', {'name': rest[0].lower()}
        if cmd == 'check' and rest:
            return 'CHECK', {'item': rest[0], 'status': rest[1] if len(rest) > 1 else 'done'}
        if cmd == 'intervention':
            return 'INTERVENTION', {'note': ' '.join(rest)}
        if cmd != 'start' or not rest:
            return None
        task, args = rest[0].lower(), [a for a in rest[1:] if a != 'reset']
        d = {'task': task}
        if 'reset' in rest[1:]:
            d['reset'] = True
        if task in ('goto', 'astro') and len(args) >= 2:
            d['point'] = (float(args[0]), float(args[1]))
        elif task == 'search':
            d['point'] = (float(args[0]), float(args[1]))
            d['radius'] = float(args[2]) if len(args) > 2 else 15.0
            if len(args) > 3:
                d['object'] = args[3]
        elif task == 'typing' and args:
            d['text'] = args[0]
        elif task in ('pick', 'place') and args:
            d['object'] = args[0]
        elif task == 'arm' and args:
            d['pose'] = args[0]
        elif task == 'panorama' and args:
            d['site'] = args[0]
        elif task == 'site' and args:
            d['name'] = args[0]
        elif task == 'sample' and args:
            d['depth_cm'] = float(args[0])
        elif task == 'return' and args:
            d['kind'] = args[0]
        return 'START', d

    def on_astronaut(self, msg):
        words = msg.data.strip().lower().split()
        if words and words[0] in ASTRO_COMMANDS:
            self.events.put(('ASTRO_CMD', {'cmd': words[0],
                                           'source': words[1] if len(words) > 1 else '?'}))

    def on_fault(self, msg):
        self.events.put(('FAULT', {'reason': msg.data}))

    def on_mode(self, msg):
        lost = 'link lost' in msg.data
        if lost and self.logic.link_up:
            self.events.put(('LINK_LOST', {}))
        elif not lost and not self.logic.link_up:
            self.events.put(('LINK_UP', {}))

    # ------------------------------------------------------------------ processing
    def tick(self):
        while True:
            try:
                event, data = self.events.get_nowait()
            except queue.Empty:
                return
            before = self.logic.state
            actions = self.logic.handle(event, **data)
            self.carry_out(actions)
            if self.logic.state != before:
                self.publish_state()

    def carry_out(self, actions):
        for a in actions:
            kind = a[0]
            if kind == 'led':
                self.led_pub.publish(String(data=a[1]))
            elif kind == 'mode':
                self.mode_pub.publish(String(data=a[1]))
            elif kind == 'cancel':
                self.behaviours.cancel()
            elif kind == 'start':
                self.behaviours.start(a[1], a[2], a[3])
            elif kind == 'timer':
                self.start_timer(a[1], a[2])
            elif kind == 'say':
                self.say(a[1])
            elif kind == 'mission':
                self.mission_pub.publish(String(data=json.dumps(a[1])))

    def start_timer(self, name, seconds):
        old = self.one_shots.pop(name, None)
        if old is not None:
            old.cancel()

        def fire():
            t = self.one_shots.pop(name, None)
            if t is not None:
                t.cancel()
                self.events.put(('TIMEOUT', {'name': name}))
        self.one_shots[name] = self.create_timer(seconds, fire)

    def say(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def publish_state(self):
        self.state_pub.publish(String(data=self.logic.state))

    def destroy_node(self):
        self.behaviours.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotStateMachine()
    # Its own executor: the behaviours (Nav2 commander, MoveIt client) spin their node with
    # rclpy's default executor from the worker thread.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
