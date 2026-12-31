"""Turn the simulated K552's key movements into typed text, like a real keyboard.

Gazebo moves each key on its spring; this node watches the key positions
(/keyboard/joint_states, bridged from Gazebo) and does what the keyboard and
the computer behind it would do:

- A key registers when pushed past its actuation point (2.0 mm for the red
  switch) and must come back above its release point (1.6 mm) before it can
  register again.
- No auto-repeat by default: the competition keyboard is set up so a held key types
  once (Q&A Equipment Servicing Q3). Set repeat_delay_s > 0 (e.g. 0.5) to make a held
  key repeat repeat_rate_hz times a second after that delay, as a normal computer
  would.
- Shift and Caps Lock work. Backspace deletes. Enter starts a new line. Other
  keys (Esc, F-keys, arrows, Ctrl, ...) are reported but type nothing.

The text is published on /keyboard/text, and each key going down or up on
/keyboard/events ("down a", "up a"). /keyboard/clear (std_msgs/Empty) empties
the text, e.g. between attempts.

The text is also drawn on the simulated e-ink display, one small model per
character, after refresh_s (e-ink is slow to update), so a camera can read it.

Everything about the keyboard comes from config/keyboard_k552.yaml, written by
tools/make_equipment_world.py.
"""
import os
import threading

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
import yaml

MODIFIERS = {'lshift', 'rshift', 'lctrl', 'rctrl', 'lalt', 'ralt', 'lwin', 'fn', 'menu'}


class KeyboardSim(Node):

    def __init__(self):
        super().__init__('keyboard_sim')
        default = os.path.join(get_package_share_directory('tros_sldworks_pkg'),
                               'config', 'keyboard_k552.yaml')
        self.declare_parameter('layout_file', default)
        self.declare_parameter('world', 'equipment_servicing')
        self.declare_parameter('repeat_delay_s', 0.0)    # 0: no auto-repeat (as at URC)
        self.declare_parameter('repeat_rate_hz', 30.0)
        self.declare_parameter('show_on_display', True)

        with open(self.get_parameter('layout_file').value) as f:
            self.layout = yaml.safe_load(f)
        self.keys = {k['joint']: k for k in self.layout['keys']}
        switch = self.layout['switch']
        self.actuate_m = switch['actuation_mm'] / 1000.0
        self.release_m = switch['release_mm'] / 1000.0
        self.repeat_delay = self.get_parameter('repeat_delay_s').value
        self.repeat_period = 1.0 / self.get_parameter('repeat_rate_hz').value

        self.down = set()            # key names currently registered as pressed
        self.caps = False
        self.text = ''
        self.repeat_key = None       # (name, time it went down, time of the last repeat)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.text_pub = self.create_publisher(String, '/keyboard/text', latched)
        self.event_pub = self.create_publisher(String, '/keyboard/events', 50)
        self.create_subscription(JointState, '/keyboard/joint_states', self._on_joints, 50)
        self.create_subscription(Empty, '/keyboard/clear', self._on_clear, 10)
        self.create_timer(0.01, self._on_tick)
        self.text_pub.publish(String(data=''))

        self.display = None
        if self.get_parameter('show_on_display').value:
            self.display = EinkDisplay(self.layout, self.get_parameter('world').value,
                                       self.get_logger())
        self.get_logger().info(
            f'{len(self.keys)} keys; registers at {switch["actuation_mm"]} mm, releases at '
            f'{switch["release_mm"]} mm; '
            + (f'auto-repeat after {self.repeat_delay} s' if self.repeat_delay > 0 else 'no auto-repeat'))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ keys
    def _on_joints(self, msg):
        for joint, position in zip(msg.name, msg.position):
            key = self.keys.get(joint)
            if key is None:
                continue
            name = key['name']
            if name not in self.down and position >= self.actuate_m:
                self.down.add(name)
                self.event_pub.publish(String(data=f'down {name}'))
                self._type(key)
                if key['char'] is not None:
                    self.repeat_key = [name, self.now(), None]
            elif name in self.down and position < self.release_m:
                self.down.discard(name)
                self.event_pub.publish(String(data=f'up {name}'))
                if self.repeat_key and self.repeat_key[0] == name:
                    self.repeat_key = None

    def _on_tick(self):
        if not self.repeat_key or self.repeat_delay <= 0:
            return
        name, since, last = self.repeat_key
        now = self.now()
        if now - since < self.repeat_delay:
            return
        if last is None or now - last >= self.repeat_period:
            self.repeat_key[2] = now
            self._type(next(k for k in self.layout['keys'] if k['name'] == name))

    def _type(self, key):
        name = key['name']
        if name == 'capslock':
            self.caps = not self.caps
            return
        if name in MODIFIERS or key['char'] is None:
            return
        if 'lctrl' in self.down or 'rctrl' in self.down or 'lalt' in self.down \
                or 'ralt' in self.down:
            return                                   # shortcuts type nothing
        if key['char'] == '\b':
            self.text = self.text[:-1]
        else:
            shift = 'lshift' in self.down or 'rshift' in self.down
            if key['char'].isalpha():
                shift ^= self.caps
            self.text += key['shift'] if shift else key['char']
        self.text_pub.publish(String(data=self.text))
        if self.display:
            self.display.show(self.text)

    def _on_clear(self, _msg):
        self.text = ''
        self.text_pub.publish(String(data=''))
        if self.display:
            self.display.show('')


class EinkDisplay:
    """Draws text on the simulated display by adding one model per character."""

    def __init__(self, layout, world, logger):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.entity_pb2 import Entity
        from gz.transport13 import Node as GzNode
        self.types = (Boolean, EntityFactory, Entity)
        self.gz = GzNode()
        self.world = world
        self.log = logger
        d = layout['display']
        pose = layout['keyboard_pose_world']
        self.rot = Rotation.from_euler('xyz', pose['rpy'])
        self.pos = np.array(pose['position'])
        self.rpy = pose['rpy']
        self.cols, self.rows = d['columns'], d['rows']
        self.char_w, self.char_h = d['char_size_m']
        self.line = self.char_h * d['line_spacing']
        self.first = np.array(d['first_char_k'])
        self.uri = d['glyph_uri']
        self.refresh = d.get('refresh_s', 0.5)
        self.shown = {}               # (row, col) -> (model name, char)
        self.counter = 0
        self.wanted = ''
        self.timer = None
        self.lock = threading.Lock()

    def show(self, text):
        """Draw `text` after the e-ink refresh delay (later calls replace earlier)."""
        with self.lock:
            self.wanted = text
            if self.timer is None:
                self.timer = threading.Timer(self.refresh, self._refresh)
                self.timer.daemon = True
                self.timer.start()

    def _cells(self, text):
        lines = []
        for paragraph in text.split('\n'):
            lines += [paragraph[i:i + self.cols] for i in range(0, len(paragraph), self.cols)] \
                or ['']
        cells = {}
        for row, line in enumerate(lines[-self.rows:]):
            for col, ch in enumerate(line):
                if ch != ' ':
                    cells[(row, col)] = ch
        return cells

    def _refresh(self):
        with self.lock:
            text, self.timer = self.wanted, None
        Boolean, EntityFactory, Entity = self.types
        cells = self._cells(text)
        for cell, (model, ch) in list(self.shown.items()):
            if cells.get(cell) != ch:
                request = Entity(name=model, type=Entity.MODEL)
                self.gz.request(f'/world/{self.world}/remove', request, Entity, Boolean, 2000)
                del self.shown[cell]
        for (row, col), ch in cells.items():
            if (row, col) in self.shown or not (33 <= ord(ch) < 127):
                continue
            self.counter += 1
            model = f'eink_char_{self.counter}'
            p = self.rot.apply(self.first + [col * self.char_w, -row * self.line, 0]) + self.pos
            sdf = (f'<sdf version="1.8"><model name="{model}"><static>true</static>'
                   f'<pose>{p[0]:.5f} {p[1]:.5f} {p[2]:.5f} {self.rpy[0]:.6f} '
                   f'{self.rpy[1]:.6f} {self.rpy[2]:.6f}</pose><link name="l">'
                   '<visual name="v"><geometry><plane><normal>0 0 1</normal>'
                   f'<size>{self.char_w:.5f} {self.char_h:.5f}</size></plane></geometry>'
                   '<material><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr>'
                   f'<metal><albedo_map>{self.uri % ord(ch)}</albedo_map><metalness>0'
                   '</metalness><roughness>1</roughness></metal></pbr></material></visual>'
                   '</link></model></sdf>')
            ok, _ = self.gz.request(f'/world/{self.world}/create', EntityFactory(sdf=sdf),
                                    EntityFactory, Boolean, 2000)
            if ok:
                self.shown[(row, col)] = (model, ch)
            else:
                self.log.warn(f'could not draw "{ch}" on the display')


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
