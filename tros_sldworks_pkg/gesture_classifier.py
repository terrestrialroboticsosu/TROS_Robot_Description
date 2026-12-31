"""Astronaut gesture classifier: body keypoints over time -> commands. No ROS (see
test/test_gesture_classifier.py; the ROS wrapper is gesture_recognizer.py).

The five gestures (arm and torso only, rules Q&A Autonomy Q11), chosen so that standing,
walking or handling things can never look like one: every gesture has both wrists at or
above the shoulders, the poses must be held, and the beckon must be repeated.

    follow   two-arm overhead beckon: arms straight up, pulled down to the chest, up again,
             at least 3 times
    stay     T: both arms straight out to the sides at shoulder height, held
    come     Y: both arms straight up and apart, held
    fetch    L: one arm straight up, the other straight out to the side, held
    give     X: forearms crossed above the head, held

Input per frame: 2D image keypoints (COCO names: left_shoulder, right_shoulder, left_elbow,
right_elbow, left_wrist, right_wrist, left_hip, right_hip), each (x, y, confidence) with
y pointing down as in an image. Everything is measured in shoulder widths, so the distance
to the astronaut does not matter.

Per frame the classifier works out which pose the body is in (pose_of). A command fires when:
- a held pose (T, Y, L, X) fills at least hold_fraction (85%) of the last hold_s seconds, or
- the beckon's up-down cycle is seen at least beckon_cycles times within beckon_window_s;
then nothing fires again until the body has left the pose and refractory_s has passed.
An unexpected command (not the next one in the rules' order, Q13) needs a longer hold.
The astronaut must face the camera (shoulders at least min_facing of the torso height wide),
otherwise frames count as no pose.
"""
from collections import deque
from dataclasses import dataclass
import math

GESTURE_COMMAND = {'beckon': 'follow', 'T': 'stay', 'Y': 'come', 'L': 'fetch', 'X': 'give'}
COMMAND_ORDER = ('follow', 'stay', 'fetch', 'come', 'give')       # rules order (Q&A Q13)
NEEDED = ('left_shoulder', 'right_shoulder', 'left_elbow', 'right_elbow',
          'left_wrist', 'right_wrist', 'left_hip', 'right_hip')


@dataclass
class Params:
    min_confidence: float = 0.3
    min_facing: float = 0.45          # shoulder width / torso height (side-on is ~0.15)
    hold_s: float = 2.0
    hold_fraction: float = 0.85
    unexpected_hold_s: float = 3.0    # for a command that is not the expected next one
    beckon_window_s: float = 4.0
    beckon_cycles: int = 3
    beckon_high: float = 0.9          # wrist height above the shoulders, shoulder widths
    beckon_low: float = 0.2
    refractory_s: float = 3.0


def _v(p):
    return p[0], -p[1]                 # image y down -> up


def arm_features(shoulder, elbow, wrist, width):
    """Elevation (0 = hanging down, 90 = out sideways, 180 = straight up), elbow angle
    (180 = straight), wrist height above the shoulder (shoulder widths)."""
    sx, sy = _v(shoulder)
    ex, ey = _v(elbow)
    wx, wy = _v(wrist)
    elevation = math.degrees(math.atan2(abs(wx - sx), -(wy - sy)))
    a = (sx - ex, sy - ey)
    b = (wx - ex, wy - ey)
    na, nb = math.hypot(*a), math.hypot(*b)
    elbow_angle = 180.0 if na * nb == 0 else math.degrees(
        math.acos(max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / (na * nb)))))
    return elevation, elbow_angle, (wy - sy) / width


def pose_of(kp, params=Params()):
    """Pose in one frame: 'T', 'Y', 'L', 'X', 'up', 'down' (for the beckon), None
    (ordinary / not facing / keypoints missing). Also returns the mean wrist height."""
    if any(n not in kp or kp[n][2] < params.min_confidence for n in NEEDED):
        return None, None
    ls, rs = kp['left_shoulder'], kp['right_shoulder']
    width = math.hypot(ls[0] - rs[0], ls[1] - rs[1])
    mid_s = ((ls[0] + rs[0]) / 2, (ls[1] + rs[1]) / 2)
    mid_h = ((kp['left_hip'][0] + kp['right_hip'][0]) / 2, (kp['left_hip'][1] + kp['right_hip'][1]) / 2)
    torso = math.hypot(mid_s[0] - mid_h[0], mid_s[1] - mid_h[1])
    if torso <= 0 or width / torso < params.min_facing:
        return None, None
    le, lb, lh = arm_features(ls, kp['left_elbow'], kp['left_wrist'], width)
    re, rb, rh = arm_features(rs, kp['right_elbow'], kp['right_wrist'], width)
    lw, rw = kp['left_wrist'], kp['right_wrist']
    sep = math.hypot(lw[0] - rw[0], lw[1] - rw[1]) / width
    height = (lh + rh) / 2

    def out(e, b, h):
        return 65 <= e <= 115 and b >= 140 and -0.5 <= h <= 0.5

    def up(e, b, h):
        return e >= 140 and b >= 130 and h >= 1.0

    if out(le, lb, lh) and out(re, rb, rh) and sep >= 2.5:
        return 'T', height
    if up(le, lb, lh) and up(re, rb, rh) and sep >= 0.9:
        return 'Y', height
    if (up(le, lb, lh) and out(re, rb, rh)) or (up(re, rb, rh) and out(le, lb, lh)):
        return 'L', height
    if lh >= 0.5 and rh >= 0.5 and sep <= 0.6 and min(lb, rb) <= 150:
        return 'X', height
    if lh >= params.beckon_high and rh >= params.beckon_high:
        return 'up', height
    if lh <= params.beckon_low and rh <= params.beckon_low and lh >= -1.2 and rh >= -1.2 \
            and min(lb, rb) <= 120:
        return 'down', height          # hands pulled in to the chest, elbows bent
    return None, height


class GestureClassifier:

    def __init__(self, params=None):
        self.p = params or Params()
        self.frames = deque()          # (t, pose)
        self.last_fire = -1e9
        self.armed = True              # False until the body leaves the last gesture
        self.last_command = None

    def expected(self):
        if self.last_command not in COMMAND_ORDER:
            return COMMAND_ORDER[0]
        i = COMMAND_ORDER.index(self.last_command)
        return COMMAND_ORDER[min(i + 1, len(COMMAND_ORDER) - 1)]

    def update(self, t, keypoints):
        """Add a frame (t in seconds). Returns a command ('follow', ...) or None."""
        pose, _ = pose_of(keypoints, self.p) if keypoints else (None, None)
        self.frames.append((t, pose))
        horizon = max(self.p.beckon_window_s, self.p.unexpected_hold_s) + 0.5
        while self.frames and self.frames[0][0] < t - horizon:
            self.frames.popleft()
        if not self.armed:
            recent = [p for tt, p in self.frames if tt >= t - 0.5]
            if recent and all(p not in ('T', 'Y', 'L', 'X', 'up') for p in recent):
                self.armed = True
        if not self.armed or t - self.last_fire < self.p.refractory_s:
            return None
        gesture = self._held(t) or self._beckon(t)
        if gesture is None:
            return None
        command = GESTURE_COMMAND[gesture]
        self.last_fire, self.armed, self.last_command = t, False, command
        return command

    def _held(self, t):
        for gesture in ('T', 'Y', 'L', 'X'):
            hold = self.p.hold_s if GESTURE_COMMAND[gesture] == self.expected() else self.p.unexpected_hold_s
            window = [p for tt, p in self.frames if tt >= t - hold]
            span = t - next((tt for tt, _ in self.frames if tt >= t - hold), t)
            if span >= 0.9 * hold and len(window) >= 5 and \
                    sum(p == gesture for p in window) >= self.p.hold_fraction * len(window):
                return gesture
        return None

    def _beckon(self, t):
        """Count up -> down -> up cycles of both wrists within the window."""
        seq = [p for tt, p in self.frames if tt >= t - self.p.beckon_window_s and p in ('up', 'down', 'Y')]
        cycles, state = 0, None
        for p in seq:
            p = 'up' if p == 'Y' else p
            if state is None:
                state = p
            elif state == 'up' and p == 'down':
                state = 'down'
            elif state == 'down' and p == 'up':
                state = 'up'
                cycles += 1
        need = self.p.beckon_cycles if self.expected() == 'follow' else self.p.beckon_cycles + 1
        return 'beckon' if cycles >= need else None
