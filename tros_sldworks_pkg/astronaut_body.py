"""Body of the simulated astronaut: arm angles for each scripted motion, and where the joints
are. No ROS or Gazebo, so the tests can use it (test/test_gesture_classifier.py).

Arms move in the body's frontal plane (sideways and up), which is all the five gestures need.
Per arm: abduction a (0 = hanging down, 90 = straight out sideways, 180 = straight up) and
the elbow bend b towards the head; the forearm is at a + b from hanging. Body frame: x
forward, y to the astronaut's left, z up, origin at the feet.
"""
import math

SHOULDER_Y, SHOULDER_Z = 0.23, 1.40
HIP_Y, HIP_Z = 0.11, 0.88
UPPER_ARM, FOREARM = 0.30, 0.28

HANG = (8.0, 10.0)
GESTURES = ('beckon', 'T', 'Y', 'L', 'X')
OTHER_MOTIONS = ('idle', 'walk', 'wave', 'scratch', 'hips')


def arm_angles(motion, t):
    """((left a, b), (right a, b)) in degrees for a scripted motion at time t (s) into it."""
    if motion == 'T':
        return (90, 0), (90, 0)
    if motion == 'Y':
        return (165, 0), (165, 0)
    if motion == 'L':
        return (170, 0), (90, 0)
    if motion == 'X':
        return (160, 100), (160, 100)
    if motion == 'beckon':                       # arms up, pulled down to the chest, up again
        ph = (1 - math.cos(2 * math.pi * 0.7 * t)) / 2      # 0 = down at the chest, 1 = up
        arm = (40 + ph * 130, 120 * (1 - ph))
        return arm, arm
    if motion == 'wave':                         # waving one hand at someone
        return (150, 25 + 35 * math.sin(2 * math.pi * 1.2 * t)), HANG
    if motion == 'scratch':                      # hand on the helmet
        return (160, 130), HANG
    if motion == 'hips':                         # hands on hips
        return (35, 110), (35, 110)
    if motion == 'walk':
        s = 8 * math.sin(2 * math.pi * 0.9 * t)
        return (HANG[0] + s, HANG[1] + 10), (HANG[0] - s, HANG[1] + 10)
    return HANG, HANG


def arm_points(side, a, b):
    """Shoulder, elbow and wrist of one arm in the body frame. side: +1 left, -1 right."""
    ra, rf = math.radians(a), math.radians(a + b)
    shoulder = (0.0, side * SHOULDER_Y, SHOULDER_Z)
    elbow = (0.0, shoulder[1] + side * UPPER_ARM * math.sin(ra), shoulder[2] - UPPER_ARM * math.cos(ra))
    wrist = (0.0, elbow[1] + side * FOREARM * math.sin(rf), elbow[2] - FOREARM * math.cos(rf))
    return shoulder, elbow, wrist


def joints(left, right):
    """COCO-named 3D body points (body frame) for the given arm angles."""
    out = {}
    for side, name, (a, b) in ((1, 'left', left), (-1, 'right', right)):
        s, e, w = arm_points(side, a, b)
        out[f'{name}_shoulder'], out[f'{name}_elbow'], out[f'{name}_wrist'] = s, e, w
        out[f'{name}_hip'] = (0.0, side * HIP_Y, HIP_Z)
    out['nose'] = (0.12, 0.0, 1.60)
    return out


def segment_angles(left, right):
    """Rotation about the body x axis (rad) for each arm segment model, whose geometry hangs
    along -z from its origin at the joint: upper_l, fore_l, upper_r, fore_r."""
    (la, lb), (ra_, rb) = left, right
    return (math.radians(la), math.radians(la + lb), -math.radians(ra_), -math.radians(ra_ + rb))
