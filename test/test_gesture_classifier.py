"""Gesture classifier on synthetic keypoints: each gesture fires its command; everyday
motions (standing, walking, waving at someone, hands on hips, arms crossed, scratching the
helmet, one arm raised, a T seen side-on) fire nothing."""
import math
import random

from tros_sldworks_pkg.gesture_classifier import GestureClassifier, pose_of

FPS = 15


def keypoints(left, right, yaw_deg=0.0, px_per_m=120.0, noise_px=1.5, rng=None):
    """Image keypoints for a person facing the camera (turned yaw_deg away).
    left/right: (abduction deg: 0 down, 90 out, 180 up; elbow bend towards the head, deg)."""
    rng = rng or random.Random(0)
    pts = {}
    c = math.cos(math.radians(yaw_deg))

    def put(name, x, y):
        pts[name] = (640 + px_per_m * x * c + rng.gauss(0, noise_px),
                     900 - px_per_m * y + rng.gauss(0, noise_px), 0.9)
    for side, (a, b), sx in (('left', left, 1), ('right', right, -1)):
        shoulder = (0.21 * sx, 1.38)
        elbow = (shoulder[0] + 0.30 * sx * math.sin(math.radians(a)),
                 shoulder[1] - 0.30 * math.cos(math.radians(a)))
        f = a + b
        wrist = (elbow[0] + 0.28 * sx * math.sin(math.radians(f)),
                 elbow[1] - 0.28 * math.cos(math.radians(f)))
        put(f'{side}_shoulder', *shoulder)
        put(f'{side}_elbow', *elbow)
        put(f'{side}_wrist', *wrist)
        put(f'{side}_hip', 0.12 * sx, 0.9)
    return pts


POSES = {
    'T': ((90, 0), (90, 0)),
    'Y': ((165, 0), (165, 0)),
    'L': ((170, 0), (90, 0)),
    'X': ((150, 110), (150, 110)),
}


def run(frames, clf=None, **kw):
    """frames: list of (left, right) per frame at FPS. Returns the commands fired."""
    clf = clf or GestureClassifier()
    rng = random.Random(1)
    out = []
    for i, (l, r) in enumerate(frames):
        cmd = clf.update(i / FPS, keypoints(l, r, rng=rng, **kw))
        if cmd:
            out.append((round(i / FPS, 1), cmd))
    return out


def hold(pose, seconds):
    return [POSES[pose]] * int(seconds * FPS)


def rest(seconds):
    return [((8, 10), (8, 10))] * int(seconds * FPS)


def beckon(cycles, hz=0.7):
    frames = []
    for i in range(int(cycles / hz * FPS)):
        ph = (math.sin(2 * math.pi * hz * i / FPS) + 1) / 2          # 0 = down, 1 = up
        a = 40 + ph * 130
        b = 120 * (1 - ph)
        frames.append(((a, b), (a, b)))
    return frames


def test_static_poses_are_recognised_frame_by_frame():
    for name, (l, r) in POSES.items():
        assert pose_of(keypoints(l, r))[0] == name, name
    assert pose_of(keypoints((8, 10), (8, 10)))[0] is None


def test_each_held_gesture_fires_its_command():
    for pose, cmd in (('T', 'stay'), ('Y', 'come'), ('L', 'fetch'), ('X', 'give')):
        clf = GestureClassifier()
        clf.last_command = {'stay': 'follow', 'come': 'fetch', 'fetch': 'stay', 'give': 'come'}[cmd]
        fired = run(rest(1) + hold(pose, 2.6) + rest(1), clf)
        assert [c for _, c in fired] == [cmd], (pose, fired)


def test_beckon_fires_follow():
    fired = run(rest(1) + beckon(4) + rest(1))
    assert [c for _, c in fired] == ['follow'], fired


def test_two_beckon_cycles_are_not_enough():
    assert run(rest(1) + beckon(1.8) + rest(2)) == []


def test_a_short_pose_does_not_fire():
    clf = GestureClassifier()
    clf.last_command = 'follow'
    assert run(rest(1) + hold('T', 1.0) + rest(2), clf) == []


def test_unexpected_command_needs_a_longer_hold():
    clf = GestureClassifier()                      # expecting follow; Y means come
    assert run(rest(1) + hold('Y', 2.4) + rest(1), clf) == []
    clf = GestureClassifier()
    assert [c for _, c in run(rest(1) + hold('Y', 3.4) + rest(1), clf)] == ['come']


def test_holding_a_pose_fires_once():
    clf = GestureClassifier()
    clf.last_command = 'follow'
    assert [c for _, c in run(hold('T', 10), clf)] == ['stay']


def test_full_sequence_in_rules_order():
    frames = (rest(1) + beckon(4) + rest(4) + hold('T', 2.5) + rest(4) + hold('L', 2.5) + rest(4)
              + hold('Y', 2.5) + rest(4) + hold('X', 2.5) + rest(2))
    assert [c for _, c in run(frames)] == ['follow', 'stay', 'fetch', 'come', 'give']


def test_everyday_motions_fire_nothing():
    rng = random.Random(3)
    frames = []
    frames += rest(5)                                                       # standing
    frames += [((8 + 12 * math.sin(i / 3), 20), (8 - 12 * math.sin(i / 3), 20))
               for i in range(int(8 * FPS))]                               # walking arm swing
    frames += [((150, 20 + 40 * math.sin(i / 2)), (8, 10))
               for i in range(int(6 * FPS))]                               # waving one arm
    frames += [((35, 110), (35, 110))] * int(5 * FPS)                       # hands on hips
    frames += [((25, 150), (25, 150))] * int(5 * FPS)                       # arms crossed (chest)
    frames += [((160, 130), (8, 10))] * int(5 * FPS)                        # scratching helmet
    frames += [((175, 0), (10, 10))] * int(5 * FPS)                         # one arm up
    frames += [((100 + rng.uniform(-30, 30), rng.uniform(0, 90)), (60, 60))
               for _ in range(int(6 * FPS))]                               # fiddling, one arm
    assert run(frames) == []


def test_side_on_view_is_ignored():
    clf = GestureClassifier()
    clf.last_command = 'follow'
    assert run(rest(1) + hold('T', 3) + rest(1), clf, yaw_deg=75) == []


def test_far_away_with_more_noise_still_works():
    clf = GestureClassifier()
    clf.last_command = 'follow'
    fired = run(rest(1) + hold('T', 2.6), clf, px_per_m=60, noise_px=2.0)  # ~15 m away
    assert [c for _, c in fired] == ['stay']


# ---- the simulated astronaut's motions (astronaut_body), through a pinhole camera
def sim_keypoints(motion, t, dist=8.0, fx=1154.0, yaw_deg=0.0, rng=None):
    from tros_sldworks_pkg import astronaut_body as body
    rng = rng or random.Random(0)
    left, right = body.arm_angles(motion, t)
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    out = {}
    for name, (x, y, z) in body.joints(left, right).items():
        # astronaut faces the camera (its +x towards the camera), camera at 1 m height
        depth = dist - (x * c - y * s)
        lateral = -(x * s + y * c)                      # image right = astronaut's left side
        out[name] = (800 - fx * lateral / depth + rng.gauss(0, 1.5),
                     600 - fx * (z - 1.0) / depth + rng.gauss(0, 1.5), 0.9)
    return out


def test_sim_astronaut_poses_classify():
    for motion in ('T', 'Y', 'L', 'X'):
        assert pose_of(sim_keypoints(motion, 0.0))[0] == motion, motion
    for motion in ('idle', 'walk', 'scratch'):
        assert pose_of(sim_keypoints(motion, 0.3))[0] is None, motion
    assert pose_of(sim_keypoints('hips', 0.3))[0] in (None, 'down')    # beckon's low half only


def test_sim_astronaut_script_at_distances():
    from tros_sldworks_pkg.gesture_classifier import GestureClassifier
    script = [('idle', 2), ('wave', 5), ('scratch', 4), ('hips', 4), ('walk', 6), ('beckon', 5), ('idle', 4),
              ('T', 3), ('idle', 4), ('Y', 4), ('idle', 4), ('X', 3), ('idle', 2)]
    for dist in (4.0, 10.0, 20.0):
        clf, rng, t, fired = GestureClassifier(), random.Random(2), 0.0, []
        for motion, seconds in script:
            for i in range(int(seconds * FPS)):
                cmd = clf.update(t, sim_keypoints(motion, i / FPS, dist=dist, rng=rng))
                if cmd:
                    fired.append(cmd)
                t += 1 / FPS
        assert fired == ['follow', 'stay', 'come', 'give'], (dist, fired)
