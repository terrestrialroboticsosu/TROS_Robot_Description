"""Pose estimator helpers (no model needed): the crop around the tracker's box keeps arms out
sideways and raised, the astronaut is picked over someone else in the crop, and keypoints are
moved back to full-image pixels."""
import numpy as np

from tros_sldworks_pkg.pose_estimator import COCO_KEYPOINTS, crop_box, pick_person, to_dict


def test_crop_keeps_t_and_raised_arms():
    # Tracker box: 0.6 m column, person 1.8 m tall = 360 px, centred at u=800
    box = dict(x=740, y=300, w=120, h=360)
    x0, y0, x1, y1 = crop_box(box, 1600, 1200)
    px_per_m = 360 / 1.8
    assert x1 - 800 >= 0.95 * px_per_m and 800 - x0 >= 0.95 * px_per_m   # T: 0.9 m each side
    assert y0 <= 660 - 2.15 * px_per_m        # raised hands reach 2.15 m; feet at y=660


def test_crop_is_clipped_and_rejects_tiny():
    assert crop_box(dict(x=-50, y=-20, w=100, h=300), 640, 480)[:2] == (0, 0)
    assert crop_box(dict(x=1700, y=500, w=50, h=100), 1600, 1200) is None   # off the image
    assert crop_box(dict(x=800, y=600, w=2, h=3), 1600, 1200) is None       # a few pixels


def test_pick_person_prefers_the_astronaut():
    target = (740, 300, 860, 660)
    region = crop_box(dict(x=740, y=300, w=120, h=360), 1600, 1200)
    boxes = np.array([[600, 290, 1000, 665],      # the astronaut, arms out in a T
                      [880, 380, 980, 560]])      # someone smaller behind, inside the crop
    assert pick_person(boxes, np.array([0.5, 0.9]), target, region) == 0
    # L pose: the box shifts towards the pointing arm, its centre outside the tracker column
    boxes = np.array([[700, 230, 1000, 665]])
    assert pick_person(boxes, np.array([0.4]), target, region) == 0
    # nobody whose centre is in the crop
    assert pick_person(np.array([[0, 0, 50, 50]]), np.array([0.9]), target, region) is None


def test_to_dict_offsets_and_missing():
    kp = np.zeros((17, 3))
    kp[5] = [10, 20, 0.9]                         # left_shoulder seen
    d = to_dict(kp, 100, 200)
    assert set(d) == set(COCO_KEYPOINTS)
    assert d['left_shoulder'] == [110.0, 220.0, 0.9]
    assert d['nose'][2] == 0.0
