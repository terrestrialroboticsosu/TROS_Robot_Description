"""Body keypoints of one person from a camera image, with a YOLO pose model. No ROS: used by
the astronaut_pose node on the rover and by tools/gesture_video.py on recorded videos, so both
run exactly the same code.

The tracker gives a box around the astronaut (from the lidar cluster, about 0.6 m wide). Arms
out in a T reach about 0.9 m each side and arms up reach about 2.15 m, so the box is widened
and raised before cropping (crop_box). The crop is then scaled to the model's input size, which
keeps a far astronaut big enough for the model.

Keypoints are returned in full-image pixels, with COCO names, as the gesture classifier
expects: {"left_shoulder": [u, v, confidence], ...}. "left" is the person's own left.
"""
import numpy as np

COCO_KEYPOINTS = ('nose', 'left_eye', 'right_eye', 'left_ear', 'right_ear',
                  'left_shoulder', 'right_shoulder', 'left_elbow', 'right_elbow',
                  'left_wrist', 'right_wrist', 'left_hip', 'right_hip',
                  'left_knee', 'right_knee', 'left_ankle', 'right_ankle')


def crop_box(box, width, height, side_frac=0.75, top_frac=0.3, bottom_frac=0.08):
    """Crop (x0, y0, x1, y1) around a person box {x, y, w, h}, clipped to the image.

    The crop is at least as wide as 1.5x the box height (arms out sideways) and reaches
    top_frac of the box height above it (arms up)."""
    x, y, w, h = (float(box[k]) for k in ('x', 'y', 'w', 'h'))
    cx = x + w / 2
    half = max(w / 2, side_frac * h)
    x0, x1 = cx - half, cx + half
    y0, y1 = y - top_frac * h, y + h + bottom_frac * h
    x0, y0 = max(0, int(x0)), max(0, int(y0))
    x1, y1 = min(width, int(np.ceil(x1))), min(height, int(np.ceil(y1)))
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None
    return x0, y0, x1, y1


def pick_person(boxes, conf, target, region):
    """Index of the detection that best matches the target box, or None. Boxes are
    (x0, y0, x1, y1).

    Only detections whose centre is inside region (the crop) count. Score: overlap (IoU) with
    the target times the detection confidence, so the astronaut wins over someone partly in
    the crop behind them. The centre can't be required inside the target itself: in the L
    pose the person's box shifts towards the pointing arm, beyond the narrow tracker box."""
    best, best_score = None, 0.0
    tx0, ty0, tx1, ty1 = target
    rx0, ry0, rx1, ry1 = region
    tarea = max(1.0, (tx1 - tx0) * (ty1 - ty0))
    for i, (x0, y0, x1, y1) in enumerate(boxes):
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        if not (rx0 <= cx <= rx1 and ry0 <= cy <= ry1):
            continue
        iw = max(0.0, min(x1, tx1) - max(x0, tx0))
        ih = max(0.0, min(y1, ty1) - max(y0, ty0))
        inter = iw * ih
        union = (x1 - x0) * (y1 - y0) + tarea - inter
        score = (inter / max(union, 1.0)) * float(conf[i])
        if score > best_score:
            best, best_score = i, score
    return best


class PoseEstimator:
    """YOLO pose model (Ultralytics). model: a .pt file, or a TensorRT .engine on the Jetson."""

    def __init__(self, model='yolo26s-pose.pt', imgsz=640, conf=0.25, device=None):
        from ultralytics import YOLO          # imported here so the rest works without it
        self.model = YOLO(model, task='pose')
        self.imgsz, self.conf, self.device = imgsz, conf, device

    def detect(self, image):
        """All people in an RGB/BGR image: (boxes Nx4, conf N, keypoints Nx17x3), image pixels."""
        r = self.model.predict(image, imgsz=self.imgsz, conf=self.conf, device=self.device,
                               verbose=False)[0]
        if r.boxes is None or len(r.boxes) == 0 or r.keypoints is None:
            return np.zeros((0, 4)), np.zeros(0), np.zeros((0, 17, 3))
        return (r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(),
                r.keypoints.data.cpu().numpy())

    def person(self, image, box):
        """Keypoints of the person in box {x, y, w, h} (full-image pixels).

        Returns (keypoints dict, person box (x0, y0, x1, y1), detection confidence) or None."""
        h, w = image.shape[:2]
        crop = crop_box(box, w, h)
        if crop is None:
            return None
        x0, y0, x1, y1 = crop
        boxes, conf, kps = self.detect(np.ascontiguousarray(image[y0:y1, x0:x1]))
        if len(boxes) == 0:
            return None
        offset = np.array([x0, y0, x0, y0], float)
        boxes = boxes + offset
        target = (float(box['x']), float(box['y']), float(box['x']) + float(box['w']),
                  float(box['y']) + float(box['h']))
        i = pick_person(boxes, conf, target, crop)
        if i is None:
            return None
        return to_dict(kps[i], x0, y0), tuple(float(v) for v in boxes[i]), float(conf[i])


def to_dict(kp, dx=0.0, dy=0.0):
    """17x3 keypoint array (crop pixels) -> {name: [u, v, conf]} in full-image pixels.
    Undetected keypoints (confidence 0, or at the crop origin) get confidence 0."""
    out = {}
    for name, (u, v, c) in zip(COCO_KEYPOINTS, kp):
        c = float(c) if (u > 0 or v > 0) else 0.0
        out[name] = [round(float(u) + dx, 1), round(float(v) + dy, 1), round(c, 3)]
    return out
