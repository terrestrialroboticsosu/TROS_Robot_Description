"""Run the pose model and the gesture classifier on recorded videos (docs/GESTURE_RECORDING.md).

    python3 tools/gesture_video.py P01_D08_A00_noon_1.mp4 [more.mp4 ...] --out results/
        [--model yolo26s-pose.pt] [--fps 15] [--annotate]
    python3 tools/gesture_video.py results/*.keypoints.jsonl      # classifier only, fast

Needs: pip install ultralytics opencv-python (no ROS). Run from the repo root, or with the
repo root on PYTHONPATH.

For each video it writes to --out:
- <clip>.keypoints.jsonl: one line per processed frame, in the same JSON as /astronaut/keypoints
  (plus "frame"), or "keypoints": null when nobody was found. Feed these files back in to rerun
  only the classifier, e.g. after changing its thresholds.
- <clip>.gestures.csv: time, the pose seen (T, Y, L, X, up, down or blank) and any command fired.
- with --annotate, <clip>.annotated.mp4: the skeleton, the pose and the commands drawn on.
It prints each command with its time, and a per-clip summary.

The person: the largest one in the first frame where anyone is found, then followed from frame
to frame by their box (the rover follows the astronaut with the tracker instead). If they're
lost, the largest person is picked again.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tros_sldworks_pkg.gesture_classifier import GestureClassifier, Params, pose_of  # noqa: E402
from tros_sldworks_pkg.pose_estimator import to_dict  # noqa: E402

SKELETON = [('left_shoulder', 'right_shoulder'), ('left_shoulder', 'left_elbow'),
            ('left_elbow', 'left_wrist'), ('right_shoulder', 'right_elbow'),
            ('right_elbow', 'right_wrist'), ('left_shoulder', 'left_hip'),
            ('right_shoulder', 'right_hip'), ('left_hip', 'right_hip'),
            ('left_hip', 'left_knee'), ('left_knee', 'left_ankle'),
            ('right_hip', 'right_knee'), ('right_knee', 'right_ankle')]


def pose_frames(video, est, fps_out, detect_imgsz):
    """Yield (frame index, time s, image, keypoints record or None) for one video."""
    import cv2
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit(f'cannot open {video}')
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    step = max(1, round(fps / fps_out))
    box, i = None, -1
    while True:
        ok, img = cap.read()
        if not ok:
            break
        i += 1
        if i % step:
            continue
        h, w = img.shape[:2]
        found = est.person(img, box) if box is not None else None
        if found is None:                           # (re)acquire: the largest person
            saved = est.imgsz
            est.imgsz = detect_imgsz
            boxes, conf, kps = est.detect(img)
            est.imgsz = saved
            if len(boxes):
                area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
                j = int(area.argmax())
                found = to_dict(kps[j]), tuple(float(v) for v in boxes[j]), float(conf[j])
        rec = None
        if found is not None:
            kp, pb, score = found
            box = dict(x=pb[0], y=pb[1], w=pb[2] - pb[0], h=pb[3] - pb[1])
            rec = {'stamp': round(i / fps, 3), 'source': 'pose', 'width': w, 'height': h,
                   'score': round(score, 3), 'box': [round(v, 1) for v in pb], 'keypoints': kp}
        else:
            box = None
        yield i, i / fps, img, rec
    cap.release()


def draw(img, rec, pose, events):
    import cv2
    if rec:
        kp = rec['keypoints']
        for a, b in SKELETON:
            if kp[a][2] > 0.3 and kp[b][2] > 0.3:
                cv2.line(img, (int(kp[a][0]), int(kp[a][1])), (int(kp[b][0]), int(kp[b][1])),
                         (0, 255, 255), 2)
        x0, y0, x1, y1 = (int(v) for v in rec['box'])
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 200, 0), 1)
    cv2.putText(img, f'pose: {pose or "-"}', (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4,
                (255, 255, 255), 3)
    for k, (t, cmd) in enumerate(events[-3:]):
        cv2.putText(img, f'{t:6.1f} s  {cmd.upper()}', (20, 110 + 50 * k),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 255), 3)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('inputs', nargs='+', type=Path, help='videos, or .keypoints.jsonl files')
    ap.add_argument('--out', type=Path, default=Path('gesture_results'))
    ap.add_argument('--model', default='yolo26s-pose.pt')
    ap.add_argument('--imgsz', type=int, default=640, help='pose model input for the crop')
    ap.add_argument('--detect-imgsz', type=int, default=1280,
                    help='input size when searching the whole frame for the person')
    ap.add_argument('--fps', type=float, default=15.0, help='frames per second to process')
    ap.add_argument('--device', default=None)
    ap.add_argument('--annotate', action='store_true')
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    est = None
    params = Params()
    for path in a.inputs:
        replay = path.name.endswith('.keypoints.jsonl')
        clip = path.name[:-len('.keypoints.jsonl')] if replay else path.stem
        clf = GestureClassifier(params)
        events, n, n_person = [], 0, 0
        writer = None
        kp_file = None
        if replay:
            recs = [json.loads(ln) for ln in path.read_text().splitlines() if ln.strip()]
            frames = ((r.get('frame', k), r['stamp'], None,
                       r if r.get('keypoints') else None) for k, r in enumerate(recs))
        else:
            if est is None:
                from tros_sldworks_pkg.pose_estimator import PoseEstimator
                est = PoseEstimator(a.model, imgsz=a.imgsz, device=a.device)
            frames = pose_frames(path, est, a.fps, a.detect_imgsz)
            kp_file = open(a.out / f'{clip}.keypoints.jsonl', 'w')
        with open(a.out / f'{clip}.gestures.csv', 'w', newline='') as cf:
            out = csv.writer(cf)
            out.writerow(['frame', 'time_s', 'pose', 'command'])
            for i, t, img, rec in frames:
                n += 1
                kp = {k: tuple(v) for k, v in rec['keypoints'].items()} if rec else None
                n_person += kp is not None
                pose = pose_of(kp, params)[0] if kp else None
                cmd = clf.update(t, kp)
                if cmd:
                    events.append((t, cmd))
                    print(f'{clip}  {t:7.2f} s  {cmd}')
                out.writerow([i, f'{t:.3f}', pose or '', cmd or ''])
                if kp_file:
                    kp_file.write(json.dumps(dict(rec or {'stamp': round(t, 3),
                                                          'keypoints': None}, frame=i)) + '\n')
                if a.annotate and img is not None:
                    import cv2
                    if writer is None:
                        h, w = img.shape[:2]
                        writer = cv2.VideoWriter(str(a.out / f'{clip}.annotated.mp4'),
                                                 cv2.VideoWriter_fourcc(*'mp4v'), a.fps, (w, h))
                    draw(img, rec, pose, events)
                    writer.write(img)
        if kp_file:
            kp_file.close()
        if writer is not None:
            writer.release()
        cmds = ', '.join(f'{c} {t:.1f}s' for t, c in events) or 'none'
        print(f'{clip}: {n} frames, person found in {n_person}, commands: {cmds}')


if __name__ == '__main__':
    main()
