"""Detect a target with YOLOv3-tiny, follow it with a MOSSE tracker and publish
its pixel position for controller.py.

Usage:
    python tracker.py --camera 0 --target-class 0

NOTE: models/yolov3-tiny.weights is the stock COCO model (80 classes). It is not
trained on drones, so --target-class has to be a COCO class id. See README.
"""
import argparse
import time

import cv2
import numpy as np

import ipc

MODEL_CFG = "models/yolo-tiny.cfg"
MODEL_WEIGHTS = "models/yolov3-tiny.weights"
INPUT_SIZE = (320, 320)
OBJ_THRESH = 0.5
CONF_THRESH = 0.5
NMS_THRESH = 0.5
LOCK_SECONDS = 10      # target must stay in the central box this long
MIN_SIZE_RATIO = 0.05  # and be bigger than this fraction of the frame
REDETECT_AFTER = 10    # frames between a lock and the next re-initialisation


def load_net(cfg=MODEL_CFG, weights=MODEL_WEIGHTS):
    return cv2.dnn.readNetFromDarknet(cfg, weights)


def output_layers(net):
    # getUnconnectedOutLayers returns an Nx1 array on old OpenCV and a flat
    # array on new versions, flatten() handles both.
    names = net.getLayerNames()
    return [names[i - 1] for i in np.array(net.getUnconnectedOutLayers()).flatten()]


def create_tracker():
    if hasattr(cv2, "legacy"):  # OpenCV >= 4.5.1 with contrib
        return cv2.legacy.TrackerMOSSE_create()
    return cv2.TrackerMOSSE_create()


def detect(net, frame, target_class):
    """Return the most confident box [x, y, w, h] of target_class, or None."""
    h, w = frame.shape[:2]
    blob = cv2.dnn.blobFromImage(frame, 1 / 255, INPUT_SIZE, [0, 0, 0], 1, crop=False)
    net.setInput(blob)
    outs = net.forward(output_layers(net))

    boxes, confs = [], []
    for out in outs:
        for det in out:
            # det = [cx, cy, bw, bh, objectness, class scores...]
            # The old code compared det[5] (first class score) against the
            # objectness threshold, which only worked for class 0.
            if det[4] < OBJ_THRESH:
                continue
            scores = det[5:]
            if int(np.argmax(scores)) != target_class:
                continue
            conf = float(scores[target_class])
            if conf < CONF_THRESH:
                continue
            bw, bh = int(det[2] * w), int(det[3] * h)
            x, y = int(det[0] * w - bw / 2), int(det[1] * h - bh / 2)
            boxes.append([x, y, bw, bh])
            confs.append(conf)

    if not boxes:
        return None
    keep = np.array(cv2.dnn.NMSBoxes(boxes, confs, CONF_THRESH, NMS_THRESH)).flatten()
    if keep.size == 0:
        return None
    best = max(keep, key=lambda i: confs[i])
    return boxes[best]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--target-class", type=int, default=0,
                    help="COCO class id to follow (0 = person)")
    ap.add_argument("--ipc", default=ipc.DEFAULT_PATH)
    args = ap.parse_args()

    net = load_net()
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise IOError("Cannot open camera %d" % args.camera)

    centre = (cap.get(cv2.CAP_PROP_FRAME_WIDTH) * 1.2 / 2,
              cap.get(cv2.CAP_PROP_FRAME_HEIGHT) * 1.2 / 2)
    ipc.write_target(*centre, path=args.ipc)

    tracker = None
    frames_since_lock = REDETECT_AFTER + 1
    lock_timer = 0.0
    lock_count = 0
    last = time.monotonic()

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        img = cv2.resize(frame, None, fx=1.2, fy=1.2, interpolation=cv2.INTER_AREA)
        ih, iw = img.shape[:2]
        # central box the target must stay inside to count towards a lock
        box_x1, box_x2 = int(iw * 0.25), int(iw * 0.75)
        box_y1, box_y2 = int(ih * 0.05), int(ih * 0.90)

        det = detect(net, img, args.target_class)
        if det is not None and frames_since_lock > REDETECT_AFTER:
            tracker = create_tracker()
            tracker.init(img, tuple(det))
        frames_since_lock += 1

        now = time.monotonic()
        dt, last = now - last, now
        target = centre

        found = False
        if tracker is not None:
            found, bbox = tracker.update(img)
        if found:
            x, y, w, h = [int(v) for v in bbox]
            target = (x + w / 2, y + h / 2)
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 0, 255), 2)
            cv2.arrowedLine(img, (320, 480), (int(target[0]), int(target[1])), (255, 255, 255), 2)

            inside = x >= box_x1 and y >= box_y1 and x + w <= box_x2 and y + h <= box_y2
            big_enough = h > ih * MIN_SIZE_RATIO or w > iw * MIN_SIZE_RATIO
            if not inside:
                lock_timer = 0.0
            elif big_enough:
                # wall clock based, the old strftime("%S") comparison broke
                # whenever the seconds counter wrapped from 59 to 0
                lock_timer += dt
                if lock_timer >= LOCK_SECONDS:
                    lock_count += 1
                    lock_timer = 0.0
                    frames_since_lock = 0
        ipc.write_target(*target, path=args.ipc)

        cv2.putText(img, "timer: %.1f" % lock_timer, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
        cv2.putText(img, "locks: %d" % lock_count, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
        cv2.rectangle(img, (box_x1, box_y1), (box_x2, box_y2), (255, 0, 0), 2)
        cv2.imshow("tracker", img)
        if cv2.waitKey(5) == 27:  # esc
            break

    ipc.write_target(*centre, path=args.ipc)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
