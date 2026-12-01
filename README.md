# Vision-based target following for a multirotor

A small prototype that closes the loop between a camera and a flight controller:

1. `tracker.py` detects an object with YOLOv3-tiny (OpenCV DNN), follows it with a
   MOSSE tracker between detections and publishes its pixel position.
2. `controller.py` reads that position and sends body-frame velocity setpoints to an
   ArduPilot copter (SITL or real) through DroneKit / MAVLink.
3. A lock counter in the tracker measures how long the target stays inside a central
   region of the image, which is used as a simple "target acquired" signal.

```
camera -> tracker.py --(target.json)--> controller.py --MAVLink--> ArduCopter
            |                               |
   YOLOv3-tiny + MOSSE              geometry.py (pixel error -> velocity)
```

## Status

Research prototype from 2022, refactored in 2026. Be aware of the following:

- **The detector is not trained on drones.** `models/yolov3-tiny.weights` is the
  stock COCO model (80 classes). `--target-class` selects a COCO class
  (default `0`, person). Following an actual UAV needs a custom-trained model.
- **No quantitative evaluation exists yet** (detection mAP, tracking success rate,
  end-to-end latency, follow error in SITL). See `docs/ROADMAP.md`.
- The controller is a bang-bang style rule with constant speed (5 m/s), not a
  PID / visual servoing law. Tested only against SITL during development; the
  2026 refactor has not been re-run against SITL or hardware.

## Setup

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
pytest                      # unit tests for geometry.py and ipc.py
```

`dronekit` is unmaintained and fails to import on Python >= 3.10 (collections.abc
change). Use Python 3.8/3.9 for the controller or a patched fork.
OpenCV must be 4.5.1+ and below 5 (5.x removed the Darknet loader).

## Run

```bash
# terminal 1: ArduCopter SITL, e.g.
sim_vehicle.py -v ArduCopter --out tcp:127.0.0.1:5762
# terminal 2
python tracker.py --camera 0 --target-class 0
# terminal 3
python controller.py --connect tcp:127.0.0.1:5762 --altitude 8
```

## Layout

| file | purpose |
|------|---------|
| `tracker.py` | detection + tracking + lock timer |
| `controller.py` | arm / takeoff / velocity commands / RTL |
| `geometry.py` | pixel position to velocity, pure functions |
| `ipc.py` | atomic JSON hand-over between the two processes |
| `tests/` | pytest unit tests |
| `docs/` | known issues and roadmap |
