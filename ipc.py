"""Tiny file based channel between tracker.py and controller.py.

The tracker writes the pixel position of the target, the controller reads it.
This replaces the old pickle file: JSON can't execute code when loaded, and the
write is atomic so the reader never sees a half written file.
"""
import json
import os
import tempfile
import time

DEFAULT_PATH = "target.json"


def write_target(x, y, path=DEFAULT_PATH):
    payload = {"x": float(x), "y": float(y), "t": time.time()}
    directory = os.path.dirname(os.path.abspath(path))
    fd, tmp = tempfile.mkstemp(dir=directory, suffix=".tmp")
    with os.fdopen(fd, "w") as f:
        json.dump(payload, f)
    os.replace(tmp, path)  # atomic on both linux and windows


def read_target(path=DEFAULT_PATH, max_age=None):
    """Return (x, y) or None if the file is missing, broken or too old."""
    try:
        with open(path) as f:
            data = json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return None
    if max_age is not None and time.time() - data["t"] > max_age:
        return None
    return data["x"], data["y"]
