import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

import geometry as g
import ipc


def test_hold_zone_returns_zero_velocity():
    assert g.velocity_command(330, 240) == (0.0, 0.0, "hold")


def test_bearing_no_division_by_zero():
    assert g.bearing(g.REF_X, g.REF_Y) == 0.0


def test_quadrants():
    assert g.velocity_command(500, 100)[2] == "north-east"
    assert g.velocity_command(500, 400)[2] == "south-east"
    assert g.velocity_command(100, 100)[2] == "north-west"
    assert g.velocity_command(100, 400)[2] == "south-west"


def test_speed_magnitude_is_constant():
    for pos in [(500, 100), (100, 400), (450, 450)]:
        n, e, _ = g.velocity_command(*pos)
        assert math.isclose(math.hypot(n, e), g.SPEED)


def test_ipc_roundtrip(tmp_path):
    p = str(tmp_path / "t.json")
    assert ipc.read_target(p) is None
    ipc.write_target(12.5, 40, p)
    assert ipc.read_target(p) == (12.5, 40.0)


def test_ipc_ignores_corrupt_file(tmp_path):
    p = tmp_path / "t.json"
    p.write_text("{not json")
    assert ipc.read_target(str(p)) is None
