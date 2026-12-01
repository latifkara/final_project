"""Pure functions that turn a target pixel position into a velocity command.

Kept free of dronekit / opencv imports so they can be unit tested.

Pixel conventions (same as the original script, frame is 640x480 scaled later):
  REF   - point the angle is measured from
  MID_Y - horizontal line that decides forward / backward
  HOLD  - box around the image centre where the drone stays still
"""
import math

REF_X, REF_Y = 320, 480
MID_Y = 240
HOLD_X = (300, 360)
HOLD_Y = (200, 280)
SPEED = 5.0  # m/s


def bearing(a_e, a_n):
    """Angle in radians between the vertical axis and the line REF -> target."""
    dx = abs(a_e - REF_X)
    dy = abs(a_n - REF_Y)
    dist = math.hypot(dx, dy)
    if dist == 0:
        return 0.0  # the old code divided by zero here
    return math.acos(dy / dist)


def in_hold_zone(a_e, a_n):
    return HOLD_X[0] < a_e < HOLD_X[1] and HOLD_Y[0] < a_n < HOLD_Y[1]


def velocity_command(a_e, a_n, speed=SPEED):
    """Return (v_north, v_east, state).

    state is one of: "hold", "stable", "idle", or a compass label such as
    "north-east". "stable" means the target is exactly on the vertical centre
    line; the original controller used that as the signal to close the session.
    """
    if in_hold_zone(a_e, a_n):
        return 0.0, 0.0, "hold"
    if a_e == REF_X:
        return 0.0, 0.0, "stable"
    if a_n == MID_Y:
        return 0.0, 0.0, "idle"

    angle = bearing(a_e, a_n)
    north = math.cos(angle) * speed
    east = math.sin(angle) * speed
    if a_n > MID_Y:
        north = -north
    if a_e < REF_X:
        east = -east
    label = ("north" if north > 0 else "south") + "-" + ("east" if east > 0 else "west")
    return north, east, label
