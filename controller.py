"""Follow the target published by tracker.py using DroneKit (ArduPilot SITL or a real copter).

Usage:
    python controller.py --connect tcp:127.0.0.1:5762 --altitude 8
"""
import argparse
import time

from dronekit import VehicleMode, connect
from pymavlink import mavutil

import geometry
import ipc

MAX_ITERATIONS = 20
STEP_SECONDS = 3
LOOP_PERIOD = 3


def arm_and_takeoff(vehicle, target_alt):
    print("pre-arm checks")
    while not vehicle.is_armable:
        print(" waiting for vehicle to initialise...")
        time.sleep(1)

    vehicle.mode = VehicleMode("GUIDED")
    vehicle.armed = True
    while not vehicle.armed:
        print(" waiting for arming...")
        time.sleep(1)

    print("taking off")
    vehicle.simple_takeoff(target_alt)
    while True:
        alt = vehicle.location.global_relative_frame.alt
        print(" altitude: %.1f" % alt)
        if alt >= target_alt * 0.95:
            print("reached target altitude")
            return
        time.sleep(1)


def send_velocity(vehicle, v_n, v_e, v_d, duration):
    """Send a velocity setpoint once per second for `duration` seconds.

    The old version sent the same message `duration` times in a tight loop,
    which finished in microseconds instead of lasting `duration` seconds.
    The ArduPilot copter stops after about a second without a new setpoint,
    so it has to be repeated.
    """
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0, 0, 0,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111000111,  # only velocities enabled
        0, 0, 0,
        v_n, v_e, v_d,
        0, 0, 0,
        0, 0)
    for _ in range(int(duration)):
        vehicle.send_mavlink(msg)
        time.sleep(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--connect", default="tcp:127.0.0.1:5762")
    ap.add_argument("--altitude", type=float, default=8)
    ap.add_argument("--ipc", default=ipc.DEFAULT_PATH)
    ap.add_argument("--stop-url", default=None,
                    help="optional URL to GET when the target is centred, e.g. http://127.0.0.25:5000/api/cikis")
    args = ap.parse_args()

    vehicle = connect(args.connect, wait_ready=True)
    try:
        arm_and_takeoff(vehicle, args.altitude)
        time.sleep(2)

        for i in range(MAX_ITERATIONS):
            if vehicle.mode.name != "GUIDED":
                print("mode changed to %s, leaving the loop" % vehicle.mode.name)
                break

            target = ipc.read_target(args.ipc, max_age=2.0)
            if target is None:
                print("no fresh target data, hovering")
                send_velocity(vehicle, 0, 0, 0, 1)
                continue

            v_n, v_e, state = geometry.velocity_command(*target)
            print("[%d] target=(%.0f, %.0f) state=%s v_n=%.2f v_e=%.2f" % (i, *target, state, v_n, v_e))
            send_velocity(vehicle, v_n, v_e, 0, STEP_SECONDS)

            if state == "stable" and args.stop_url and vehicle.mode.name == "PosHold":
                import requests
                requests.get(args.stop_url, timeout=3)
                print("session closed")
            time.sleep(LOOP_PERIOD)
        else:
            print("iteration limit (%d) reached" % MAX_ITERATIONS)
    finally:
        vehicle.mode = VehicleMode("RTL")
        print("RTL")
        time.sleep(3)
        vehicle.close()


if __name__ == "__main__":
    main()
