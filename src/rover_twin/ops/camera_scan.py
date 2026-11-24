"""The 360 scan: turn the camera's pan motor one full turn while the rover
stands still.

    python -m rover_twin.ops.camera_scan --rover-ip 192.168.0.236            # waits for the map, sends nothing
    python -m rover_twin.ops.camera_scan --rover-ip 192.168.0.236 --arm --level 1

The camera turns only once the twin has a live pose (the map anchors while the
camera holds still), and it turns away from where it is, because the
rover's controller takes camera targets only within a turn either way of
forward: from forward or right of it, a turn left; from left of forward, a
turn right. Either way it ends facing forward again. It is stopped
when it has done the turn, if the rover's camera position goes stale or stops
short, after a timeout, and on Ctrl-C. Without ``--arm`` nothing turns.
"""

from __future__ import annotations

import argparse
import time

from rover_twin.client import TwinClient
from rover_twin.ops.drive import wait_for_pose
from rover_twin.ops.rover import CAMERA_DEG_PER_S, Camera, RoverError

POLL_S = 0.25                         # the Arduino reports every 250 ms
POSITION_MAX_AGE_S = 2.0              # an older camera position is not turned on
START_S = 3.0                         # sent but not moving after this long: it did not take the command
DONE_DEG = 0.5                        # the angle is reported to 0.1 deg; a step is 0.04 deg
REPORT_DEG = 45.0                     # print the angle this often


def scan_target(angle_deg: float) -> float:
    """Where one full turn from ``angle_deg`` ends, staying within a turn of forward."""
    return angle_deg + 360.0 if angle_deg <= 0.0 else angle_deg - 360.0


def spin(camera: Camera, level: int, clock=time.monotonic, sleep=time.sleep, say=print) -> float:
    """Turn the camera one full turn and wait until it has: its final angle.
    The camera is stopped however this ends, unless it finished by itself."""
    start = _fresh(camera.position())
    target = scan_target(start["angle_deg"])
    timeout_s = 2.0 * 360.0 / CAMERA_DEG_PER_S[level] + 10.0
    say(f"camera at {start['angle_deg']:.1f} deg: turning {'left' if target > start['angle_deg'] else 'right'} "
        f"to {target:.1f} deg (about {360.0 / CAMERA_DEG_PER_S[level]:.0f} s)")
    done = False
    try:
        camera.goto(target, level)
        t0, started, reported = clock(), False, start["angle_deg"]
        while True:
            sleep(POLL_S)
            now = _fresh(camera.position())
            angle, elapsed = now["angle_deg"], clock() - t0
            started = started or now["moving"] or abs(angle - start["angle_deg"]) > DONE_DEG
            if abs(angle - reported) >= REPORT_DEG:
                say(f"  camera at {angle:.1f} deg")
                reported = angle
            if started and not now["moving"]:
                if abs(angle - target) > DONE_DEG:
                    raise RoverError(f"the camera stopped at {angle:.1f} deg, short of {target:.1f}")
                done = True
                return angle
            if not started and elapsed > START_S:
                raise RoverError(f"the camera did not start turning within {START_S:.0f} s")
            if elapsed > timeout_s:
                raise RoverError(f"timed out after {timeout_s:.0f} s at {angle:.1f} deg")
    finally:
        if not done:
            camera.stop()


def _fresh(position: dict) -> dict:
    if position["age_s"] > POSITION_MAX_AGE_S:
        raise RoverError(f"the rover's camera position is {position['age_s']:.1f} s old: is the Arduino connected?")
    return position


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--twin", default="http://127.0.0.1:8765")
    parser.add_argument("--rover-ip", required=True)
    parser.add_argument("--level", type=int, default=1, choices=(1, 2, 3),
                        help="camera speed: 1, 2 or 3 RPM (a turn in 60, 30 or 20 s)")
    parser.add_argument("--arm", action="store_true", help="turn the real camera")
    args = parser.parse_args(argv)
    camera = Camera(args.rover_ip)
    try:
        print(f"camera at {_fresh(camera.position())['angle_deg']:.1f} deg; waiting for the map to anchor")
        wait_for_pose(TwinClient(args.twin))
        if not args.arm:
            print("not armed: the camera does not turn")
            return
        angle = spin(camera, args.level)
    except (RoverError, RuntimeError, OSError) as exc:
        raise SystemExit(f"stopped: {exc}")
    except KeyboardInterrupt:
        raise SystemExit("stopped: interrupted")
    print(f"done: the camera turned 360 deg and is at {angle:.1f} deg")


if __name__ == "__main__":
    main()
