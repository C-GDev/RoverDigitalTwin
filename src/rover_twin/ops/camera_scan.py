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

The pan motor's gearbox has play, so the camera comes back a degree or two
off where it started, and the twin, which takes the rover's heading from the
camera, would think the rover turned. The rover stood still, so the phone's
heading after the scan should be the one before it. Any difference is the
camera's: it is turned back with the pan motor, measured by the phone, and
the controller is then told that is forward (SET_FORWARD), so its angle is 0
where the camera really faces forward. Where turning back would pass the
controller's limit (a turn left ends at +360), it is told forward first, so
the turn back starts from 0. What the motor cannot take out is sent to the
mapper (``/mount/yaw``) as a correction of the camera's heading on the rover,
so the rover's heading reads as before. A difference over ``MAX_FIX_DEG``,
or a rover that moved, is reported and left alone. A camera the controller
reports stopping a little short of the turn (``SHORT_DEG``) is taken as done:
the phone, not the step count, says where it points.
"""

from __future__ import annotations

import argparse
import json
import math
import time
import urllib.error
import urllib.request

from rover_twin.client import TwinClient
from rover_twin.frames import wrap_deg
from rover_twin.ops.drive import live_pose, wait_for_pose
from rover_twin.ops.rover import CAMERA_DEG_PER_S, CAMERA_MAX_DEG, Camera, RoverError

POLL_S = 0.25                         # the Arduino reports every 250 ms
POSITION_MAX_AGE_S = 2.0              # an older camera position is not turned on
START_S = 3.0                         # sent but not moving after this long: it did not take the command
DONE_DEG = 0.5                        # the angle is reported to 0.1 deg; a step is 0.04 deg
SHORT_DEG = 10.0                      # stopped this close to the end of its turn: done, and straightened after
REPORT_DEG = 45.0                     # print the angle this often
SETTLE_S = 1.0                        # after the camera stops, before its heading is read
HEADING_SAMPLES, HEADING_GAP_S = 5, 0.2   # live poses averaged for one heading
NUDGE_DEG = 0.5                       # off by more: turn the camera back with the pan motor
NUDGES = 2
FIXED_DEG = 0.05                      # off by less: nothing to correct
MAX_FIX_DEG = 10.0                    # off by more: not the gearbox's play
MAX_MOVE_M = 0.05                     # the rover moved during the scan: nothing to compare
NUDGE_WAIT_S = 10.0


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
                if abs(angle - target) > SHORT_DEG:
                    raise RoverError(f"the camera stopped at {angle:.1f} deg, short of {target:.1f}")
                if abs(angle - target) > DONE_DEG:
                    say(f"the camera stopped at {angle:.1f} deg, {abs(angle - target):.1f} short of {target:.1f}: "
                        "taking it as done; the phone says where it points")
                done = True
                return angle
            if not started and elapsed > START_S:
                raise RoverError(f"the camera did not start turning within {START_S:.0f} s")
            if elapsed > timeout_s:
                raise RoverError(f"timed out after {timeout_s:.0f} s at {angle:.1f} deg")
    finally:
        if not done:
            camera.stop()


def heading(twin: TwinClient, sleep=time.sleep) -> tuple[float, float, float]:
    """The rover's live pose, averaged over a second while it stands still
    (waiting out a pause while the mapper rebuilds the map)."""
    poses = []
    for k in range(HEADING_SAMPLES):
        if k:
            sleep(HEADING_GAP_S)
        try:
            poses.append(live_pose(twin))
        except RuntimeError:
            poses.append(wait_for_pose(twin))
    yaw = math.degrees(math.atan2(sum(math.sin(math.radians(p[2])) for p in poses),
                                  sum(math.cos(math.radians(p[2])) for p in poses)))
    return (sum(p[0] for p in poses) / len(poses), sum(p[1] for p in poses) / len(poses), yaw)


def straighten(camera: Camera, twin: TwinClient, before, angle_deg: float, mount_yaw, level: int = 1,
               clock=time.monotonic, sleep=time.sleep, say=print) -> float:
    """Bring the rover's heading back to ``before`` (its pose before the scan):
    the camera turned back with the pan motor where it can be, the rest sent
    to ``mount_yaw(deg)``. Returns the correction sent there (0 if none)."""
    sleep(SETTLE_S)
    after = heading(twin, sleep)
    moved = math.hypot(after[0] - before[0], after[1] - before[1])
    off = wrap_deg(after[2] - before[2])
    if moved > MAX_MOVE_M or abs(off) > MAX_FIX_DEG:
        say(f"heading not corrected: the rover reads {off:+.1f} deg and {moved:.2f} m from before the scan; "
            "did it move, or was the camera turned by hand?")
        return 0.0
    say(f"camera came back {off:+.2f} deg off where it started")
    for _ in range(NUDGES):
        if abs(off) <= NUDGE_DEG:
            break
        if abs(angle_deg - off) > CAMERA_MAX_DEG:       # turning back would pass the limit: count from here
            angle_deg = _zeroed(camera, sleep)
            if angle_deg is None:
                say("  the controller did not take SET_FORWARD: the camera stays where it is")
                break
        camera.goto(angle_deg - off, level)
        angle_deg = _stopped(camera, clock, sleep)
        sleep(SETTLE_S)
        off = wrap_deg(heading(twin, sleep)[2] - before[2])
        say(f"  camera turned back to {angle_deg:.1f} deg: {off:+.2f} deg off")
    if abs(off) <= NUDGE_DEG and abs(angle_deg) > DONE_DEG and _zeroed(camera, sleep) is not None:
        say("  the controller now counts the camera's angle from here: forward is 0")
    if abs(off) < FIXED_DEG:
        return 0.0
    mount_yaw(off)
    say(f"the mapper takes the camera as {off:+.2f} deg off forward: the rover's heading reads as before the scan")
    return off


def mapper_mount_yaw(url: str):
    """``deg`` -> the mapper's ``/mount/yaw``."""
    def send(deg: float) -> None:
        request = urllib.request.Request(url.rstrip("/") + "/mount/yaw", json.dumps({"deg": deg}).encode(),
                                         {"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(request, timeout=2.0):
                pass
        except (urllib.error.URLError, OSError) as exc:
            raise RoverError(f"the mapper did not take the heading correction: {exc}") from exc
    return send


def _zeroed(camera: Camera, sleep) -> float | None:
    """SET_FORWARD, then the controller's new angle (0), or None if it did not take it."""
    camera.set_forward()
    sleep(2 * POLL_S)                     # the next report
    angle = _fresh(camera.position())["angle_deg"]
    return angle if abs(angle) <= DONE_DEG else None


def _stopped(camera: Camera, clock, sleep) -> float:
    """Wait for the camera to stop turning: its angle."""
    t0 = clock()
    while True:
        sleep(POLL_S)
        now = _fresh(camera.position())
        if not now["moving"]:
            return now["angle_deg"]
        if clock() - t0 > NUDGE_WAIT_S:
            camera.stop()
            raise RoverError(f"the camera did not stop within {NUDGE_WAIT_S:.0f} s")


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
    parser.add_argument("--mapper", default="http://127.0.0.1:9102",
                        help="the mapper's control address, for the heading correction")
    args = parser.parse_args(argv)
    camera = Camera(args.rover_ip)
    try:
        print(f"camera at {_fresh(camera.position())['angle_deg']:.1f} deg; waiting for the map to anchor")
        twin = TwinClient(args.twin)
        wait_for_pose(twin)
        if not args.arm:
            print("not armed: the camera does not turn")
            return
        before = heading(twin)
        angle = spin(camera, args.level)
        straighten(camera, twin, before, angle, mapper_mount_yaw(args.mapper))
    except (RoverError, RuntimeError, OSError) as exc:
        raise SystemExit(f"stopped: {exc}")
    except KeyboardInterrupt:
        raise SystemExit("stopped: interrupted")
    print(f"done: the camera turned 360 deg and is at {angle:.1f} deg")


if __name__ == "__main__":
    main()
