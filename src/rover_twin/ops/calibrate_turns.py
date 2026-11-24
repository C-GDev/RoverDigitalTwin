"""Measure how on-the-spot turns move the rover's centre, and fit the turn
pivots route planning allows for (``[rover] turn_pivot_left_m``/``right_m``).

    python -m rover_twin.ops.calibrate_turns                       # the twin's rover, from the live pose
    python -m rover_twin.ops.calibrate_turns --start 1.0 0.0 0     # the twin's rover, from a pose
    python -m rover_twin.ops.calibrate_turns --arm --rover-ip 192.168.0.157 [--repeats 2]

It turns LEFT and RIGHT by 90, 180 and 45 degrees (net nothing), ``--repeats``
times. Unarmed, the twin rehearses each turn and its end pose is measured;
armed, the real rover flies each one (rehearsed first, so nothing is hit) and
the live pose before and after it is. A turn about a point ``p`` off the
centre (rover frame: forward, left) moves the centre by (I - R(turn)) p; a
least-squares fit gives ``p`` for each direction and the scatter it leaves.

When the scatter is as large as what the pivot explains, the drift is not
the same from turn to turn: leave the pivots at 0, since routes are planned
again from the real pose after every corner anyway. The live pose is the
phone's, carried to the rover centre by ``[mount]``: an error in the mount's
translation looks exactly like a turn pivot, so measure the mount first.
Armed, it needs room to turn on the spot and someone at the hardware stop.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from rover_twin.client import TwinClient
from rover_twin.frames import wrap_deg
from rover_twin.ops.drive import SETTLE_S, Driver, wait_for_pose
from rover_twin.ops.rover import Rover

TURNS = (("LEFT", 90), ("RIGHT", 90), ("LEFT", 180), ("RIGHT", 180), ("LEFT", 45), ("RIGHT", 45))
SPEED = 30                    # the simulated speed routes are planned at (route.speed)


def body_shift(before, after) -> tuple[float, float, float]:
    """How a turn moved the centre, in the rover's frame before it (forward,
    left), and the degrees it turned (positive: LEFT)."""
    h = math.radians(before[2])
    dx, dy = after[0] - before[0], after[1] - before[1]
    return (math.cos(h) * dx + math.sin(h) * dy, -math.sin(h) * dx + math.cos(h) * dy,
            wrap_deg(after[2] - before[2]))


def fit_pivot(samples: list[dict]) -> dict:
    """Least-squares pivot for turns of one direction: {"pivot_m", "rms_m", "mean_shift_m", "n"}."""
    rows, rhs = [], []
    for s in samples:
        turned = s["turned_deg"]
        if s["command"] == "LEFT" and turned < -90:
            turned += 360.0                    # a 180 deg turn read across the wrap
        if s["command"] == "RIGHT" and turned > 90:
            turned -= 360.0
        d = math.radians(turned)
        c, si = math.cos(d), math.sin(d)
        rows += [[1.0 - c, si], [-si, 1.0 - c]]
        rhs += [s["shift_m"][0], s["shift_m"][1]]
    a, b = np.array(rows), np.array(rhs)
    p, *_ = np.linalg.lstsq(a, b, rcond=None)
    residual = (a @ p - b).reshape(-1, 2)
    shifts = b.reshape(-1, 2)
    return {"pivot_m": [round(float(p[0]), 4), round(float(p[1]), 4)],
            "rms_m": round(float(np.sqrt((residual ** 2).sum(axis=1).mean())), 4),
            "mean_shift_m": round(float(np.linalg.norm(shifts, axis=1).mean()), 4), "n": len(samples)}


def verdict(fit: dict) -> str:
    """Whether the pivot explains the drift: what a 90 deg turn about it
    moves the centre (sqrt(2)|p|) against the scatter left."""
    explained = math.sqrt(2.0) * math.hypot(*fit["pivot_m"])
    if explained > 2.0 * fit["rms_m"]:
        return "systematic: set this pivot"
    if explained > fit["rms_m"]:
        return "partly systematic: the pivot helps a little; replanning does the rest"
    return "mostly scatter: leave this pivot at 0; replanning after each corner handles it"


def measure(turn, start, repeats: int, say=print) -> list[dict]:
    """Run TURNS ``repeats`` times; ``turn(command, before)`` makes one turn
    and returns (before, after) poses, or raises RuntimeError to stop."""
    samples, pose = [], start
    for r in range(repeats):
        for command, deg in TURNS:
            before, after = turn({"command": command, "speed": SPEED, "distance": deg}, pose)
            fx, ly, turned = body_shift(before, after)
            samples.append({"command": command, "deg": deg, "turned_deg": round(turned, 2),
                            "shift_m": [round(fx, 4), round(ly, 4)], "before": list(before), "after": list(after)})
            say(f"  {command} {deg:3d}: turned {turned:7.1f} deg, centre moved {100 * math.hypot(fx, ly):4.1f} cm "
                f"({100 * fx:+.1f} forward, {100 * ly:+.1f} left)")
            pose = after
    return samples


def report(samples: list[dict], say=print) -> dict:
    fits = {}
    for command in ("LEFT", "RIGHT"):
        fit = fit_pivot([s for s in samples if s["command"] == command])
        fits[command] = {**fit, "verdict": verdict(fit)}
        say(f"{command:5s}: pivot ({fit['pivot_m'][0]:+.3f}, {fit['pivot_m'][1]:+.3f}) m, scatter left "
            f"{100 * fit['rms_m']:.1f} cm, mean shift {100 * fit['mean_shift_m']:.1f} cm: {fits[command]['verdict']}")
    pick = {c: (f["pivot_m"] if f["verdict"].startswith(("systematic", "partly")) else [0.0, 0.0])
            for c, f in fits.items()}
    say("\nfor config/rover_twin.toml, under [rover]:")
    say(f"turn_pivot_left_m = [{pick['LEFT'][0]:.3f}, {pick['LEFT'][1]:.3f}]")
    say(f"turn_pivot_right_m = [{pick['RIGHT'][0]:.3f}, {pick['RIGHT'][1]:.3f}]")
    return fits


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--twin", default="http://127.0.0.1:8765")
    parser.add_argument("--rover-ip", default="")
    parser.add_argument("--rover-name", default="", help="the rover's ROVER_NAME, if it sets one")
    parser.add_argument("--level", type=int, default=1, choices=(1, 2, 3), help="real wheel speed level")
    parser.add_argument("--arm", action="store_true", help="turn the real rover")
    parser.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"),
                        help="rehearse from this pose instead of the live one (not with --arm)")
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--out", type=Path, default=Path("turn_calibration.json"))
    parser.add_argument("--log", type=Path, default=Path("drive_log.jsonl"))
    args = parser.parse_args(argv)
    if args.arm and args.start:
        parser.error("--start is for rehearsing: armed, the rover turns where it is")
    if args.arm and not args.rover_ip:
        parser.error("--arm needs --rover-ip")
    if args.repeats < 1:
        parser.error("--repeats must be at least 1")
    twin = TwinClient(args.twin)
    try:
        start = tuple(args.start) if args.start else wait_for_pose(twin)
    except RuntimeError as exc:
        raise SystemExit(f"{exc} (on the offline twin? pass --start X Y YAW_DEG)")

    if args.arm:
        driver = Driver(twin, Rover(args.rover_ip, args.level, name=args.rover_name), args.log)
        if input(f"Turn the rover on the spot {len(TURNS) * args.repeats} times at "
                 f"({start[0]:.2f}, {start[1]:.2f})? Clear room round it, someone at the stop. [y/N] ").strip().lower() != "y":
            raise SystemExit("not turned")

        def turn(command, _pose):
            time.sleep(SETTLE_S)
            before = driver.pose()
            outcome = driver.run([command], None, rehearse=True)
            if not outcome.completed:
                raise RuntimeError(outcome.reason)
            time.sleep(SETTLE_S)
            return before, driver.pose()
        print("turning the rover:")
    else:
        def turn(command, pose):
            result = twin.rehearse(pose, [command])
            if result.get("failure_type") not in (None, "goal_not_reached"):
                raise RuntimeError(f"the twin refused {command['command']} {command['distance']}: {result['reason']}")
            end = result["final_pose"]
            return tuple(pose), (end["x"], end["y"], end["yaw_deg"])
        print("rehearsing on the twin (nothing is sent to the rover):")

    try:
        samples = measure(turn, start, args.repeats)
    except RuntimeError as exc:
        raise SystemExit(f"stopped: {exc}")
    fits = report(samples)
    args.out.write_text(json.dumps({"source": "rover" if args.arm else "twin", "t": time.time(),
                                    "samples": samples, "fits": fits}, indent=1))
    print(f"samples saved to {args.out}")


if __name__ == "__main__":
    main()
