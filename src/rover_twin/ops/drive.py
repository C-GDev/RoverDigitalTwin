"""Fly a plan on the real rover, one command at a time, each rehearsed just before it is sent.

    python -m rover_twin.ops.drive plan.json                      # rehearse from the live pose
    python -m rover_twin.ops.drive plan.json --start 0 0 0        # rehearse from a pose (offline twin)
    python -m rover_twin.ops.drive plan.json --arm --rover-ip 192.168.0.157
    python -m rover_twin.ops.drive --to 2.0 -1.0 [90] --start 0 0 0   # plan a route to a goal and rehearse it
    python -m rover_twin.ops.drive --to 2.0 -1.0 [90] --arm --rover-ip 192.168.0.157

``plan.json`` is ``{"commands": [...], "goal": {...}, "rehearse": true}`` in
the twin's schema (docs/twin-api.md); without a goal it is where the rest of the commands end
on flat ground from the live pose at each rehearsal, so the drift of one
command (a turn in place wanders) does not refuse the next; give a goal when
where the rover ends up matters. Each command is rehearsed on its own from
the rover's live pose on the latest map just before it is sent (the last one
against the plan's goal, when there is one), and a refusal stops the drive
there: that is the moment for the software that wrote the plan to replan. A command is sent as a bounded step count (ops/rover.py) and stopped
when the live pose says it is done. Wheel slip can spend those steps short of
the target (the firmware then stops by itself), so a rover that stops early
is sent the command's steps again, as often as it keeps making progress;
one that makes none after that is stuck. The rover is stopped on finish, on any
failure (including a fault the rover reports, or a live pose that is late or
lost), and on Ctrl-C. Without ``--arm`` nothing moves: the plan is only
rehearsed. A plan with ``"rehearse": false`` is flown without asking the twin
(turns in place the twin cannot judge well); the
live pose still stops every command. While the mapper is connected but has
not sent a live pose yet (a session just starting), the drive waits for one.

With ``--to X Y [YAW_DEG]`` the twin plans the route (``POST /plan_route``):
around obstacles, over known ground. A route's plans end at its corners.
Armed, the route is not rehearsed as a whole: the rover flies its first plan
command by command (each rehearsed just before it is sent), then the twin
plans again from the live pose, and so on until the rover is within the goal
tolerance, so drift and a map that changed on the way are planned around
rather than refused: a command the twin only expects to end off its aim is
flown. One the twin refuses (it would hit something or cross unseen ground)
is got round by a way out, each rehearsed first: a turn the other way round,
backing off 0.25 or 0.5 m, edging forward; then the route is planned again.
A way out is tried once from each spot, so a route that keeps leading back
stops, as does a spot with none left. Disarmed, the whole route is planned
and rehearsed.

Each command flown is logged to ``--log`` (JSON lines): start and end pose,
how long it really took, and how long the twin predicted.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path

from rover_twin.client import TwinClient
from rover_twin.frames import wrap_deg
from rover_twin.ops.rover import Rover, steps

POLL_S = 0.1
# An older live pose is not driven on. A map rebuild holds the pose back while
# it runs (about 1 s for a 360 deg scan's loop closure, more in a long
# session); at the rover's ~3.5 cm/s and ~4 deg/s that is <= ~9 cm / 10 deg.
POSE_MAX_AGE_S = 2.5
STOP_SHORT_M, STOP_SHORT_DEG = 0.01, 1.0     # the rover coasts a little after STOP
TOP_UP_S = 1.0                        # no progress for this long: its steps may be spent, send them again
STALL_S = 3.0                         # no progress for this long after that: stuck
TIMEOUT_S = 120.0                     # one command, however slow the rover
SETTLE_S = 0.5                        # after STOP, before the next live pose
POSE_WAIT_S = 15.0                    # for the first live pose of a scan just starting
MAX_ROUTE_PLANS = 20                  # of one --to drive, replanning after each
BACK_OFF_M = (0.25, 0.5)              # ways out of a spot where the twin refused a command
EDGE_M = 0.25
WAY_OUT_CELL_M = 0.1                  # a way out is tried once from each spot this size
POSE_PAUSES = 5                       # live-pose gaps one drive to a point waits out


@dataclass(frozen=True)
class Outcome:
    completed: bool
    reason: str
    commands_done: int
    failure_type: str | None = None      # the twin's, when it refused the rest of the plan
    refused: dict | None = None          # the command the twin refused, if that is what stopped it


class Driver:
    def __init__(self, twin: TwinClient, rover: Rover, log: Path | None = None, pose=None,
                 clock=time.monotonic, sleep=time.sleep, route_out: Path | None = None) -> None:
        self.twin, self.rover, self.log = twin, rover, log
        self.pose = pose or (lambda: live_pose(twin))
        self.clock, self.sleep = clock, sleep
        self.route_out = route_out          # the route being driven, rewritten as it changes (the dashboard's map)
        self._shown: dict = {}

    def run(self, commands: list[dict], goal=None, rehearse: bool = True, drift_ok: bool = False) -> Outcome:
        """Fly ``commands`` one at a time, each rehearsed on its own from the
        live pose just before it is sent. With ``drift_ok``, a command the
        twin refuses only because it ends off where it was aimed (it hit
        nothing: goal_not_reached) is flown anyway, for a caller that plans
        again from where the rover really is."""
        try:
            start = self.wait_for_pose()        # stopped, the mapper may be rebuilding the map
            if start is None:
                return Outcome(False, "no fresh live pose: is the phone mapping?", 0, "lost_pose")
            for i, command in enumerate(commands):
                predicted_s = None
                if rehearse:
                    last = i == len(commands) - 1
                    check = self.twin.rehearse(start, [command], goal if last else None)
                    drift = check.get("failure_type") == "goal_not_reached"
                    if not check["approved"] and not (drift_ok and drift):
                        return Outcome(False, f"command {i}: the twin refused it: "
                                              f"{check.get('failure_type')}: {check['reason']}", i,
                                       check.get("failure_type"), command)
                    if not check["approved"]:
                        print(f"  {i}: the twin has it ending off its aim ({check['reason']}); "
                              "flying it, the route is planned again from where it ends")
                    predicted_s = check["step_results"][0]["duration_s"]
                status, end, seconds = self._fly(command, start)
                self._record(i, command, start, end, status, seconds, predicted_s)
                if status != "completed":
                    return Outcome(False, f"command {i}: {status}", i,
                                   "lost_pose" if status.startswith("lost the live pose") else None)
                self.sleep(SETTLE_S)
                start = self.wait_for_pose()
                if start is None:
                    return Outcome(False, f"command {i + 1}: no fresh live pose after the last one", i + 1,
                                   "lost_pose")
            return Outcome(True, "plan flown", len(commands))
        finally:
            self.rover.stop()

    def go_to(self, goal, max_plans: int = MAX_ROUTE_PLANS) -> Outcome:
        self._shown = {"goal": list(goal), "waypoints": [], "routes": 0}
        outcome = self._go_to(goal, max_plans)
        self._show(active=False, completed=outcome.completed, status=outcome.reason)
        return outcome

    def _show(self, **fields) -> None:
        """Rewrite ``route_out`` (whole, by rename, so a reader never sees half)."""
        self._shown.update(fields, t=time.time())
        if self.route_out is None:
            return
        tmp = self.route_out.with_suffix(".tmp")
        tmp.write_text(json.dumps(self._shown))
        tmp.replace(self.route_out)

    def _go_to(self, goal, max_plans: int) -> Outcome:
        """Drive to ``goal``, (x, y) or (x, y, yaw_deg), on routes the twin
        plans: fly the first plan of a route from the live pose, each command
        rehearsed just before it is sent, then plan again from where the rover
        is, until it is within the goal tolerance. Drift the twin predicts is
        flown and planned around. A command the twin refuses (it would hit
        something or cross unseen ground) is got round by a way out
        (:meth:`_way_out`: the turn the other way round, backing off), then
        the route is planned again; a spot with no way out left stops it.
        A live pose that pauses (the mapper holds it while it rebuilds the map
        after a loop closure) stops the rover; once it is back the route is
        planned again from there."""
        tol_m, tol_deg = self.twin.rover["goal_tolerance"]
        done, tried, pauses = 0, set(), 0
        for _ in range(max_plans):
            pose = self.wait_for_pose()
            if pose is None:
                return Outcome(False, "no fresh live pose: is the phone mapping?", done, "lost_pose")
            if _arrived(pose, goal, tol_m, tol_deg):
                return Outcome(True, "arrived", done)
            route = self.twin.plan_route(pose, goal, rehearse=False)
            if not route["approved"]:
                return Outcome(False, f"the twin refused a route from ({pose[0]:.2f}, {pose[1]:.2f}): "
                                      f"{route.get('failure_type')}: {route['reason']}", done)
            if not route["plans"]:
                return Outcome(True, "arrived", done)
            plan = route["plans"][0]
            print(f"route: {route['reason']}; flying plan 1 of {len(route['plans'])}")
            self._show(active=True, waypoints=route["waypoints"], routes=self._shown["routes"] + 1,
                       status=f"{route['reason']}; flying plan 1 of {len(route['plans'])}")
            g = plan["goal"]
            outcome = self.run(plan["commands"], (g["x"], g["y"], g["yaw_deg"]), drift_ok=True)
            done += outcome.commands_done
            if outcome.completed:
                continue
            if outcome.failure_type == "lost_pose" and pauses < POSE_PAUSES:
                pauses += 1
                print("the live pose paused (a map rebuild?): the rover is stopped; waiting for it")
                if self.wait_for_pose() is None:
                    return Outcome(False, f"{outcome.reason}; it did not come back within {POSE_WAIT_S:.0f} s",
                                   done, "lost_pose")
                continue
            if outcome.refused is None:              # a fault, a lost pose, a stall: not the twin's to plan round
                return Outcome(False, outcome.reason, done, outcome.failure_type)
            print(f"{outcome.reason}; looking for a way out")
            self._show(status=f"looking for a way out: {outcome.reason}")
            moved, failure = self._way_out(outcome.refused, tried)
            done += moved
            if failure is not None:
                return Outcome(False, failure.reason, done, failure.failure_type)
        return Outcome(False, f"not within the goal tolerance after {max_plans} plans", done)

    def wait_for_pose(self, timeout_s: float = POSE_WAIT_S):
        """A fresh live pose, waiting up to ``timeout_s`` for one; None if none came."""
        t0 = self.clock()
        while True:
            try:
                return self.pose()
            except (OSError, RuntimeError):
                if self.clock() - t0 > timeout_s:
                    return None
                self.sleep(0.5)

    def _way_out(self, refused: dict, tried: set) -> tuple[int, Outcome | None]:
        """The moves that get the rover past a command the twin refused, tried
        in turn from the live pose, each rehearsed first: for a turn, the same
        heading the other way round, then backing off (or edging forward) to
        turn somewhere else; for a drive, backing off. A move already tried
        from about here is not tried again, so a route that keeps leading
        back stops. (commands flown, None) once one is flown, else a failure."""
        pose = self.wait_for_pose()
        if pose is None:
            return 0, Outcome(False, "no fresh live pose: is the phone mapping?", 0, "lost_pose")
        here = (round(pose[0] / WAY_OUT_CELL_M), round(pose[1] / WAY_OUT_CELL_M))
        speed, units = refused.get("speed", 30), self.twin.rover["distance_units_per_m"]
        kind, size = refused["command"], refused["distance"]

        def drive(command: str, m: float) -> list[dict]:
            return [{"command": command, "speed": speed, "distance": round(m * units)}]

        moves = []
        if kind in ("LEFT", "RIGHT"):
            other = 360 - size
            if 0 < other <= self.twin.rover["max_turn_deg"]:
                moves.append((f"turn {other} deg {'right' if kind == 'LEFT' else 'left'} instead",
                              [{"command": "RIGHT" if kind == "LEFT" else "LEFT", "speed": speed, "distance": other}]))
        if kind != "REV":
            moves += [(f"back off {m:g} m", drive("REV", m)) for m in BACK_OFF_M]
        if kind != "FWD":
            moves.append((f"edge forward {EDGE_M:g} m", drive("FWD", EDGE_M)))
        why = []
        for name, commands in moves:
            if (here, name) in tried:
                continue
            tried.add((here, name))
            outcome = self.run(commands, drift_ok=True)
            if outcome.completed:
                print(f"way out: {name}")
                return outcome.commands_done, None
            if outcome.refused is None:
                return outcome.commands_done, outcome
            why.append(f"{name}: {outcome.reason.split(': ', 1)[-1]}")
        return 0, Outcome(False, f"the twin refused a route from ({pose[0]:.2f}, {pose[1]:.2f}) and every way "
                                 f"out of there: refused {refused['command']} {refused['distance']}"
                                 + (f"; {'; '.join(why)}" if why else "; every way out already tried here"),
                          0, "no_way_out")

    def _fly(self, command: dict, start) -> tuple[str, tuple, float]:
        """Send one command and stop it when the live pose has done it:
        (status, end pose, seconds it took)."""
        kind, t0 = command["command"], self.clock()
        if kind == "STOP":
            return "completed", start, 0.0
        linear = kind in ("FWD", "REV")
        size = command["distance"] / self.twin.rover["distance_units_per_m"] if linear else command["distance"]
        target, moved = (size - STOP_SHORT_M, 0.005) if linear else (size - STOP_SHORT_DEG, 0.5)
        progress, best, best_t, pose, topped_up = 0.0, 0.0, t0, start, False
        self.rover.send(kind, steps(kind, size))
        try:
            while progress < target:
                self.sleep(POLL_S)
                try:
                    last, pose = pose, self.pose()
                except (OSError, RuntimeError) as exc:      # the twin is unreachable, or its pose stale
                    return f"lost the live pose ({exc})", pose, self.clock() - t0
                progress = _along(kind, start, pose) if linear else progress + _turned(kind, last, pose)
                now = self.clock()
                if progress > best + moved:
                    best, best_t, topped_up = progress, now, False
                if (fault := self.rover.fault()) is not None:
                    return f"the rover reported a fault ({fault})", pose, now - t0
                if not topped_up and now - best_t > TOP_UP_S:
                    self.rover.send(kind, steps(kind, size))
                    best_t, topped_up = now, True
                elif topped_up and now - best_t > STALL_S:
                    return (f"no progress for {STALL_S:.0f} s after its steps were sent again "
                            f"({progress:.3f} of {target:.3f})"), pose, now - t0
                if now - t0 > TIMEOUT_S:
                    return f"timed out after {TIMEOUT_S:.0f} s", pose, now - t0
        finally:
            self.rover.stop()
        return "completed", pose, self.clock() - t0

    def _record(self, index, command, start, end, status, seconds, predicted_s) -> None:
        entry = {"t": time.time(), "index": index, "command": command, "status": status,
                 "start": list(start), "end": list(end), "seconds": round(seconds, 3),
                 "twin_predicted_s": predicted_s}
        twin = "not rehearsed" if predicted_s is None else f"twin {predicted_s:.1f} s"
        print(f"  {index}: {command['command']} {command['distance']} -> {status} in {entry['seconds']:.1f} s "
              f"({twin}), at ({end[0]:.3f}, {end[1]:.3f}, {end[2]:.1f})")
        if self.log is not None:
            with open(self.log, "a") as fh:
                fh.write(json.dumps(entry) + "\n")


def live_pose(twin: TwinClient) -> tuple[float, float, float]:
    """The real rover's pose from the twin, refusing a stale one."""
    live = twin.observation()["live_pose"]
    if live is None or live["age_s"] > POSE_MAX_AGE_S:
        raise RuntimeError(f"no fresh live pose from the twin ({live}): is the phone mapping?")
    return live["x"], live["y"], live["yaw_deg"]


def wait_for_pose(twin: TwinClient, timeout_s: float = POSE_WAIT_S, poll_s: float = 0.5) -> tuple[float, float, float]:
    """The live pose; while the mapper is connected but has not anchored and
    sent one yet, waiting up to ``timeout_s``. Without a mapper, at once."""
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            return live_pose(twin)
        except RuntimeError:
            if time.monotonic() >= deadline or not twin.observation()["mapper_connected"]:
                raise
        time.sleep(poll_s)


def _arrived(pose, goal, tol_m: float, tol_deg: float) -> bool:
    if math.hypot(pose[0] - goal[0], pose[1] - goal[1]) > tol_m:
        return False
    return len(goal) < 3 or abs(wrap_deg(pose[2] - goal[2])) <= tol_deg


def _along(kind: str, start, now) -> float:
    """How far a drive has gone along its start heading, in its direction."""
    yaw = math.radians(start[2])
    along = (now[0] - start[0]) * math.cos(yaw) + (now[1] - start[1]) * math.sin(yaw)
    return along if kind == "FWD" else -along


def _turned(kind: str, last, now) -> float:
    """Yaw gained in a turn's direction between two poses."""
    turned = wrap_deg(now[2] - last[2])
    return turned if kind == "LEFT" else -turned


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("plan", type=Path, nargs="?", help="a plan file; or give --to")
    parser.add_argument("--to", type=float, nargs="+", metavar="X Y [YAW_DEG]",
                        help="drive to this goal on a route the twin plans")
    parser.add_argument("--twin", default="http://127.0.0.1:8765")
    parser.add_argument("--rover-ip", default="")
    parser.add_argument("--rover-name", default="", help="the rover's ROVER_NAME, if it sets one")
    parser.add_argument("--level", type=int, default=1, choices=(1, 2, 3),
                        help="wheel speed level: 60, 100 or 140 motor RPM")
    parser.add_argument("--arm", action="store_true", help="move the real rover")
    parser.add_argument("--log", type=Path, default=Path("drive_log.jsonl"))
    parser.add_argument("--route-out", type=Path, help="keep the route being driven here, as it changes")
    parser.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"),
                        help="rehearse from this pose instead of the live one (not with --arm)")
    args = parser.parse_args(argv)
    if args.arm and args.start:
        parser.error("--start is for rehearsing: an armed drive starts where the rover is")
    if (args.plan is None) == (args.to is None):
        parser.error("give either a plan file or --to X Y [YAW_DEG]")
    if args.to is not None and len(args.to) not in (2, 3):
        parser.error("--to takes X Y or X Y YAW_DEG")
    if args.arm and not args.rover_ip:
        parser.error("--arm needs --rover-ip")
    twin = TwinClient(args.twin)
    try:
        start = tuple(args.start) if args.start else wait_for_pose(twin)
    except RuntimeError as exc:
        raise SystemExit(f"{exc} (rehearsing on the offline twin? pass --start X Y YAW_DEG)")
    if args.to is not None:
        if not args.arm:
            route = twin.plan_route(start, tuple(args.to))
            print(json.dumps({k: route.get(k) for k in ("approved", "reason", "failure_type", "length_m",
                                                          "turn_deg", "waypoints")}, indent=1))
            print(f"{len(route['plans'])} plans; not armed: nothing was sent to the rover")
            return
        outcome = Driver(twin, Rover(args.rover_ip, args.level, name=args.rover_name), args.log,
                         route_out=args.route_out).go_to(tuple(args.to))
        print(("done: " if outcome.completed else "stopped: ") + outcome.reason)
        return
    plan = json.loads(args.plan.read_text())
    goal = plan.get("goal")
    goal = (goal["x"], goal["y"], goal["yaw_deg"]) if goal else None
    rehearse = plan.get("rehearse", True)
    if not args.arm and not rehearse:
        print("not armed and not rehearsed: nothing was sent to the rover")
        return
    if not args.arm:
        result = twin.rehearse(start, plan["commands"], goal)
        print(json.dumps({k: result.get(k) for k in ("approved", "reason", "failure_type", "duration_s",
                                                       "final_pose")}, indent=1))
        print("not armed: nothing was sent to the rover" if result["approved"] else
              f"not armed, and the twin refused it: {result.get('failure_type')}: {result['reason']}")
        return
    rover = Rover(args.rover_ip, args.level, name=args.rover_name)
    outcome = Driver(twin, rover, args.log).run(plan["commands"], goal, rehearse=rehearse)
    print(("done: " if outcome.completed else "stopped: ") + outcome.reason)


if __name__ == "__main__":
    main()
