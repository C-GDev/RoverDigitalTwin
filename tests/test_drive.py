import json
import math

import pytest
from support import TEST_CONFIG, saved_map

from rover_twin.client import TwinClient
from rover_twin.ops.drive import Driver
from rover_twin.twin import offline


class FakeRover:
    """The real rover as the drive loop sees it: commands in, a live pose that
    moves at the real rover's pace, and a controller that can report a fault."""

    def __init__(self, fault_after_s=math.inf):
        self.t, self.pose = 0.0, (0.0, 0.0, 0.0)
        self.twist, self.sent, self.fault_after_s = (0.0, 0.0), [], fault_after_s

    def send(self, command, step_count=0):
        self.sent.append(command)
        self.twist = {"FWD": (1, 0), "REV": (-1, 0), "LEFT": (0, 1), "RIGHT": (0, -1), "STOP": (0, 0)}[command]

    def stop(self):
        self.send("STOP")

    def fault(self):
        return "Timeout7" if self.t > self.fault_after_s and self.twist != (0, 0) else None

    def sleep(self, s):        # time passes: the rover moves 0.035 m/s or turns 3 deg/s
        x, y, yaw = self.pose
        if self.fault() is None:
            v, w = 0.035 * self.twist[0], 3.0 * self.twist[1]
            x, y = x + v * s * math.cos(math.radians(yaw)), y + v * s * math.sin(math.radians(yaw))
            yaw += w * s
        self.pose, self.t = (x, y, yaw), self.t + s


@pytest.fixture
def twin(tmp_path):
    path = saved_map(tmp_path / "map.npz", (-1.0, 3.0, -1.5, 1.5, 0.0), (1.5, 1.8, -0.15, 0.15, 0.25))
    _, server = offline.start(path, TEST_CONFIG, "127.0.0.1", 0)
    yield TwinClient(f"http://127.0.0.1:{server.server_address[1]}")
    server.shutdown()


def drive(twin, rover, tmp_path, plan):
    driver = Driver(twin, rover, tmp_path / "log.jsonl", pose=lambda: rover.pose,
                    clock=lambda: rover.t, sleep=rover.sleep)
    return driver.run(plan)


def test_a_plan_is_flown_command_by_command_on_the_live_pose(twin, tmp_path):
    rover = FakeRover()
    outcome = drive(twin, rover, tmp_path, [twin.forward(0.5), twin.left(90), twin.forward(0.3)])
    assert outcome.completed, outcome.reason
    x, y, yaw = rover.pose
    assert (x, y) == pytest.approx((0.5, 0.3), abs=0.02)
    assert yaw == pytest.approx(90.0, abs=1.5)      # stopped short for the coast this fake does not have
    log = [json.loads(line) for line in (tmp_path / "log.jsonl").read_text().splitlines()]
    assert [e["status"] for e in log] == ["completed"] * 3
    assert log[0]["seconds"] == pytest.approx(0.49 / 0.035, abs=0.2)       # the rover's pace, not the twin's
    assert rover.sent[-1] == "STOP"


def test_without_a_goal_a_turn_that_drifts_does_not_refuse_the_next(twin, tmp_path):
    class Wandering(FakeRover):          # a turn in place that walks the rover sideways, as the real one does
        def sleep(self, s):
            super().sleep(s)
            if self.twist[1]:
                x, y, yaw = self.pose
                self.pose = (x - 0.006 * s, y, yaw)

    rover = Wandering()
    outcome = drive(twin, rover, tmp_path, [twin.left(90)] * 4)
    assert outcome.completed, outcome.reason
    assert rover.pose[0] < -0.5           # well past the goal tolerance from where it started


def test_unrehearsed_turns_fly_where_the_twin_would_refuse(twin, tmp_path):
    rover = FakeRover()
    rover.pose = (-0.9, 0.0, 0.0)               # at the edge of the map: half the footprint unseen
    assert not drive(twin, rover, tmp_path, [twin.left(90)]).completed
    driver = Driver(twin, rover, tmp_path / "log.jsonl", pose=lambda: rover.pose, clock=lambda: rover.t,
                    sleep=rover.sleep)
    outcome = driver.run([twin.left(90)] * 4, rehearse=False)
    assert outcome.completed, outcome.reason
    assert rover.pose[2] == pytest.approx(360.0, abs=6.0) and rover.sent[-1] == "STOP"
    assert json.loads((tmp_path / "log.jsonl").read_text().splitlines()[-1])["twin_predicted_s"] is None


def test_a_drive_stops_where_the_twin_or_the_rover_says_so(twin, tmp_path):
    rover = FakeRover()
    refused = drive(twin, rover, tmp_path, [twin.forward(1.3)])          # into the box ahead
    assert not refused.completed and "collision" in refused.reason and rover.sent == ["STOP"]

    rover = FakeRover(fault_after_s=2.0)
    stopped = drive(twin, rover, tmp_path, [twin.forward(0.5)])
    assert not stopped.completed and "fault" in stopped.reason and rover.sent[-1] == "STOP"

    rover, reads = FakeRover(), iter(range(20))

    def pose():                                  # the twin answers, then stops answering
        if next(reads) >= 10:
            raise OSError("timed out")
        return rover.pose

    lost = Driver(twin, rover, tmp_path / "log.jsonl", pose=pose, clock=lambda: rover.t,
                  sleep=rover.sleep).run([twin.forward(0.5)])
    assert not lost.completed and "lost the live pose" in lost.reason and rover.sent[-1] == "STOP"


class Slipping(FakeRover):
    """A rover whose firmware stops by itself once the steps it was sent are
    spent, on wheels that slip: each degree costs ``steps_per_deg`` steps."""

    def __init__(self, steps_per_deg):
        super().__init__()
        self.steps_per_deg, self.budget_deg, self.steps = steps_per_deg, 0.0, []

    def send(self, command, step_count=0):
        super().send(command, step_count)
        self.steps.append(step_count)
        self.budget_deg = step_count / self.steps_per_deg if self.steps_per_deg else 0.0

    def sleep(self, s):
        turned = min(3.0 * s, self.budget_deg) if self.twist[1] else 0.0
        self.budget_deg -= turned
        x, y, yaw = self.pose
        self.pose, self.t = (x, y, yaw + self.twist[1] * turned), self.t + s


def test_a_turn_whose_steps_run_out_is_sent_them_again(twin, tmp_path):
    rover = Slipping(steps_per_deg=430)       # smooth wheels: a 90 deg turn's steps reach about 70 deg
    outcome = drive(twin, rover, tmp_path, [twin.left(90)] * 2)
    assert outcome.completed, outcome.reason
    assert rover.pose[2] == pytest.approx(180.0, abs=3.0)
    assert rover.sent.count("LEFT") == 4      # each turn topped up once


def test_a_rover_that_stays_put_after_its_steps_again_is_stuck(twin, tmp_path):
    rover = Slipping(steps_per_deg=0)         # wheels spinning, or blocked: it never turns
    outcome = drive(twin, rover, tmp_path, [twin.left(90)])
    assert not outcome.completed and "no progress" in outcome.reason
    assert rover.sent.count("LEFT") == 2 and rover.sent[-1] == "STOP"     # one top-up, then given up


class Watched(TwinClient):
    """The twin, noting what the driver asks it to rehearse and plan."""

    def __init__(self, url):
        super().__init__(url)
        self.rehearsed, self.routes = [], []

    def rehearse(self, start, commands, goal=None):
        self.rehearsed.append([c["command"] for c in commands])
        return super().rehearse(start, commands, goal)

    def plan_route(self, start, goal, speed=None, rehearse=True):
        self.routes.append(rehearse)
        return super().plan_route(start, goal, speed, rehearse)


def test_each_command_is_rehearsed_on_its_own_just_before_it_is_sent(twin, tmp_path):
    watched, rover = Watched(twin.url), FakeRover()
    outcome = drive(watched, rover, tmp_path, [twin.forward(0.5), twin.left(90), twin.forward(0.3)])
    assert outcome.completed, outcome.reason
    assert watched.rehearsed == [["FWD"], ["LEFT"], ["FWD"]]


def test_a_route_is_flown_without_rehearsing_it_whole_first(twin, tmp_path):
    watched, rover = Watched(twin.url), FakeRover()
    driver = Driver(watched, rover, tmp_path / "log.jsonl", pose=lambda: rover.pose, clock=lambda: rover.t,
                    sleep=rover.sleep)
    outcome = driver.go_to((2.4, 0.0))                   # past the box
    assert outcome.completed, outcome.reason
    assert watched.routes and not any(watched.routes)    # every route only planned
    assert all(len(r) == 1 for r in watched.rehearsed)   # and every command rehearsed alone


def refusing(base, when):
    """The twin, refusing (a collision) any single command ``when(start, command)`` says."""
    class Refusing(Watched):
        def rehearse(self, start, commands, goal=None):
            self.rehearsed.append([c["command"] for c in commands])
            if when(start, commands[0]):
                return {"approved": False, "reason": "Predicted collision.", "failure_type": "collision",
                        "step_results": []}
            return TwinClient.rehearse(self, start, commands, goal)
    return Refusing(base.url)


def go(twin, rover, tmp_path, goal):
    driver = Driver(twin, rover, tmp_path / "log.jsonl", pose=lambda: rover.pose, clock=lambda: rover.t,
                    sleep=rover.sleep)
    return driver.go_to(goal)


def test_a_command_the_twin_only_expects_to_drift_is_flown(twin, tmp_path):
    class Drifting(Watched):
        def rehearse(self, start, commands, goal=None):
            result = super().rehearse(start, commands, goal)
            if commands[0]["command"] in ("LEFT", "RIGHT"):     # every turn ends 16 cm off, hitting nothing
                return {**result, "approved": False, "failure_type": "goal_not_reached",
                        "reason": "Final pose error 0.160 m, yaw error 0.2 deg"}
            return result

    watched, rover = Drifting(twin.url), FakeRover()
    outcome = go(watched, rover, tmp_path, (0.0, 1.0))           # to the left: a turn, then a drive
    assert outcome.completed, outcome.reason
    assert "LEFT" in rover.sent and len(watched.routes) <= 3


def test_a_refused_turn_is_made_the_other_way_round(twin, tmp_path):
    watched, rover = refusing(twin, lambda start, c: c["command"] == "RIGHT"), FakeRover()
    outcome = go(watched, rover, tmp_path, (0.0, -1.0))          # to the right
    assert outcome.completed, outcome.reason
    assert "RIGHT" not in rover.sent and [c for c in rover.sent if c != "STOP"][0] == "LEFT"
    assert math.hypot(rover.pose[0], rover.pose[1] + 1.0) <= watched.rover["goal_tolerance"][0]


def test_a_rover_boxed_in_where_it_stands_backs_off_and_turns_there(twin, tmp_path):
    def boxed(start, command):           # no turn either way from the start spot
        return command["command"] in ("LEFT", "RIGHT") and math.hypot(start[0], start[1]) < 0.1

    watched, rover = refusing(twin, boxed), FakeRover()
    outcome = go(watched, rover, tmp_path, (0.0, -1.0))
    assert outcome.completed, outcome.reason
    moves = [c for c in rover.sent if c != "STOP"]
    assert moves[0] == "REV" and set(moves[1:]) <= {"RIGHT", "LEFT", "FWD"}


def test_a_spot_with_no_way_out_stops_the_route_without_looping(twin, tmp_path):
    watched, rover = refusing(twin, lambda start, c: True), FakeRover()
    outcome = go(watched, rover, tmp_path, (2.4, 0.0))
    assert not outcome.completed and outcome.reason.startswith("the twin refused a route")
    assert outcome.failure_type == "no_way_out" and "back off 0.25 m" in outcome.reason
    assert len(watched.routes) == 1 and set(rover.sent) == {"STOP"}       # nothing moved


def test_a_live_pose_that_pauses_mid_turn_stops_the_rover_and_the_drive_carries_on(twin, tmp_path):
    rover = FakeRover()
    gap = {"from": 8.0, "to": 11.0}         # the mapper holds the pose 3 s while it rebuilds the map

    def pose():
        if gap["from"] <= rover.t < gap["to"]:
            raise RuntimeError("no fresh live pose from the twin")
        return rover.pose

    driver = Driver(twin, rover, tmp_path / "log.jsonl", pose=pose, clock=lambda: rover.t, sleep=rover.sleep)
    outcome = driver.go_to((0.0, -1.0))      # a right turn first
    assert outcome.completed, outcome.reason
    log = [json.loads(line) for line in (tmp_path / "log.jsonl").read_text().splitlines()]
    assert log[0]["status"].startswith("lost the live pose") and log[-1]["status"] == "completed"
    assert math.hypot(rover.pose[0], rover.pose[1] + 1.0) <= twin.rover["goal_tolerance"][0]


def test_a_live_pose_that_never_comes_back_stops_the_drive(twin, tmp_path):
    rover = FakeRover()

    def pose():
        if rover.t >= 8.0:
            raise RuntimeError("no fresh live pose from the twin")
        return rover.pose

    driver = Driver(twin, rover, tmp_path / "log.jsonl", pose=pose, clock=lambda: rover.t, sleep=rover.sleep)
    outcome = driver.go_to((0.0, -1.0))
    assert not outcome.completed and outcome.failure_type == "lost_pose" and "did not come back" in outcome.reason
    assert rover.sent[-1] == "STOP"


def test_the_route_being_driven_is_kept_for_the_map_as_it_changes(twin, tmp_path):
    rover, seen = FakeRover(), []
    out = tmp_path / "route.json"
    driver = Driver(twin, rover, tmp_path / "log.jsonl", pose=lambda: rover.pose, clock=lambda: rover.t,
                    sleep=rover.sleep, route_out=out)
    show = driver._show

    def watched(**fields):
        show(**fields)
        seen.append(json.loads(out.read_text()))

    driver._show = watched
    outcome = driver.go_to((2.4, 0.0))                      # round the box: a corner, so planned again
    assert outcome.completed, outcome.reason
    flying = [s for s in seen if s["active"]]
    assert len(flying) >= 2 and all(len(s["waypoints"]) >= 2 for s in flying)
    assert flying[0]["waypoints"] != flying[-1]["waypoints"]           # it changed on the way
    assert [s["routes"] for s in flying] == list(range(1, len(flying) + 1))
    final = json.loads(out.read_text())
    assert final["active"] is False and final["completed"] and final["goal"] == [2.4, 0.0]
