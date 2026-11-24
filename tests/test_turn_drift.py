"""Turns on the spot move the rover's centre: routes allow for a configured
pivot, plan again from where the rover really is, and the pivot can be
measured."""

import math
from dataclasses import replace

import pytest
from support import TEST_CONFIG, saved_map
from test_drive import FakeRover

from rover_twin.client import TwinClient
from rover_twin.mission import planner
from rover_twin.ops import calibrate_turns
from rover_twin.ops.drive import Driver
from rover_twin.twin import offline, route

FLOOR = (-1.0, 3.0, -2.0, 2.0, 0.0)
BOX = (1.0, 1.4, -0.4, 0.4, 0.25)            # across the straight line from the start to (2.4, 0)
PIVOTS = ((0.06, 0.04), (0.05, -0.03))      # LEFT, RIGHT: forward, left of the centre


def with_pivots(cfg, left, right):
    return replace(cfg, rover=replace(cfg.rover, turn_pivot_left_m=left, turn_pivot_right_m=right))


@pytest.fixture
def lab(tmp_path):
    """``lab(*surfaces, cfg=...)``: (client, twin) on an offline twin of those surfaces."""
    servers = []

    def start(*surfaces, cfg=TEST_CONFIG):
        path = saved_map(tmp_path / f"map{len(servers)}.npz", *surfaces)
        twin, server = offline.start(path, cfg, "127.0.0.1", 0)
        servers.append(server)
        return TwinClient(f"http://127.0.0.1:{server.server_address[1]}"), twin

    yield start
    for server in servers:
        server.shutdown()


def error_m(pose, x, y):
    return math.hypot(pose["x"] - x, pose["y"] - y)


def test_a_turn_about_a_pivot_moves_the_centre_round_it():
    rover = with_pivots(TEST_CONFIG, (0.1, 0.0), (0.0, 0.1)).rover
    # LEFT 90 about a point 0.1 m ahead: the centre swings to its right and forward.
    assert route.turn_shift(rover, 0.0, 90.0) == pytest.approx((0.1, -0.1))
    # The same turn facing +y is the same shift, turned with the rover.
    assert route.turn_shift(rover, 90.0, 90.0) == pytest.approx((0.1, 0.1))
    # RIGHT 180 about a point 0.1 m to the left: the centre ends 0.2 m to the left.
    assert route.turn_shift(rover, 0.0, -180.0) == pytest.approx((0.0, 0.2))
    assert route.turn_shift(TEST_CONFIG.rover, 0.0, 90.0) == (0.0, 0.0)


def test_the_offline_rover_turns_about_the_configured_pivot(lab):
    cfg = with_pivots(TEST_CONFIG, *PIVOTS)
    client, _ = lab(FLOOR, cfg=cfg)
    for command, turn, heading in (("LEFT", 90, 0.0), ("RIGHT", 90, 0.0), ("LEFT", 45, 90.0)):
        result = client.rehearse((0.0, 0.0, heading), [{"command": command, "speed": 30, "distance": turn}])
        dx, dy = route.turn_shift(cfg.rover, heading, turn if command == "LEFT" else -turn)
        assert error_m(result["final_pose"], dx, dy) < 0.01, (command, turn, result["final_pose"])
        assert result["approved"], result["reason"]          # nominal_end allows for the pivot too


def test_routes_allow_for_the_pivot_and_arrive_on_the_goal(lab):
    cfg = with_pivots(TEST_CONFIG, *PIVOTS)
    client, _ = lab(FLOOR, BOX, cfg=cfg)
    goal = (2.4, 0.0, 90.0)
    aimed = client.plan_route((0.0, 0.0, 0.0), goal)
    assert aimed["approved"], aimed["reason"]
    assert all(r["approved"] for r in aimed["rehearsals"])      # every corner where it was aimed
    assert error_m(aimed["rehearsals"][-1]["final_pose"], 2.4, 0.0) < 0.02

    # The same route planned as if turns were about the centre ends off the goal on this rover.
    blind, _ = lab(FLOOR, BOX)
    plans = blind.plan_route((0.0, 0.0, 0.0), goal, rehearse=False)["plans"]
    pose = (0.0, 0.0, 0.0)
    for plan in plans:
        end = client.rehearse(pose, plan["commands"], (plan["goal"]["x"], plan["goal"]["y"],
                                                       plan["goal"]["yaw_deg"]))["final_pose"]
        pose = (end["x"], end["y"], end["yaw_deg"])
    assert error_m(end, 2.4, 0.0) > 0.08


def test_a_route_ends_its_plans_at_corners(lab):
    client, _ = lab(FLOOR, BOX)
    found = client.plan_route((0.0, 0.0, 0.0), (2.4, 0.0, 90.0), rehearse=False)
    turns = [[c["command"] in ("LEFT", "RIGHT") for c in p["commands"]] for p in found["plans"]]
    assert len(found["plans"]) == len(found["waypoints"]) - 1
    for k, kinds in enumerate(turns):
        last = k == len(turns) - 1
        # a turn only first (and, on the last plan, the goal heading's at the end)
        assert not any(kinds[1:-1] if last else kinds[1:]), found["plans"][k]


def test_drift_the_planner_does_not_know_is_planned_again_from_where_the_rover_ended(lab):
    client, twin = lab(FLOOR, BOX)
    # The sim rover's RIGHT turns wander past the goal tolerance; the planner is not told. (Its
    # final LEFT turn wanders less than the tolerance: drift beyond it on the last turn cannot be
    # planned out after the fact, only calibrated.)
    twin.rover._pivots = ((0.04, 0.03), (0.13, -0.08))
    found = client.plan_route((0.0, 0.0, 0.0), (2.4, 0.0, 90.0))
    assert found["approved"], found["reason"]
    assert found["replans"] >= 1
    assert any(r.get("failure_type") == "goal_not_reached" for r in found["rehearsals"])  # a plan missed, then planned on
    end = found["rehearsals"][-1]["final_pose"]
    assert error_m(end, 2.4, 0.0) <= client.rover["goal_tolerance"][0]
    assert abs(end["yaw_deg"] - 90.0) <= client.rover["goal_tolerance"][1]
    assert len(found["plans"]) == len(found["rehearsals"])


def test_a_collision_is_still_refused_not_planned_on(lab):
    client, twin = lab(FLOOR, BOX)
    twin.rover._pivots = ((0.0, 0.45), (0.0, -0.45))          # swings the rover into the box
    found = client.plan_route((0.5, -0.9, 0.0), (2.4, 0.0))
    assert not found["approved"]
    assert found["failure_type"] != "goal_not_reached"


def test_a_start_drift_left_inside_the_clearance_leaves_by_the_nearest_free_point(lab):
    client, _ = lab(FLOOR, BOX)
    reach = math.hypot(TEST_CONFIG.rover.footprint_half_length_m, TEST_CONFIG.rover.footprint_half_width_m)
    start = (BOX[0] - reach - 0.03, 0.0, 0.0)                 # clear of the box, inside its clearance
    assert client.route_costs([start[:2]])["blocked"][0] is not None
    found = client.plan_route(start, (2.4, 0.0))
    assert found["approved"], found["reason"]
    deep = (BOX[0] - reach + 0.05, 0.0, 0.0)                  # closer than turning allows: still refused
    assert client.plan_route(deep, (2.4, 0.0))["failure_type"] == "start_blocked"


class DriftingRover(FakeRover):
    """The real rover, whose turns swing its centre round a pivot off it."""

    def __init__(self, pivot):
        super().__init__()
        self.pivot = pivot

    def sleep(self, s):
        x, y, yaw = self.pose
        super().sleep(s)
        if self.twist[1] and self.fault() is None:
            w = math.radians(3.0 * self.twist[1])
            px, py = self.pivot
            fwd, left = w * py * s, -w * px * s
            h = math.radians(yaw)
            nx, ny, nyaw = self.pose
            self.pose = (nx + fwd * math.cos(h) - left * math.sin(h), ny + fwd * math.sin(h) + left * math.cos(h), nyaw)


def test_a_drive_the_rover_drifts_off_is_planned_again_not_stopped(lab, tmp_path):
    client, _ = lab(FLOOR, BOX)
    rover = DriftingRover((0.12, 0.08))                         # a 90 deg turn moves its centre ~20 cm
    driver = Driver(client, rover, tmp_path / "log.jsonl", pose=lambda: rover.pose,
                    clock=lambda: rover.t, sleep=rover.sleep)
    outcome = driver.go_to((2.4, 0.0))
    assert outcome.completed, outcome.reason
    assert math.hypot(rover.pose[0] - 2.4, rover.pose[1]) <= client.rover["goal_tolerance"][0]


def test_a_job_dropped_for_a_refused_leg_says_so_not_no_route():
    refused = [{"from": "A", "to": "C", "failure_type": "goal_not_reached", "reason": "plan 0: Final pose error 0.167 m"}]
    job = {"id": "C", "status": "skipped_infeasible", "reasons": ["no route on the twin's map"]}
    explained = planner._explained(job, refused)
    assert explained["reasons"] == ["the twin refused to rehearse its legs: A to C "
                                    "(goal_not_reached: plan 0: Final pose error 0.167 m)"]
    other = {"id": "D", "status": "skipped_infeasible", "reasons": ["no route on the twin's map"]}
    assert planner._explained(other, refused) == other           # D had no refused leg: there was no route


def test_the_calibration_recovers_a_pivot_and_tells_scatter_from_it(lab, tmp_path):
    cfg = with_pivots(TEST_CONFIG, *PIVOTS)
    client, _ = lab(FLOOR, cfg=cfg)

    def turn(command, pose):
        end = client.rehearse(pose, [command])["final_pose"]
        return tuple(pose), (end["x"], end["y"], end["yaw_deg"])

    samples = calibrate_turns.measure(turn, (0.5, 0.0, 0.0), 1, say=lambda *_: None)
    fits = calibrate_turns.report(samples, say=lambda *_: None)
    for command, pivot in zip(("LEFT", "RIGHT"), PIVOTS):
        assert fits[command]["pivot_m"] == pytest.approx(pivot, abs=0.01)
        assert fits[command]["verdict"].startswith("systematic")

    import random
    rng = random.Random(1)
    noise = [{**s, "shift_m": [rng.gauss(0, 0.04), rng.gauss(0, 0.04)]} for s in samples * 3]
    assert calibrate_turns.fit_pivot([s for s in noise if s["command"] == "LEFT"])["rms_m"] > 0.03
    assert calibrate_turns.verdict(calibrate_turns.fit_pivot(
        [s for s in noise if s["command"] == "LEFT"])).startswith("mostly scatter")
