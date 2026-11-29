import json
import time
import urllib.request
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading

import pytest
from support import TEST_CONFIG, saved_map

from rover_twin.mapper import main as mapper_main
from rover_twin.ops import camera_scan
from rover_twin.ops import dashboard as dash
from rover_twin.ops.camera_scan import scan_target, spin
from rover_twin.ops.rover import Camera, RoverError
from rover_twin.twin import offline


class FakeController:
    """The rover's controller as far as the camera goes: camera_action posts
    and GET /camera_position, from a camera that turns 18 deg/s (level 3)."""

    def __init__(self):
        self.angle, self.target, self.posted, self.deaf = 0.0, 0.0, [], False
        self.zero, self.takes_forward = 0.0, True      # where the camera really points: angle + zero
        controller = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                controller._advance()
                body = json.dumps({"angle_deg": round(controller.angle, 1), "steps": round(controller.angle * 8600 / 360),
                                   "moving": controller.angle != controller.target, "age_s": 0.1}).encode()
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                action = json.loads(self.rfile.read(int(self.headers["Content-Length"])))["camera_action"]
                controller.posted.append(action)
                if controller.deaf:
                    pass
                elif action["command"] == "GOTO":
                    controller.target = action["angle"]
                elif action["command"] == "STOP":
                    controller.target = controller.angle
                elif action["command"] == "SET_FORWARD" and controller.takes_forward:
                    controller.zero += controller.angle
                    controller.angle = controller.target = 0.0
                body = b'{"status": 200}'
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *_):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.t = time.monotonic()
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.camera = Camera("127.0.0.1", port=self.server.server_address[1])

    @property
    def physical(self):
        return self.angle + self.zero

    def _advance(self, step=30.0):
        """Each position read, the camera has turned another ``step`` deg toward its target."""
        delta = self.target - self.angle
        self.angle = self.target if abs(delta) <= step else self.angle + step * (1 if delta > 0 else -1)


@pytest.fixture
def controller():
    c = FakeController()
    yield c
    c.server.shutdown()


def test_a_scan_turns_back_toward_forward_so_it_stays_within_the_controllers_limit():
    assert scan_target(0.0) == 360.0
    assert scan_target(360.0) == 0.0
    assert scan_target(-90.0) == 270.0
    assert scan_target(90.0) == -270.0


def test_the_camera_turns_a_full_turn_and_finishes_by_itself(controller):
    said = []
    assert spin(controller.camera, 3, sleep=lambda s: None, say=said.append) == 360.0
    assert controller.posted == [{"command": "GOTO", "speed": 3, "angle": 360.0}]   # no STOP: it stopped itself
    assert "turning left to 360.0" in said[0]
    assert spin(controller.camera, 3, sleep=lambda s: None, say=said.append) == 0.0          # and back
    assert controller.posted[-1]["angle"] == 0.0


def test_a_camera_that_does_not_move_is_stopped(controller):
    controller.deaf = True                                      # the Arduino ignores its commands
    t = iter(range(1000))
    with pytest.raises(RoverError, match="did not start turning"):
        spin(controller.camera, 1, clock=lambda: float(next(t)), sleep=lambda s: None, say=lambda m: None)
    assert controller.posted[-1] == {"command": "STOP"}


def test_the_camera_refuses_more_than_a_turn_either_way(controller):
    with pytest.raises(ValueError):
        controller.camera.goto(400.0)
    assert controller.posted == []


def test_the_dashboards_scan_turns_the_camera_not_the_rover(tmp_path, monkeypatch, controller):
    monkeypatch.setattr(dash, "STATE", tmp_path)
    init = Camera.__init__                                     # the rover's port is 5000; the fake's is not
    monkeypatch.setattr(Camera, "__init__", lambda self, ip, **kw: init(self, ip, port=controller.server.server_address[1]))

    class Phone:
        sent = []

        def send(self, kind):
            self.sent.append(kind)
            return True

    phone = Phone()
    control = mapper_main.serve_control(phone, 0, lambda: None)
    _, twin = offline.start(saved_map(tmp_path / "map.npz", (-1.0, 1.0, -1.0, 1.0, 0.0)), TEST_CONFIG, "127.0.0.1", 0)
    cfg = replace(TEST_CONFIG, phone=replace(TEST_CONFIG.phone, control_port=control.server_address[1]))
    board = dash.Dashboard(cfg, f"http://127.0.0.1:{twin.server_address[1]}")
    try:
        with pytest.raises(ValueError, match="rover's IP"):
            board.start_motion({"kind": "scan", "arm": True})
        board.start_motion({"kind": "scan", "arm": True, "rover_ip": "127.0.0.1", "level": 2})
        args = board.motion.popen.args
        assert args[2] == "rover_twin.ops.camera_scan" and "--arm" in args and args[args.index("--level") + 1] == "2"
        assert "rover_twin.ops.drive" not in args and len(phone.sent) == 1         # the phone was told to scan
        board.motion.popen.wait(30)

        # In-process, as the subprocess would: offline there is no live pose,
        # so the map never anchors and the camera is never sent anything.
        with pytest.raises(SystemExit, match="no fresh live pose"):
            camera_scan.main(["--twin", board.twin_url, "--rover-ip", "127.0.0.1", "--arm"])
        assert controller.posted == []

        assert board.camera_position("127.0.0.1") == (200, controller.camera.position())
        with pytest.raises(ValueError):
            board.camera_forward({"rover_ip": "127.0.0.1"})                         # disarmed
        controller.target = controller.angle = 90.0
        board.camera_forward({"rover_ip": "127.0.0.1", "arm": True, "level": 3})
        assert controller.posted[-1] == {"command": "GOTO", "speed": 3, "angle": 0.0}
        board.stop_motion("127.0.0.1")
        assert controller.posted[-1] == {"command": "STOP"}                        # STOP reaches the camera too
    finally:
        control.shutdown()
        twin.shutdown()


class Twin:
    """The live pose as the twin serves it: a rover that stands still, its
    heading as the camera's and the mapper's mount correction make it."""

    def __init__(self, camera_off_deg):
        self.camera_off, self.mount_yaw = camera_off_deg, 0.0

    def observation(self):
        return {"live_pose": {"x": 0.30, "y": -0.20, "yaw_deg": 5.0 + self.camera_off - self.mount_yaw,
                              "age_s": 0.1, "rev": 1}}

    def correct(self, deg):
        self.mount_yaw += deg


def straighten_with(controller, twin, angle):
    lines = []
    sent = camera_scan.straighten(controller.camera, twin, (0.30, -0.20, 5.0), angle, twin.correct,
                                  sleep=lambda s: None, say=lines.append)
    return sent, lines


def following(controller, play_deg):
    """A twin whose camera points where the controller turned it, plus the play it came back with."""
    class Following(Twin):
        def observation(self):
            self.camera_off = play_deg + controller.physical - controller.end
            return super().observation()

    controller.end = controller.physical
    return Following(play_deg)


def test_a_camera_back_left_of_where_it_started_is_turned_back_and_counted_from_there(controller):
    twin = following(controller, 1.3)          # back from a turn right (at 0), 1.3 deg left of where it started
    sent, lines = straighten_with(controller, twin, 0.0)
    assert controller.posted[0] == {"command": "GOTO", "speed": 1, "angle": -1.3}
    assert controller.posted[-1] == {"command": "SET_FORWARD"} and controller.camera.position()["angle_deg"] == 0.0
    assert sent == 0.0 and abs(twin.observation()["live_pose"]["yaw_deg"] - 5.0) < 0.05


def test_a_camera_short_at_the_end_of_a_turn_left_is_counted_from_there_and_turned_on(controller):
    controller.angle = controller.target = 360.0
    twin = following(controller, -2.9)         # +360 by the controller, 2.9 deg short by the phone (28 Nov)
    sent, lines = straighten_with(controller, twin, 360.0)
    assert controller.posted[:2] == [{"command": "SET_FORWARD"}, {"command": "GOTO", "speed": 1, "angle": 2.9}]
    assert controller.posted[-1] == {"command": "SET_FORWARD"}
    assert sent == 0.0 and abs(twin.observation()["live_pose"]["yaw_deg"] - 5.0) < 0.05
    assert controller.camera.position()["angle_deg"] == 0.0


def test_what_the_pan_motor_cannot_turn_back_the_mapper_takes_as_the_cameras_heading(controller):
    controller.angle = controller.target = 360.0
    controller.takes_forward = False           # an older controller: no SET_FORWARD
    twin = following(controller, -2.9)
    sent, lines = straighten_with(controller, twin, 360.0)
    assert [a["command"] for a in controller.posted] == ["SET_FORWARD"] and sent == pytest.approx(-2.9)
    assert twin.observation()["live_pose"]["yaw_deg"] == pytest.approx(5.0)
    assert any("did not take SET_FORWARD" in line for line in lines)


def test_a_rover_that_moved_or_a_camera_turned_by_hand_is_left_alone(controller):
    twin = Twin(25.0)
    sent, lines = straighten_with(controller, twin, 0.0)
    assert sent == 0.0 and controller.posted == [] and "not corrected" in lines[0]


def test_a_camera_the_controller_stops_a_little_short_is_taken_as_done(controller):
    said = []
    controller.target_cap = 356.0
    advance = controller._advance

    def capped(step=30.0):                      # the Arduino stops at 356 of a 360 GOTO
        controller.target = min(controller.target, controller.target_cap)
        advance(step)

    controller._advance = capped
    assert spin(controller.camera, 3, sleep=lambda s: None, say=said.append) == 356.0
    assert any("taking it as done" in line for line in said)
