"""Operator dashboard: start the twin, watch the map, the rover, the phone's
camera and the twin's view, and run a 360 scan, a drive or a mission, behind an arm switch. The scan turns the
camera's pan motor a full turn while the rover stands still (``rover_twin.ops.camera_scan``); a drive is rehearsed
first; a mission (``rover_twin.ops.mission``) asks the operator on the page and is answered from there.

    scripts/dashboard.sh                # prints http://<workstation>:8090

Drives go through the drive tool (``rover_twin.ops.drive``): every command
is rehearsed on the live map first and stopped on the live pose, and while
disarmed the plan is only rehearsed. The page loads disarmed. It listens on
every interface for the lab network; set APP_USERNAME and APP_PASSWORD
before exposing it any further. Through a Cloudflare tunnel, plain HTTP is
redirected to HTTPS before the login is asked for.
"""

from __future__ import annotations

import base64
import json
import mimetypes
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.parse import parse_qs, unquote, urlparse
from urllib.request import Request, urlopen

from rover_twin import config
from rover_twin.ops.rover import Camera, Rover, RoverError

REPO = Path(__file__).resolve().parents[3]
STATIC = REPO / "dashboard"
STATE = Path(os.environ.get("DASHBOARD_STATE_DIR", f"/tmp/rover_twin_dashboard-{os.getuid()}"))  # per account
SPEED = 30                                   # the twin's command speed; the real rover's is --level
COMMANDS = ("FWD", "REV", "LEFT", "RIGHT")
EXAMPLE_MISSION = REPO / "docs" / "examples" / "lab_mission.json"
ASK = "ASK: "                                # how the mission tool asks (--prompts)


class Job:
    """One child process and the tail of its output. Stopped like Ctrl-C in a
    terminal (SIGINT to its whole process group), which the drive tool answers
    by stopping the rover and rover_twin.sh by stopping mapper and twin.
    A job started with ``answers`` reads them on stdin: its ``ASK: `` lines
    are questions, and ``answer`` sends the reply."""

    def __init__(self, name: str) -> None:
        self.name, self.popen, self.lock = name, None, threading.Lock()
        self.lines: deque[str] = deque(maxlen=300)
        self.prompt: str | None = None

    def running(self) -> bool:
        return self.popen is not None and self.popen.poll() is None

    def start(self, cmd: list[str], answers: bool = False) -> None:
        with self.lock:
            if self.running():
                raise RuntimeError(f"{self.name} is already running")
            self.lines.clear()
            self.prompt = None
            self.popen = subprocess.Popen(cmd, cwd=REPO, env={**os.environ, "PYTHONUNBUFFERED": "1"},
                                          stdin=subprocess.PIPE if answers else subprocess.DEVNULL,
                                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
        threading.Thread(target=self._pump, args=(self.popen,), daemon=True).start()

    def answer(self, text: str) -> None:
        with self.lock:
            popen = self.popen
            if not self.running() or self.prompt is None or popen.stdin is None:
                raise RuntimeError("nothing is waiting for an answer")
            self.lines.append(f"> {text or '(Enter)'}")
            self.prompt = None
            try:
                popen.stdin.write((text.replace("\n", " ") + "\n").encode())
                popen.stdin.flush()
            except OSError as exc:
                raise RuntimeError(f"{self.name} is not listening: {exc}") from exc

    def stop(self) -> None:
        """Until the whole group is gone, not just its leader: a child left
        behind keeps its ports, and the next start cannot use them."""
        popen = self.popen
        if popen is None:
            return
        for sig, grace_s in ((signal.SIGINT, 25.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(popen.pid, sig)
            except ProcessLookupError:
                return
            deadline = time.monotonic() + grace_s
            while time.monotonic() < deadline:
                popen.poll()                      # reap the leader, or the group lives on as its zombie
                try:
                    os.killpg(popen.pid, 0)
                except ProcessLookupError:
                    return
                time.sleep(0.2)

    def status(self) -> dict:
        running = self.running()
        return {"running": running, "returncode": None if self.popen is None else self.popen.poll(),
                "log": list(self.lines)[-120:], "prompt": self.prompt if running else None}

    def _pump(self, popen: subprocess.Popen) -> None:
        for raw in popen.stdout:
            line = raw.decode("utf-8", "replace").rstrip("\n")
            if line.startswith(ASK):
                self.prompt = line[len(ASK):]
            self.lines.append(line)


class Dashboard:
    def __init__(self, cfg: config.Config, twin_url: str) -> None:
        self.cfg, self.twin_url = cfg, twin_url.rstrip("/")
        self.twin, self.motion = Job("twin"), Job("motion")
        self.motion_kind: str | None = None          # "scan", "drive" or "mission"
        STATE.mkdir(parents=True, exist_ok=True)

    def status(self) -> dict:
        code, body = self.twin_get("/observation", 2.0)
        plan, route = STATE / "mission_plan.json", STATE / "route.json"
        return {"twin_job": self.twin.status(), "motion_job": {**self.motion.status(), "kind": self.motion_kind},
                "observation": json.loads(body) if code == 200 else None,
                "rover_ip": os.environ.get("ROVER_IP", ""),
                "mission_plan_mtime": plan.stat().st_mtime if plan.is_file() else None,
                "route_mtime": route.stat().st_mtime if route.is_file() else None}

    def twin_get(self, path: str, timeout_s: float) -> tuple[int, bytes]:
        try:
            with urlopen(self.twin_url + path, timeout=timeout_s) as response:
                return response.status, response.read()
        except HTTPError as exc:
            return exc.code, exc.read()
        except OSError as exc:
            return 502, json.dumps({"error": f"the twin is not answering ({exc})"}).encode()

    def image(self, url: str) -> tuple[int, bytes, str, dict]:
        """A JPEG from the mapper or the twin with its X-Age-S, or why there is none (JSON)."""
        try:
            with urlopen(url, timeout=2.0) as response:
                age = response.headers.get("X-Age-S")
                return (response.status, response.read(), response.headers.get("Content-Type", "image/jpeg"),
                        {"X-Age-S": age} if age else {})
        except HTTPError as exc:
            return exc.code, exc.read(), "application/json", {}
        except OSError as exc:
            return 502, json.dumps({"error": f"not answering ({exc})"}).encode(), "application/json", {}

    def start_twin(self) -> None:
        self.twin.start(["bash", str(REPO / "scripts" / "rover_twin.sh")])

    def start_motion(self, body: dict) -> None:
        """A 360 scan (the camera turns, not the rover) or one command,
        rehearsed on the twin; flown if armed."""
        if body.get("kind") == "scan":
            self.start_camera_scan(body)
            return
        command, amount = body.get("command"), float(body.get("amount", 0))
        if command not in COMMANDS or amount <= 0:
            raise ValueError(f"a drive is one of {COMMANDS} with a positive amount")
        units = self.cfg.rover.distance_units_per_m if command in ("FWD", "REV") else 1.0
        commands = [{"command": command, "speed": SPEED, "distance": round(amount * units)}]
        plan = STATE / "plan.json"
        plan.write_text(json.dumps({"commands": commands, "rehearse": True}))
        cmd = [sys.executable, "-m", "rover_twin.ops.drive", str(plan), "--twin", self.twin_url,
               "--log", str(REPO / "runs" / "drive_log.jsonl")]
        if body.get("arm"):
            rover_ip = str(body.get("rover_ip") or "").strip()
            if not rover_ip:
                raise ValueError("an armed drive needs the rover's IP")
            cmd += ["--arm", "--rover-ip", rover_ip, "--level", str(int(body.get("level", 1)))]
            if os.environ.get("ROVER_NAME"):
                cmd += ["--rover-name", os.environ["ROVER_NAME"]]
        (REPO / "runs").mkdir(exist_ok=True)
        self.motion.start(cmd)
        self.motion_kind = "drive"

    def start_mission(self, body: dict) -> None:
        """Plan a mission with the students' scheduler on the twin's routes;
        armed, fly it, with the operator answering its questions on the page.
        Disarmed it is only planned and rehearsed: from the live pose, or from
        ``start`` [x, y, yaw_deg] when given."""
        mission = body.get("mission")
        if not isinstance(mission, dict) or not isinstance(mission.get("jobs"), list) or not mission["jobs"]:
            raise ValueError('a mission is a /plan_mission body with a list of "jobs"')
        for job in mission["jobs"]:
            if not isinstance(job, dict) or not {"id", "x", "y", "material_kg", "task_min"} <= job.keys():
                raise ValueError("every job needs id, x, y, material_kg and task_min")
        if self.motion.running():
            raise RuntimeError("motion is already running")
        path, plan, route = STATE / "mission.json", STATE / "mission_plan.json", STATE / "route.json"
        path.write_text(json.dumps(mission, indent=1))
        plan.unlink(missing_ok=True)
        route.unlink(missing_ok=True)
        (REPO / "runs").mkdir(exist_ok=True)
        cmd = [sys.executable, "-m", "rover_twin.ops.mission", str(path), "--twin", self.twin_url,
               "--out", str(plan), "--log", str(REPO / "runs" / "mission_log.jsonl"),
               "--drive-log", str(REPO / "runs" / "drive_log.jsonl"), "--route-out", str(route)]
        if body.get("arm"):
            rover_ip = str(body.get("rover_ip") or "").strip()
            if not rover_ip:
                raise ValueError("an armed mission needs the rover's IP")
            cmd += ["--arm", "--prompts", "--rover-ip", rover_ip, "--level", str(int(body.get("level", 1)))]
            if os.environ.get("ROVER_NAME"):
                cmd += ["--rover-name", os.environ["ROVER_NAME"]]
        elif body.get("start") is not None:
            try:
                start = [float(v) for v in body["start"]]
            except (TypeError, ValueError):
                start = []
            if len(start) != 3:
                raise ValueError("start is [x, y, yaw_deg]")
            cmd += ["--start", *map(str, start)]
        self.motion.start(cmd, answers=bool(body.get("arm")))
        self.motion_kind = "mission"

    def route(self) -> tuple[int, bytes]:
        """The route being driven, as the driver last planned it."""
        path = STATE / "route.json"
        if not path.is_file():
            return 404, json.dumps({"error": "no route yet"}).encode()
        return 200, path.read_bytes()

    def mission_plan(self) -> tuple[int, bytes]:
        plan = STATE / "mission_plan.json"
        if not plan.is_file():
            return 404, json.dumps({"error": "no mission planned yet"}).encode()
        return 200, plan.read_bytes()

    def example_mission(self) -> tuple[int, bytes]:
        if not EXAMPLE_MISSION.is_file():
            return 404, json.dumps({"error": "no example mission"}).encode()
        return 200, EXAMPLE_MISSION.read_bytes()

    def start_camera_scan(self, body: dict) -> None:
        """Start the phone scanning, then turn its camera a full turn once the
        map anchors; disarmed, the camera does not turn."""
        rover_ip = str(body.get("rover_ip") or "").strip()
        if not rover_ip:
            raise ValueError("the scan turns the rover's camera: it needs the rover's IP")
        if self.motion.running():
            raise RuntimeError("motion is already running")
        self.start_phone_scan()
        cmd = [sys.executable, "-m", "rover_twin.ops.camera_scan", "--twin", self.twin_url,
               "--mapper", f"http://127.0.0.1:{self.cfg.phone.control_port}",
               "--rover-ip", rover_ip, "--level", str(int(body.get("level", 1)))]
        if body.get("arm"):
            cmd.append("--arm")
        self.motion.start(cmd)
        self.motion_kind = "scan"

    def camera_position(self, rover_ip: str) -> tuple[int, dict]:
        """The camera's pan angle from the rover, or why there is none."""
        if not rover_ip:
            return 400, {"error": "no rover IP"}
        try:
            return 200, Camera(rover_ip, timeout_s=1.0).position()
        except RoverError as exc:
            return 502, {"error": str(exc)}

    def camera_forward(self, body: dict) -> None:
        """Turn the camera back to forward, the short way round."""
        rover_ip = str(body.get("rover_ip") or "").strip()
        if not body.get("arm") or not rover_ip:
            raise ValueError("turning the camera needs the arm switch on and the rover's IP")
        self._idle("turning the camera")
        try:
            Camera(rover_ip).goto(0.0, int(body.get("level", 1)))
        except RoverError as exc:
            raise RuntimeError(str(exc)) from exc

    def start_phone_scan(self) -> None:
        """Tell the phone, through the mapper, to start scanning (harmless if it already is)."""
        self._mapper_control("/scan/start", "start the phone's scan")

    def clear_map(self) -> None:
        """Forget the map; it grows again from what the phone sees next."""
        self._idle("clearing the map")
        self._mapper_control("/map/clear", "clear the map")

    def reset_tracking(self) -> None:
        """Restart the phone's ARKit tracking; the map is cleared and anchors
        again, at the start pose, once the rover holds still."""
        self._idle("resetting the phone's tracking")
        self._mapper_control("/tracking/reset", "reset the phone's tracking")

    def _idle(self, what: str) -> None:
        if self.motion.running():
            raise RuntimeError(f"stop the scan or drive before {what}")

    def _mapper_control(self, path: str, what: str) -> None:
        url = f"http://127.0.0.1:{self.cfg.phone.control_port}{path}"
        try:
            with urlopen(Request(url, b"", method="POST"), timeout=2.0):
                pass
        except HTTPError as exc:
            raise RuntimeError(f"could not {what}: {exc.read().decode(errors='replace')}") from exc
        except OSError as exc:
            raise RuntimeError(f"the mapper is not answering ({exc}): start the mapper and twin first") from exc

    def stop_motion(self, rover_ip: str) -> None:
        """Stop the drive or scan tool (it stops the rover itself) and send
        the wheels and the camera a STOP directly as well, in case the tool is
        not answering."""
        if rover_ip:
            for stop in (Rover(rover_ip, name=os.environ.get("ROVER_NAME", "")).stop, Camera(rover_ip).stop):
                try:
                    stop()
                except RoverError:
                    pass
        self.motion.stop()


def serve(dashboard: Dashboard, host: str, port: int) -> ThreadingHTTPServer:
    login = os.environ.get("APP_USERNAME"), os.environ.get("APP_PASSWORD")
    expected = "Basic " + base64.b64encode(f"{login[0]}:{login[1]}".encode()).decode() if all(login) else None

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self._insecure() or not self._authorized():
                return
            path = urlparse(self.path).path
            if path == "/api/status":
                self._json(200, dashboard.status())
            elif path == "/api/health":
                self._send(*dashboard.twin_get("/health", 2.0), "application/json")
            elif path == "/api/map":                  # waits behind rehearsals, like any /map
                self._send(*dashboard.twin_get("/map", 30.0), "application/json")
            elif path == "/api/camera":
                self._send(*dashboard.image(f"http://127.0.0.1:{dashboard.cfg.phone.control_port}/camera.jpg"))
            elif path == "/api/camera/pan":
                query = parse_qs(urlparse(self.path).query)
                self._json(*dashboard.camera_position(query.get("rover_ip", [""])[0].strip()))
            elif path == "/api/twin/view":
                self._send(*dashboard.image(dashboard.twin_url + "/view.jpg"))
            elif path == "/api/route":
                self._send(*dashboard.route(), "application/json")
            elif path == "/api/mission/plan":
                self._send(*dashboard.mission_plan(), "application/json")
            elif path == "/api/mission/example":
                self._send(*dashboard.example_mission(), "application/json")
            else:
                self._static(path)

        def do_POST(self) -> None:
            if self._insecure() or not self._authorized():
                return
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))) or b"{}")
            actions = {
                "/api/twin/start": dashboard.start_twin,
                "/api/twin/stop": lambda: threading.Thread(target=dashboard.twin.stop, daemon=True).start(),
                "/api/motion/start": lambda: dashboard.start_motion(body),
                "/api/motion/stop": lambda: dashboard.stop_motion(str(body.get("rover_ip") or "").strip()),
                "/api/camera/forward": lambda: dashboard.camera_forward(body),
                "/api/mission/start": lambda: dashboard.start_mission(body),
                "/api/mission/answer": lambda: dashboard.motion.answer(str(body.get("answer", ""))),
                "/api/map/clear": dashboard.clear_map,
                "/api/tracking/reset": dashboard.reset_tracking,
            }
            action = actions.get(urlparse(self.path).path)
            if action is None:
                self._json(404, {"error": "not_found"})
                return
            try:
                action()
                self._json(200, {"ok": True})
            except ValueError as exc:
                self._json(400, {"error": str(exc)})
            except RuntimeError as exc:
                self._json(409, {"error": str(exc)})

        def _insecure(self) -> bool:
            """Cloudflare's edge says how the browser reached it; plain HTTP goes
            to HTTPS first, so the login never crosses the internet in clear."""
            if json.loads(self.headers.get("Cf-Visitor") or "{}").get("scheme") != "http":
                return False
            self.send_response(308)
            self.send_header("Location", f"https://{self.headers.get('Host', '')}{self.path}")
            self.send_header("Content-Length", "0")
            self.end_headers()
            return True

        def _authorized(self) -> bool:
            if expected is None or self.headers.get("Authorization") == expected:
                return True
            self.send_response(401)
            self.send_header("WWW-Authenticate", 'Basic realm="rover twin"')
            self.end_headers()
            return False

        def _static(self, path: str) -> None:
            target = (STATIC / unquote(path).lstrip("/")).resolve() if path != "/" else STATIC / "index.html"
            if STATIC not in target.parents or not target.is_file():
                self._json(404, {"error": "not_found"})
                return
            self._send(200, target.read_bytes(), mimetypes.guess_type(target.name)[0] or "application/octet-stream")

        def _json(self, status: int, payload: dict) -> None:
            self._send(status, json.dumps(payload).encode(), "application/json")

        def _send(self, status: int, body: bytes, content_type: str, headers: dict | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-cache")
            for key, value in (headers or {}).items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args) -> None:
            return

    server = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=server.serve_forever, name="dashboard-http", daemon=True).start()
    return server


def main() -> None:
    cfg = config.load(REPO / "config" / "rover_twin.toml")
    dashboard = Dashboard(cfg, f"http://127.0.0.1:{cfg.twin.port}")
    server = serve(dashboard, "0.0.0.0", int(os.environ.get("DASHBOARD_PORT", "8090")))
    if not os.environ.get("APP_USERNAME"):
        print("dashboard: no APP_USERNAME/APP_PASSWORD, so anyone on this network can open it", flush=True)
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        dashboard.motion.stop()
        dashboard.twin.stop()


if __name__ == "__main__":
    main()
