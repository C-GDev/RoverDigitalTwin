"""Mapper process.

    python -m rover_twin.mapper.main [--config config/rover_twin.toml]
    python -m rover_twin.mapper.main --replay RUN/phone.scanlog [--speed 1]

Live, it serves the phone and records the stream into the run directory, and
answers ``POST /scan/start`` and ``/scan/stop`` on ``127.0.0.1:phone.control_port``
by telling the connected phone to start or stop scanning (the dashboard's 360 scan),
``POST /tracking/reset`` by telling it to restart ARKit (the map is cleared when
the phone says it has), and ``POST /map/clear`` by forgetting the map.
``GET /camera.jpg`` there is the phone's latest colour image (the dashboard's camera view).
``--replay`` feeds a recording instead, paced at its recorded arrival times
(``--speed 0``: as fast as the mapper goes). Each run writes its outputs and
metrics to a fresh directory under ``run.root``.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import threading
import time
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from rover_twin import config
from rover_twin.link.server import LinkServer
from rover_twin.mapper.pipeline import Mapper
from rover_twin.mapping.tsdf import NvbloxTsdf
from rover_twin.ops import battery
from rover_twin.phone import recording
from rover_twin.phone.protocol import MountYaw, Msg

MAX_MOUNT_YAW_DEG = 10.0      # more is not the pan motor's play: the rover moved, or the camera was turned by hand
from rover_twin.phone.receiver import PhoneLink

DEFAULT_CONFIG = Path(__file__).resolve().parents[3] / "config" / "rover_twin.toml"


def _interrupt_once(signum, frame) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--run-dir", type=Path)
    args = parser.parse_args(argv)
    # A background job of a non-interactive shell (rover_twin.sh) starts with
    # SIGINT ignored, and Python then never installs its own handler: the
    # mapper would outlive its stop and keep the phone and twin ports.
    # Stopping sends SIGINT twice (the dashboard to the whole group, then
    # rover_twin.sh to the mapper): the second must not cut the run's outputs
    # short while they are written, so only the first interrupts.
    signal.signal(signal.SIGINT, _interrupt_once)

    cfg = config.load(args.config)
    run_dir = args.run_dir or Path(cfg.run.root) / time.strftime("%Y%m%d-%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy(args.config, run_dir / "config.toml")
    tsdf = NvbloxTsdf(cfg.tsdf.voxel_m, cfg.depth.max_range_m)
    link = LinkServer(cfg.link.host, cfg.link.port)
    mapper = Mapper(cfg, tsdf, link, run_dir)
    phone = recorder = control = None
    if args.replay:
        arrivals = recording.replay(args.replay, args.speed)
    else:
        recorder = recording.Recorder(run_dir / "phone.scanlog") if cfg.run.record else None
        arrivals = phone = PhoneLink(cfg.phone.host, cfg.phone.port, recorder)
        control = serve_control(phone, cfg.phone.control_port, lambda: mapper.camera)
    print(f"mapper: run {run_dir}, phone {'replay ' + str(args.replay) if args.replay else cfg.phone.port}, "
          f"twin link {link.port}", flush=True)
    try:
        mapper.run(arrivals)
    except KeyboardInterrupt:
        pass
    finally:
        if control is not None:
            control.shutdown()
        for closable in (phone, recorder, link):
            if closable is not None:
                closable.close()
    if not args.replay:
        save_battery(run_dir, os.environ.get("ROVER_IP", "").strip())
    print(f"mapper: outputs in {run_dir}", flush=True)


def save_battery(run_dir: Path, rover_ip: str) -> None:
    """The rover's battery log for this run into ``battery.csv``; a failure only says how to fetch it later."""
    later = f"python -m rover_twin.ops.battery {run_dir} --rover-ip <ip>"
    if not rover_ip:
        print(f"mapper: no ROVER_IP, so no battery.csv; fetch it later with {later}", flush=True)
        return
    try:
        path, ok, errors = battery.save(run_dir, rover_ip)
    except battery.BatteryError as exc:
        print(f"mapper: no battery.csv ({exc}); fetch it later with {later}", flush=True)
        return
    print(f"mapper: {path}: {battery.summary(ok, errors)}", flush=True)


def serve_control(phone: PhoneLink, port: int,
                  camera: Callable[[], tuple[bytes, float] | None] = lambda: None) -> ThreadingHTTPServer:
    """Scan start/stop and tracking reset for the dashboard, 409 when no phone
    is connected; map clear and ``/mount/yaw`` (``{"deg": d}``: the camera
    came back from a scan ``d`` deg left of where it was), which need no phone;
    and the latest colour image, 404 before the first. Its age (s) is ``X-Age-S``."""
    controls = {"/scan/start": Msg.START_SCAN, "/scan/stop": Msg.STOP_SCAN, "/tracking/reset": Msg.RESET_TRACKING}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            image = camera() if self.path == "/camera.jpg" else None
            if image is None:
                self._reply(404, {"error": "no colour image yet" if self.path == "/camera.jpg" else "not_found"})
                return
            jpeg, t = image
            self._send(200, jpeg, "image/jpeg", {"X-Age-S": f"{time.monotonic() - t:.2f}"})

        def do_POST(self) -> None:
            kind = controls.get(self.path)
            if self.path == "/map/clear":
                phone.inject(Msg.CLEAR_MAP)
                self._reply(200, {"ok": True})
            elif self.path == "/mount/yaw":
                try:
                    body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))) or b"{}")
                    deg = float(body["deg"])
                except (ValueError, KeyError, TypeError):
                    self._reply(400, {"error": 'send {"deg": <degrees, positive left>}'})
                    return
                if not abs(deg) <= MAX_MOUNT_YAW_DEG:
                    self._reply(400, {"error": f"a mount correction is at most {MAX_MOUNT_YAW_DEG:g} deg"})
                    return
                phone.inject(MountYaw(deg))
                self._reply(200, {"ok": True})
            elif kind is None:
                self._reply(404, {"error": "not_found"})
            elif phone.send(kind):
                self._reply(200, {"ok": True})
            else:
                self._reply(409, {"error": "no phone is connected to the mapper"})

        def _reply(self, status: int, payload: dict) -> None:
            self._send(status, json.dumps(payload).encode(), "application/json")

        def _send(self, status: int, body: bytes, content_type: str, headers: dict | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            for key, value in (headers or {}).items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args) -> None:
            return

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, name="phone-control", daemon=True).start()
    return server


if __name__ == "__main__":
    main()
