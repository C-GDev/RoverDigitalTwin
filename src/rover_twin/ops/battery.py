"""The rover's battery history for a run, saved as ``battery.csv`` in the run directory.

    python -m rover_twin.ops.battery runs/20261207-153000 --rover-ip 192.168.0.236

The rover's serial forwarder logs every report from the wheel Arduino's INA226
(5 a second) to a CSV per UTC day on the rover, and its controller serves a
time window of that log on ``GET /battery?since=&until=`` (Unix seconds, at
most 24 h). Columns: ``t_unix, status, bus_mv, current_ma, power_mw, soc_pct,
power_w``; ``status`` is ``OK``, or ``ERR`` when the INA226 did not answer (a
loose pin), with the other fields empty. ``bus_mv`` reads 0 while the sensor's
VBUS is not wired to the pack, and then ``power_w`` is estimated.

The mapper saves it at the end of a live run when ``ROVER_IP`` is set; this
command saves it later, for as long as the rover keeps its log. The window is
the run's start (from its directory name) to its last written file, widened by
a minute either side.
"""

from __future__ import annotations

import argparse
import time
import urllib.error
import urllib.request
from pathlib import Path

MARGIN_S = 60.0
MAX_WINDOW_S = 86400.0


class BatteryError(RuntimeError):
    pass


def fetch(ip: str, since: float, until: float, port: int = 5000, timeout_s: float = 10.0) -> str:
    """The rover's battery log between two Unix times, as CSV text with its header."""
    url = f"http://{ip.strip()}:{port}/battery?since={since:.3f}&until={until:.3f}"
    try:
        with urllib.request.urlopen(url, timeout=timeout_s) as response:
            return response.read().decode()
    except urllib.error.HTTPError as exc:
        hint = " (is the battery log on this rover's controller?)" if exc.code == 404 else ""
        raise BatteryError(f"{url}: HTTP {exc.code}{hint}: {exc.read()[:200]!r}") from exc
    except (urllib.error.URLError, OSError) as exc:
        raise BatteryError(f"rover controller at {ip} unreachable: {exc}") from exc


def run_window(run_dir: Path) -> tuple[float, float]:
    """(start, end) in Unix seconds: the directory's name, local time, to its newest file."""
    try:
        start = time.mktime(time.strptime(run_dir.name, "%Y%m%d-%H%M%S"))
    except ValueError:
        start = None
    mtimes = [p.stat().st_mtime for p in run_dir.iterdir() if p.is_file() and p.name != "battery.csv"]
    end = max(mtimes) if mtimes else time.time()
    if start is None:
        start = min(mtimes) if mtimes else end
    return start - MARGIN_S, min(end + MARGIN_S, start - MARGIN_S + MAX_WINDOW_S)


def save(run_dir: Path, ip: str, since: float | None = None, until: float | None = None,
         port: int = 5000) -> tuple[Path, int, int]:
    """Write ``run_dir/battery.csv``; returns (path, OK rows, ERR rows)."""
    window = run_window(run_dir)
    since = window[0] if since is None else since
    until = window[1] if until is None else until
    text = fetch(ip, since, until, port=port)
    rows = text.splitlines()[1:]
    path = run_dir / "battery.csv"
    path.write_text(text)
    errors = sum(1 for row in rows if ",ERR," in row)
    return path, len(rows) - errors, errors


def summary(ok: int, errors: int) -> str:
    note = f", {errors} ERR (the INA226 did not answer: check its pins)" if errors else ""
    return f"{ok} readings{note}" if ok or errors else "no readings in that window (was the rover on?)"


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--rover-ip", required=True)
    parser.add_argument("--since", type=float, help="Unix seconds (default: the run's start)")
    parser.add_argument("--until", type=float, help="Unix seconds (default: the run's last file)")
    args = parser.parse_args(argv)
    if not args.run_dir.is_dir():
        parser.error(f"{args.run_dir} is not a run directory")
    try:
        path, ok, errors = save(args.run_dir, args.rover_ip, args.since, args.until)
    except BatteryError as exc:
        raise SystemExit(f"battery: {exc}")
    print(f"battery: {path}: {summary(ok, errors)}")


if __name__ == "__main__":
    main()
