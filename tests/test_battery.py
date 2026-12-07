import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import pytest

from rover_twin.ops import battery

ROWS = ["1000.000,OK,0,543,0,99.800,7.500", "1000.200,ERR,,,,,", "2000.000,OK,0,600,0,99.700,8.000"]
HEADER = "t_unix,status,bus_mv,current_ma,power_mw,soc_pct,power_w"


@pytest.fixture
def controller():
    seen = []

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlparse(self.path)
            if url.path != "/battery":
                self.send_response(404)
                self.end_headers()
                return
            q = parse_qs(url.query)
            since, until = float(q["since"][0]), float(q["until"][0])
            seen.append((since, until))
            body = "\n".join([HEADER] + [r for r in ROWS if since <= float(r.split(",")[0]) <= until]) + "\n"
            self.send_response(200)
            self.send_header("Content-Type", "text/csv")
            self.end_headers()
            self.wfile.write(body.encode())

        def log_message(self, *a):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield server.server_address[1], seen
    server.shutdown()


def test_fetch_returns_the_window(controller):
    port, seen = controller
    text = battery.fetch("127.0.0.1", 900, 1500, port=port)
    assert text.splitlines() == [HEADER, ROWS[0], ROWS[1]]
    assert seen == [(900.0, 1500.0)]


def test_save_writes_battery_csv_and_counts_err(controller, tmp_path):
    port, _ = controller
    run = tmp_path / "20261207-150000"
    run.mkdir()
    path, ok, errors = battery.save(run, "127.0.0.1", since=0, until=5000, port=port)
    assert path == run / "battery.csv"
    assert path.read_text().splitlines() == [HEADER, *ROWS]
    assert (ok, errors) == (2, 1)
    assert "1 ERR" in battery.summary(ok, errors)


def test_window_is_the_run_name_to_its_newest_file(tmp_path):
    run = tmp_path / "20261207-150000"
    run.mkdir()
    f = run / "config.toml"
    f.write_text("x")
    start = time.mktime(time.strptime("20261207-150000", "%Y%m%d-%H%M%S"))
    os.utime(f, (start + 600, start + 600))
    since, until = battery.run_window(run)
    assert since == start - battery.MARGIN_S
    assert until == start + 600 + battery.MARGIN_S


def test_unreachable_rover_is_a_battery_error():
    with pytest.raises(battery.BatteryError):
        battery.fetch("127.0.0.1", 0, 1, port=1, timeout_s=1)
