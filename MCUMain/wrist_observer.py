"""Local J6 readout. Only consumes published snapshots and a dated trace."""

from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parent
LIVE = ROOT / "build/readings/wrist-live.json"
ARCHIVE = ROOT / "docs/j6-trace-review-20261223.json"
PAGE = ROOT / "wrist_observer.html"
LIMIT = 1_000_000


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate(data):
    """Reject incomplete or ambiguous frames instead of filling in measurements."""
    if not (
        isinstance(data, dict)
        and type(data["schema"]) is int and data["schema"] == 1
        and finite(data["timestamp"]) and 0 < data["timestamp"] < 253402300800
        and data["trial"] in ("hold", "jog")
        and isinstance(data["phase"], str) and data["phase"]
        and type(data["active"]) is bool
        and isinstance(data["samples"], list)
        and (data["result"] is None or isinstance(data["result"], dict))
    ):
        raise ValueError("snapshot")
    previous = 0
    for sample in data["samples"]:
        if not (
            isinstance(sample, dict)
            and all(finite(sample[k]) for k in ("ms", "target_deg", "xout_deg", "torque_nm"))
            and previous <= sample["ms"]
        ):
            raise ValueError("sample")
        previous = sample["ms"]
    result = data["result"]
    if result is not None:
        if (
            data["active"]
            or result.get("trial", data["trial"]) != data["trial"]
            or any(k in result and not finite(result[k]) for k in ("peak_deg", "peak_nm", "last_deg"))
            or ("disabled" in result and type(result["disabled"]) is not bool)
        ):
            raise ValueError("result")


def snapshot():
    try:
        with LIVE.open("rb") as stream:
            raw = stream.read(LIMIT)
    except FileNotFoundError:
        return None
    if len(raw) >= LIMIT:
        raise ValueError("snapshot too large")
    data = json.loads(raw.decode("utf-8"))
    validate(data)
    if data.get("source") not in (None, "wrist", "wrist_trace", "panel"):
        raise ValueError("not a panel feed")
    return raw


def archive():
    trial = json.loads(ARCHIVE.read_text(encoding="utf-8"))["trials"]["jog"]
    samples = [
        dict(ms=r["t_us"] / 1000, target_deg=r["target_deg"],
             xout_deg=r["xout_deg"], torque_nm=r["torque_nm"])
        for r in trial["samples"]
    ]
    data = dict(
        schema=1, source="archive", trial="jog",
        timestamp=datetime.fromisoformat(trial["closed_at"]).timestamp(),
        phase=trial["controller"]["phase"], active=False, result=trial["controller"],
        samples=samples,
    )
    validate(data)
    return json.dumps(data, allow_nan=False).encode("utf-8")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def respond(self, code, body=b"", mime="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy",
                         "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                         "connect-src 'self'; base-uri 'none'; frame-ancestors 'none'")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        host = self.headers.get("Host")
        if host not in {
            f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}"
        } or self.headers.get("Origin") not in (None, "http://" + host):
            return self.respond(403)
        try:
            if self.path == "/":
                return self.respond(200, PAGE.read_bytes(), "text/html")
            if self.path == "/api/live":
                raw = snapshot()
                return self.respond(204) if raw is None else self.respond(200, raw)
            if self.path == "/api/trial":
                return self.respond(200, archive())
        except (OSError, ValueError, KeyError, TypeError, OverflowError, RecursionError):
            return self.respond(503, b'{"error":"invalid_snapshot"}')
        return self.respond(404)


if __name__ == "__main__":
    with ThreadingHTTPServer(("127.0.0.1", 8768), Handler) as server:
        print("J6 只读观测   http://127.0.0.1:8768/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
