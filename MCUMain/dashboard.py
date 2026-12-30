"""Local MuJoCo dashboard or read-only hardware mirror with a software latch."""

import io
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import time

from PIL import Image
from planning import preview, tool_command


def serial_bridge(arm, lock, done):
    """Expose only m6 commands, never the rest of the Zephyr shell."""
    import os
    import pty
    import select
    import tty

    master, slave = pty.openpty()
    try:
        tty.setraw(slave)
        print("MuJoCo PTY:", os.ttyname(slave), flush=True)
        buf = bytearray()
        while not done.is_set():
            if not select.select([master], [], [], 0.2)[0]:
                continue
            for byte in os.read(master, 512):
                if byte not in (10, 13):
                    if len(buf) < 255:
                        buf.append(byte)
                    continue
                if not buf:
                    continue
                try:
                    line = buf.decode("ascii")
                    if not line.startswith("m6 ") or len(line) > 254:
                        raise ValueError
                    with lock:
                        reply = arm.command(line)
                except ValueError:
                    reply = {"ok": False, "error": "arguments"}
                buf.clear()
                os.write(
                    master, (json.dumps(reply, separators=(",", ":")) + "\r\n").encode()
                )
    finally:
        os.close(master)
        os.close(slave)


def serve(arm, port, expose_serial, live=False, *, axis_only=False):
    mj = arm.mj
    if axis_only and (live or expose_serial):
        raise ValueError("Single-axis simulation cannot share a transport")
    if axis_only or live:
        from axis_debug import AxisFixture, live_state
        from twin_workspace import strict_loads

        if axis_only and type(arm) is not AxisFixture:
            raise ValueError("Requires an isolated MuJoCo fixture")
        axis_page = Path(__file__).with_name("axis_debug.html").read_bytes()
    page = Path(__file__).with_name("live.html" if live else "index.html").read_bytes()
    bar = Path(__file__).with_name("stopbar.html").read_bytes()
    page = page.replace(b"<!--STOPBAR-->", bar)
    page = page.replace(
        b"</main>", Path(__file__).with_name("planner.html").read_bytes() + b"</main>"
    )
    if live and expose_serial:
        raise ValueError("The live mirror cannot forward commands")
    if live:
        from lift_check import LiftCheck
        from verify_arm import ArmVerification
        from twin_workspace import Workspace, Overlay

        workspace, overlay = Workspace(arm.model), Overlay(arm.model)
        lift = LiftCheck(arm.model)
        verification = ArmVerification(arm.model)
        page = page.replace(
            b"<!--VERIFY-->", Path(__file__).with_name("verify.html").read_bytes()
        )
        page = page.replace(
            b"<!--LIFT-->", Path(__file__).with_name("lift.html").read_bytes()
        )
        page = page.replace(
            b"<!--CAMERA-->", Path(__file__).with_name("camera.html").read_bytes()
        )
        editor = Path(__file__).with_name("workspace.html").read_bytes()
        editor = editor.replace(
            b"<!--MAP-->", Path(__file__).with_name("twin_map.js").read_bytes()
        )
        orbit = workspace.positions.first_joint_orbit()
        editor = editor.replace(b"/*J1_ORBIT*/ null", json.dumps(orbit, allow_nan=False).encode())
        page = page.replace(b"<!--WORKSPACE-->", editor)
    lock = threading.Lock()

    def fresh():
        with lock:
            return arm.snapshot()

    def fixture_read():
        with lock:
            return arm.snapshot(fixture=True)

    def verify_pose(request):
        with lock:
            return arm.plan(request)

    cam = mj.MjvCamera()
    mj.mjv_defaultFreeCamera(arm.model, cam)
    cam.lookat[:] = [0, 0, 0.23]
    cam.azimuth, cam.elevation, cam.distance = 115, -22, 0.82
    if live:
        cam.lookat[:] = [0.08, 0, 0.16]
        cam.azimuth, cam.elevation, cam.distance = 105, -18, 0.62
    frame = b""
    last_view = 0
    push_until = 0

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, kind, data):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            try:
                self.wfile.write(data)
            except (ConnectionResetError, BrokenPipeError):
                pass

        def do_GET(self):
            nonlocal last_view
            if (axis_only or live) and self.path == "/axis-debug":
                self.reply("text/html; charset=utf-8", axis_page)
            elif (axis_only or live) and self.path == "/axis-debug/state":
                with lock:
                    status = (arm.snapshot() if axis_only else
                              live_state(arm.snapshot(fixture=True), arm.model))
                self.reply("application/json", json.dumps(status, allow_nan=False).encode())
            elif axis_only:
                if self.path == "/":
                    self.reply("text/html; charset=utf-8", axis_page)
                elif self.path == "/view":
                    last_view = time.monotonic()
                    self.reply("image/jpeg", frame)
                else:
                    self.send_error(404)
            elif self.path == "/":
                self.reply("text/html; charset=utf-8", page)
            elif live and self.path == "/replay":
                # Static report only. Do not sample or command the device.
                path = Path(__file__).with_name("docs") / "slow-v1-20261223.html"
                if not path.is_file():
                    return self.send_error(404)
                self.reply("text/html; charset=utf-8", path.read_bytes())
            elif self.path == "/view":
                last_view = time.monotonic()
                self.reply("image/jpeg", frame)
            elif live and self.path == "/zones":
                self.reply("application/json", json.dumps(workspace.config()).encode())
            elif self.path == "/state":
                with lock:
                    status = arm.snapshot() if live else arm.command("state")
                    if live:
                        workspace.observe(status)
                    status["sim_s"] = round(arm.data.time, 3)
                    status["contacts"] = arm.data.ncon
                    status["limits"] = (
                        (arm.model.jnt_range[:, 1] * 180 / math.pi).round(3).tolist()
                    )
                if live:
                    # A different browser may have changed the saved workcell.
                    # Read outside the USB lock. A missing file is a valid empty
                    # configuration, distinct from a damaged or unreadable one.
                    cfg = workspace.config()
                    status["zone_config_ok"] = cfg["ok"]
                    status["zone_revision"] = cfg.get("revision")
                    if status.get("firmware") == "wrist-v13" and status.get("ok") is True:
                        status["wrist_geometry"] = workspace.wrist_preview(status, cfg)
                self.reply("application/json", json.dumps(status).encode())
            else:
                self.send_error(404)

        def do_POST(self):
            nonlocal push_until
            if self.path.startswith("/axis-debug") and not axis_only:
                return self.reply("application/json", b'{"ok":false,"actuation":false,"motion_permitted":false,"error":"readonly"}')
            if axis_only and self.path != "/axis-debug":
                return self.send_error(403)
            editor = live and self.path in (
                "/zones",
                "/trace",
                "/trace/clear",
                "/trace/verify",
                "/trace/frame",
                "/fixture/target",
                "/lift-check",
                "/verify-arm",
            )
            if (
                not axis_only and not editor and self.path not in ("/command", "/plan", "/tool")
            ) or self.headers.get("Content-Type") != "application/json":
                return self.send_error(400)
            host = self.headers.get("Host")
            if host not in (
                f"127.0.0.1:{server.server_port}",
                f"localhost:{server.server_port}",
            ):
                return self.send_error(403)
            if self.headers.get("Origin") not in (None, "http://" + host):
                return self.send_error(403)
            try:
                length = int(self.headers["Content-Length"])
                if not 0 < length <= (16384 if editor else 512):
                    raise ValueError
                body = self.rfile.read(length)
                command = strict_loads(body) if live or axis_only else json.loads(body)
                if axis_only:
                    with lock:
                        result = arm.request(command)
                    return self.reply("application/json", json.dumps(result, allow_nan=False).encode())
                if editor:
                    if self.path == "/verify-arm":
                        result = verification.run(command, arm, lock, workspace)
                    elif self.path == "/lift-check":
                        result = lift.run(command, arm, lock, workspace)
                    elif self.path == "/zones":
                        result = workspace.save(command)
                    elif self.path == "/fixture/target":
                        result = workspace.handoff(command, fixture_read)
                    elif self.path == "/trace/frame":
                        result = workspace.scrub(command)
                    elif self.path == "/trace/verify":
                        result = workspace.verify(command, fresh, verify_pose)
                    elif self.path == "/trace":
                        fixture = (
                            isinstance(command, dict)
                            and command.get("mode") == "fixture"
                        )
                        result = workspace.preview(
                            command, fixture_read if fixture else fresh
                        )
                    else:
                        workspace.clear()
                        result = {"ok": True, "actuation": False}
                    return self.reply(
                        "application/json", json.dumps(result, allow_nan=False).encode()
                    )
                with lock:
                    if self.path == "/plan":
                        result = (
                            arm.plan(command)
                            if live
                            else preview(command, arm.command("state"))
                        )
                    elif self.path == "/tool":
                        if live:
                            workspace.clear()
                        result = (
                            arm.set_profile(command)
                            if live
                            else arm.command(tool_command(command))
                        )
                    elif isinstance(command, list):
                        az, el, distance = map(float, command)
                        if not all(
                            math.isfinite(x) and abs(x) < 10000
                            for x in (az, el, distance)
                        ):
                            raise ValueError
                        cam.azimuth = az % 360
                        cam.elevation = min(-2, max(-89, el))
                        cam.distance = min(1.6, max(0.3, distance))
                        result = {"ok": True}
                    elif live:
                        if command == "heartbeat":
                            result = arm.heartbeat()
                        elif command in ("estop", "reset-estop"):
                            workspace.clear()
                            result = arm.interlock(command)
                        else:
                            return self.send_error(403)
                    elif command == "push":
                        if arm.command("state")["estop"]:
                            result = {"ok": False, "error": "estop"}
                        else:
                            push_until = arm.data.time + 0.35
                            result = {"ok": True}
                    elif isinstance(command, str):
                        result = arm.command(command)
                        if result.get("estop"):
                            push_until = 0
                    else:
                        raise ValueError
            except (
                OSError,
                KeyError,
                TypeError,
                ValueError,
                OverflowError,
                RecursionError,
            ) as exc:
                result = ({"ok": False, "error": "invalid_request", "actuation": False,
                           "motion_permitted": False} if axis_only else
                          {"ok": False, "error": str(exc)[:80]})
            self.reply("application/json", json.dumps(result).encode())

    def render():
        with lock:
            renderer.update_scene(arm.data, camera=cam)
            if live:
                overlay.draw(renderer.scene, workspace)
        buffer = io.BytesIO()
        Image.fromarray(renderer.render()).save(buffer, "JPEG", quality=88)
        return buffer.getvalue()

    def step():
        deadline = time.monotonic()
        wrist = arm.data.body("link6").xfrc_applied
        while not done.is_set():
            with lock:
                wrist[0] = 5 if arm.data.time < push_until else 0
                arm.tick()
            deadline = max(deadline + 0.005, time.monotonic() - 0.05)
            done.wait(max(0, deadline - time.monotonic()))

    done = threading.Event()
    with (
        ThreadingHTTPServer(("127.0.0.1", port), Handler) as server,
        mj.Renderer(arm.model, 660, 880) as renderer,
    ):
        frame = render()
        if expose_serial:
            threading.Thread(
                target=serial_bridge, args=(arm, lock, done), daemon=True
            ).start()
        if not live:
            threading.Thread(target=step, daemon=True).start()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print(
            f"MicroPivot-M6 · MuJoCo   http://127.0.0.1:{server.server_port}",
            flush=True,
        )
        try:
            while True:
                start = time.monotonic()
                if start - last_view < 1:
                    frame = render()
                time.sleep(max(0, 0.05 - (time.monotonic() - start)))
        except KeyboardInterrupt:
            done.set()
            server.shutdown()
