"""MicroPivot-M6 host bindings, MuJoCo plant and USB client."""

import argparse
import ctypes as ct
import json
import math
import os
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parent
F6 = ct.c_float * 6
FP = ct.POINTER(ct.c_float)


def tokens(line):
    words = line.split()
    if words[:1] == ["m6"]:
        words.pop(0)
    if not words or len(words) > 9 or not line.isascii() or "\0" in line or len(line) > 254:
        raise ValueError("invalid command")
    return words


class Controller:
    """One instance per process. Uses the same C sources as firmware."""

    def __init__(self):
        lib = self.lib = ct.CDLL(str(ROOT / "build/libm6.so"))
        lib.m6_init.argtypes = []
        lib.m6_init.restype = None
        lib.m6_step.argtypes = [ct.c_float, FP, FP, FP, FP]
        lib.m6_sim_step.argtypes = [ct.c_float, FP, FP, FP]
        lib.m6_step.restype = lib.m6_sim_step.restype = None
        lib.m6_command.argtypes = [ct.c_size_t, ct.POINTER(ct.c_char_p), ct.c_char_p, ct.c_size_t]
        lib.m6_command.restype = ct.c_int
        lib.m6_init()

    def command(self, line):
        words = tokens(line)
        argv = (ct.c_char_p * len(words))(*(w.encode() for w in words))
        result = ct.create_string_buffer(960)
        self.lib.m6_command(len(words), argv, result, len(result))
        return json.loads(result.value)

    def tick(self):
        self.lib.m6_step(0.005, None, None, None, None)


def set_tool(model, length_mm, tool=None):
    import mujoco as mj
    import numpy as np
    from planning import rotation

    # The two sites coincide with their parent at compile time. Disable the
    # same-frame fast path before changing their offsets at runtime.
    for name in ("tool", "tcp"):
        model.site_sameframe[model.site(name).id] = 0
    tcp = tool["tcp"] if tool is not None else [0, 0, length_mm, 0, 0, 0]
    offset = np.array(tcp[:3]) * 0.001
    length = np.linalg.norm(offset)
    tip, shaft = model.site("tcp"), model.site("tool")
    tip.pos[:] = offset
    mj.mju_mat2Quat(tip.quat, rotation(tcp[3:]).ravel())
    shaft.pos[:] = offset / 2
    shaft.size[1] = max(1e-6, length / 2)
    mj.mju_quatZ2Vec(shaft.quat, offset / length if length else np.array([0., 0., 1.]))


class Twin(Controller):
    def __init__(self, initial=None, *, model=None):
        import mujoco as mj

        super().__init__()
        self.mj = mj
        self.model = model if model is not None else mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        self.data = mj.MjData(self.model)
        self.substeps = round(0.005 / self.model.opt.timestep)
        if not math.isclose(self.substeps * self.model.opt.timestep, 0.005):
            raise ValueError("physics timestep must divide 5 ms")
        self.target = F6()
        if initial is not None:
            import numpy as np

            q = np.radians(initial["q_deg"])
            if (
                q.shape != (6,)
                or not np.isfinite(q).all()
                or np.any(np.abs(q) > self.model.jnt_range[:, 1] + 1e-7)
            ):
                raise ValueError("Invalid model joint position")
            from planning import tool_command
            if not self.command(tool_command(initial.get("tool", {"length_mm": initial["tool_mm"]})))["ok"]:
                raise ValueError("Invalid tool length")
            self.data.qpos[:] = q
            self.data.ctrl[:] = q
        mj.mj_forward(self.model, self.data)
        self.tick()

    def command(self, line):
        result = super().command(line)
        if result["ok"] and tokens(line)[0] == "tool":
            set_tool(self.model, result["tool_mm"], result.get("tool"))
            self.mj.mj_forward(self.model, self.data)
        return result

    def tick(self):
        d = self.data
        self.mj.mj_step(self.model, d, nstep=self.substeps)
        self.mj.mj_forward(self.model, d)
        self.lib.m6_sim_step(0.005, F6(*d.qpos), F6(*d.qfrc_actuator), self.target)
        d.ctrl[:] = self.target


class USB:
    """One outstanding request. A timeout terminates the session, with no retries."""

    def __init__(self, port):
        import serial

        self.port = serial.Serial(port, 115200, timeout=3, write_timeout=1, exclusive=True)
        self.port.reset_input_buffer()

    def command(self, line):
        packet = "m6 " + " ".join(tokens(line)) + "\r"
        if len(packet) > 255 or any(ord(c) < 32 or ord(c) == 127 for c in packet[:-1]):
            raise ValueError("invalid packet")
        self.port.write(packet.encode("ascii"))
        # Zephyr may emit an empty line when DTR becomes active.
        for _ in range(3):
            raw = self.port.read_until(b"\n", 4096)
            if raw not in (b"\n", b"\r\n"):
                break
        if not raw.endswith(b"\n"):
            self.port.close()
            raise TimeoutError("USB reply incomplete; check controller state before retrying")
        return json.loads(raw)


def mirror(usb):
    import mujoco as mj
    import mujoco.viewer
    import numpy as np

    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    data = mj.MjData(model)
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            state = usb.command("state")
            if not state["ok"]:
                raise RuntimeError(state)
            with viewer.lock():
                data.qpos[:] = np.deg2rad(state["q_deg"])
                set_tool(model, state["tool_mm"], state.get("tool"))
                mj.mj_forward(model, data)
            viewer.sync()
            time.sleep(0.04)


def run(arm, commands):
    for line in commands:
        response = arm.command(line)
        print(line, json.dumps(response, ensure_ascii=False))
        if not response["ok"] or (response.get("mode") == "fault" and tokens(line)[0] != "state"):
            raise SystemExit(1)
        wait_for_hold = tokens(line)[0] == "estop" and response.get("mode") == "settling"
        move = tokens(line)[0] in ("movej", "movep", "movel") and "duration_s" in response
        if move or tokens(line)[0] in ("clear", "stop") or wait_for_hold:
            deadline = time.monotonic() + response.get("duration_s", 0) + 5
            usb_move = (
                isinstance(arm, USB)
                and "duration_s" in response
                and tokens(line)[0] in ("movej", "movep", "movel")
            )
            next_heartbeat = 0
            while True:
                if isinstance(arm, USB):
                    time.sleep(0.05)
                else:
                    for _ in range(10):
                        arm.tick()
                state = arm.command("state")
                if usb_move and state.get("source") == "loopback":
                    if not state.get("ok") or state.get("estop"):
                        raise SystemExit(f"motion interrupted: {state}")
                    if (
                        state.get("mode") in ("moving", "settling")
                        and time.monotonic() >= next_heartbeat
                    ):
                        next_heartbeat = time.monotonic() + 0.2
                        heartbeat = arm.command("heartbeat")
                        if not heartbeat.get("ok"):
                            raise SystemExit(f"heartbeat rejected: {heartbeat}")
                if state.get("mode") == "idle":
                    print("state", json.dumps(state))
                    break
                if state.get("mode") not in ("moving", "settling") or time.monotonic() > deadline:
                    raise SystemExit(f"motion not completed: {state}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    web = sub.add_parser("web", help="local MuJoCo dashboard")
    web.add_argument("--pty", action="store_true", help="also expose a Linux virtual serial port")
    web.add_argument("--snapshot", type=Path, help="initial offline pose JSON")
    web.add_argument("--port", type=int, default=8765)
    debug = sub.add_parser("axis-debug", help="isolated MuJoCo single-axis maintenance")
    debug.add_argument("--snapshot", type=Path, help="offline JSON with q_deg, angles only")
    debug.add_argument("--port", type=int, default=8767)
    live = sub.add_parser("live", help="read-only USB to MuJoCo web mirror")
    live.add_argument("device")
    live.add_argument("--port", type=int, default=8766)
    sub.add_parser("demo", help="headless simulation")
    for name in ("sim", "usb", "mirror"):
        p = sub.add_parser(name)
        if name != "sim":
            p.add_argument("port")
        if name != "mirror":
            p.add_argument("commands", nargs="+", help="quote each command separately")
    args = parser.parse_args()
    if args.mode == "live":
        os.environ.setdefault("MUJOCO_GL", "egl")
        from dashboard import serve
        from live import Live

        arm = Live(args.device)
        try:
            serve(arm, args.port, False, live=True)
        finally:
            arm.close()
    elif args.mode == "axis-debug":
        os.environ.setdefault("MUJOCO_GL", "egl")
        from axis_debug import AxisFixture
        from dashboard import serve
        from twin_workspace import strict_loads

        initial = strict_loads(args.snapshot.read_text()) if args.snapshot else None
        serve(AxisFixture(initial), args.port, False, axis_only=True)
    elif args.mode == "web":
        os.environ.setdefault("MUJOCO_GL", "egl")
        from dashboard import serve

        initial = json.loads(args.snapshot.read_text()) if args.snapshot else None
        serve(Twin(initial), args.port, args.pty)
    elif args.mode in ("usb", "mirror"):
        usb = USB(args.port)
        try:
            if args.mode == "mirror":
                mirror(usb)
            else:
                run(usb, args.commands)
        finally:
            usb.port.close()
    elif args.mode == "demo":
        arm = Twin()
        run(arm, ["state", "tool 50", "movej 20 -25 35 10 -30 15"])
        xyz = arm.command("state")["tcp"][:3]
        xyz[2] -= 12
        run(arm, ["movel " + " ".join(map(str, xyz)), "movej 0 0 0 0 0 0", "tool 0"])
    else:
        run(Twin(), args.commands)


if __name__ == "__main__":
    main()
