#!/usr/bin/env python3
"""Test Zephyr through a pseudo-terminal, or expose it for m6.py usb/mirror."""

import argparse
import json
import math
import os
from pathlib import Path
import pty
import subprocess
import sys
import time
import tty


def run_tests(port):
    # Import the real host client. QEMU and the serial line replace the board.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from m6 import USB, run

    arm = USB(port)

    def send(command, error=None):
        reply = arm.command(command)
        if reply["ok"] != (error is None) or reply.get("error") != error:
            raise AssertionError((command, reply))
        return reply

    def wait_idle(heartbeat=False):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            status = send("state")
            if status["mode"] == "idle":
                return status
            if heartbeat:
                assert send("heartbeat")["heartbeat_ms"] == 750
            time.sleep(0.05)
        raise TimeoutError(status)

    with arm.port:
        start = send("state")
        assert start["source"] == "loopback" and start["current_a"] is None
        assert start["mode"] == "idle" and start["tool_mm"] == 0
        send("monitor 1 0 0 0 0 0", "current_missing")
        send("tool 80.1", "tool_length")

        # Send malformed wire data directly, bypassing validation in m6.py.
        for data, error in [(b"m6 tool 0 1 2 3 4 5 6 7 8", "arguments"),
                            (b"m6 tool 50" + b" " * 260, "line_too_long")]:
            arm.port.write(data + b"\n")
            reply = json.loads(arm.port.readline())
            assert not reply["ok"] and reply["error"] == error
        assert send("state")["tool_mm"] == 0

        send("tool 42 3 -2 40 0 15 25 74.5")
        assert send("tool-info")["tool"] == {"id": 42, "tcp": [3,-2,40,0,15,25], "mass_g": 74.5}
        send("tool 42 1 0 80 0 0 0", "tool_invalid")
        assert send("state")["tool"]["id"] == 42
        installed = send("tool 40.5")
        assert installed["tool_mm"] == 40.5
        assert abs(math.dist(start["tcp"][:3], installed["tcp"][:3]) - 40.5) < 0.001
        target = [10, -10, 15, 0, 10, 0]
        joints = " ".join(map(str, target))
        requested = send(f"fk {joints}")["tcp"]
        send(f"movej {joints}")
        send("tool 5", "busy")
        assert send("state")["mode"] == "moving"
        final = wait_idle(heartbeat=True)
        assert not final["estop"]
        assert math.dist(final["q_deg"], target) < 0.001
        assert math.dist(final["tcp"], requested) < 0.001
        pose = " ".join(map(str, requested))
        assert math.dist(send("ik " + pose)["q_deg"], target) < 0.01
        assert math.dist(send("solutions " + pose)["solutions_deg"][0], target) < 0.01
        tilted = send("fk 10 -10 15 0 12 0")["tcp"]
        goal = " ".join(map(str, tilted))
        assert send("plan-line " + goal)["actuation"] is False
        send("movel " + goal)
        assert math.dist(wait_idle(heartbeat=True)["tcp"], tilted) < 0.03
        send("movel " + pose)
        wait_idle(heartbeat=True)

        x, y, z = requested[:3]
        # Exercise the CLI's automatic heartbeat on a long linear move.
        run(arm, [f"movel {x} {y} {z - 2} 2"])
        assert math.dist(wait_idle()["tcp"][:3], [x, y, z - 2]) < 0.02
        send(f"movep {pose} 2.0")
        # Keep polling and send malformed heartbeats. Neither may refresh
        # the deadline, and a new heartbeat must not resume the motion.
        send("heartbeat")
        started = time.monotonic()
        while not send("state")["estop"]:
            assert time.monotonic() - started < 1.6
            assert not arm.command("heartbeat 1")["ok"]
            time.sleep(0.08)
        assert time.monotonic() - started >= 0.65
        interrupted = wait_idle()
        assert interrupted["estop"]
        assert math.dist(interrupted["tcp"][:3], requested[:3]) > 0.5
        send("heartbeat")
        time.sleep(0.1)
        assert send("state") == interrupted
        send("movej 0 0 0 0 0 0", "estop")
        assert not send("reset-estop")["estop"]
        send(f"movep {pose} 2.0")
        send("stop")
        stopped = wait_idle()
        send("movej 0 0 0 0 0 0")
        assert send("estop")["estop"]
        send("clear", "no_fault")
        send("movej 0 0 0 0 0 0", "estop")
        assert wait_idle()["estop"]
        assert not send("reset-estop")["estop"]
        assert send("state")["mode"] == "idle"
        assert math.dist(stopped["q_deg"], stopped["target_deg"]) < 0.001
    print("PASS: m6.py, Zephyr ARM UART, tool offset, motion, FK/IK, stop and heartbeat timeout")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build_dir", type=Path, help="west build directory for mps2/an386")
    parser.add_argument("--serve", action="store_true", help="keep running until Ctrl+C")
    args = parser.parse_args()
    cache = (args.build_dir / "CMakeCache.txt").read_text().splitlines()
    qemu = next(line.split("=", 1)[1] for line in cache if line.startswith("QEMU:FILEPATH="))
    command = [qemu, "-machine", "mps2-an386", "-display", "none", "-monitor", "none",
               "-serial", "stdio", "-kernel", args.build_dir / "zephyr/zephyr.elf"]

    master, slave = pty.openpty()
    try:
        tty.setraw(slave)
        with subprocess.Popen(command, stdin=master, stdout=master) as proc:
            try:
                time.sleep(0.5)
                if args.serve:
                    print(os.ttyname(slave), flush=True)
                    proc.wait()
                else:
                    run_tests(os.ttyname(slave))
            except KeyboardInterrupt:
                if not args.serve:
                    raise
            finally:
                proc.terminate()
    finally:
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    main()
