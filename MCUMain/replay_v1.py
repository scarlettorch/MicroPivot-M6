"""Slow v1 protocol exercise over a private memory stream. No equipment access."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from m6 import ROOT
from planning import rotation
from protocol_v1_sim import VirtualM6
from protocol_v1_wire import FrameDecoder, dumps, encode_frame

SNAPSHOT = "verify-arm-20261223-0049.json"


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


class Loopback:
    """Test host exercising the actual framed byte stream and virtual clock."""

    def __init__(self, q_deg, *, tool=None, spec=None):
        self.twin = VirtualM6(q_deg, virtual_motion=True)
        self.rx = FrameDecoder(reply=True)
        self.seq = self.event_seq = 0
        self.events = []
        self.log = []
        self.messages = []
        self.session = None
        caps = self.call("HELLO")
        require(
            caps["source"] == "simulator"
            and caps["actuation"] is False
            and caps["profile"] == "m6-v1-virtual"
            and "EXECUTE" in caps["ops"],
            "expected isolated virtual profile",
        )
        self.period = caps["heartbeat_ms"]
        if tool is None and spec is None:
            examples = json.loads(
                (ROOT.parent / "protocol/examples/control-v1.json").read_text()
            )
            for case in examples["cases"]:
                req = case["request"]
                if case["reply"]["ok"] and req["op"] in ("SET_TOOL", "SET_ZONE"):
                    self.call(req["op"], **req["args"])
        else:
            require(tool is not None and spec is not None, "need tool and workcell")
            self.call("SET_TOOL", expected_rev=0, tool=tool)
            self.call("SET_ZONE", expected_rev=0, spec=spec)
            require(
                self.call("GET_TOOL")["tool"] == tool
                and self.call("GET_ZONE")["spec"] == spec,
                "configuration mismatch",
            )
        self.call("SUBSCRIBE", period_ms=50)

    def _decode(self, stream):
        for payload in self.rx.feed(stream):
            msg = json.loads(payload)
            self.messages.append(msg)
            if self.session is None:
                require(msg.get("op") == "HELLO" and msg.get("ok"), msg)
                self.session = msg["session"]
            require(msg["session"] == self.session and msg["v"] == 1, msg)
            if msg["id"]:
                yield msg
            else:
                self.event_seq += 1
                require(msg["seq"] == self.event_seq, msg)
                self.events.append(msg)
                if msg["event"] == "TASK":
                    self.log.append(msg)
        require(self.rx.dropped == 0, "corrupt stream")

    def call(self, op, *, expected=None, **args):
        self.seq += 1
        req = dict(v=1, id=self.seq, op=op, args=args)
        if self.session:
            req["session"] = self.session
        self.messages.append(req)
        log_index = len(self.log)
        wire = encode_frame(dumps(req), self.seq)
        # Exercise the USB length prefix, header and body across read boundaries.
        output = b"".join(self.twin.feed(b) for b in (wire[:1], wire[1:23], wire[23:]))
        (reply,) = list(self._decode(output))
        require(reply["id"] == self.seq and reply["op"] == op, reply)
        if op != "HEARTBEAT":
            self.log.insert(log_index, dict(request=req, reply=reply))
        if expected:
            require(not reply["ok"] and reply["error"] == expected, reply)
            return reply
        require(reply["ok"], reply)
        return reply["data"]

    def advance(self, ms):
        require(not list(self._decode(self.twin.advance(ms))), "unsolicited reply")

    def run(self, *, hold_ms=0, keep_enabled=False, **target):
        """Run a task on the in-memory twin, optionally chaining a following task."""
        require(
            type(hold_ms) is int and 0 <= hold_ms <= 30000 and hold_ms % 5 == 0,
            "invalid hold duration",
        )
        require(type(keep_enabled) is bool, "invalid virtual task boundary")
        start = self.call("STATE")
        require(start["mode"] in ("LOCKED", "READY"), "unexpected virtual state")
        p = self.call(
            "PLAN", tool_rev=start["tool_rev"], zone_rev=start["zone_rev"], **target
        )
        if start["mode"] == "LOCKED":
            self.call("ENABLE")
        else:
            self.call("HEARTBEAT")
        first = len(self.events)
        accepted = self.call("EXECUTE", plan_id=p["plan_id"])
        execute_id = self.seq
        require(accepted["status"] == "ACCEPTED", accepted)
        elapsed = 0
        tracking = peak = 0.0
        while elapsed < p["duration_s"] * 1000 + 2100:
            if elapsed % self.period == 0:
                self.call("HEARTBEAT")
            prev = len(self.events)
            self.advance(5)
            elapsed += 5
            d = self.twin.data
            tracking = max(tracking, float(np.abs(np.rad2deg(d.qpos - d.ctrl)).max()))
            peak = max(peak, float(np.abs(np.rad2deg(d.qvel)).max()))
            if any(
                e["event"] == "TASK"
                and e["data"]["task_id"] == accepted["task_id"]
                and e["data"]["status"] in ("FAILED", "CANCELLED", "DONE")
                for e in self.events[prev:]
            ):
                break
        task = self.call("TASK", execute_id=execute_id)
        history = [e["data"] for e in self.events[first:] if e["event"] == "TASK"]
        require(
            [t["status"] for t in history]
            == ["ACCEPTED", "RUNNING", "SETTLING", "DONE"]
            and all(t["task_id"] == accepted["task_id"] for t in history)
            and task == history[-1],
            history,
        )
        end = self.call("STATE")
        require(end["mode"] == "READY" and end["task_id"] is None, end)
        for held in range(0, hold_ms, self.period):
            self.call("HEARTBEAT")
            self.advance(min(self.period, hold_ms - held))
        if hold_ms:
            after = self.call("STATE")
            require(
                after["mode"] == "READY"
                and after["enabled"]
                and after["at_ms"] == end["at_ms"] + hold_ms
                and after["q_deg"] == end["q_deg"],
                "虚拟保持异常",
            )
        if not keep_enabled:
            require(self.call("DISABLE")["locked"], "not locked")
        tip = end["tcp"]
        goal = target.get("xyz_mm", p["end_tcp"][:3])
        orient = target.get(
            "rpy_deg",
            start["tcp"][3:] if target["kind"] == "MOVEL" else p["end_tcp"][3:],
        )
        rot = rotation(orient).T @ rotation(tip[3:])
        angle = math.degrees(math.acos(max(-1, min(1, (np.trace(rot) - 1) / 2))))
        return dict(
            target=target,
            planned=p,
            elapsed_ms=elapsed,
            held_ms=hold_ms,
            start_mode=start["mode"],
            transitions=history,
            end_deg=end["q_deg"],
            end_tcp=tip,
            delta_deg=np.subtract(end["q_deg"], start["q_deg"]).tolist(),
            tcp_error_mm=math.dist(tip[:3], goal),
            angle_error_deg=angle,
            max_tracking_deg=tracking,
            peak_speed_deg_s=peak,
            trace=[e["data"] for e in self.events[first:] if e["event"] == "STATE"],
        )


def exercise(*, transcript=None):
    snapshot = json.loads((ROOT / "docs" / SNAPSHOT).read_text())
    require(
        snapshot["ok"] and snapshot["drive_state"] == [0] * 6, "invalid recorded start"
    )
    host = Loopback(snapshot["q_deg"])
    start = host.call("STATE")
    require(math.dist(snapshot["tcp"][:3], start["tcp"][:3]) < 0.001, "model mismatch")
    x, y, z = start["tcp"][:3]
    blocked = host.call(
        "PLAN",
        kind="MOVEL",
        xyz_mm=[x, y, z + 5],
        duration_s=12,
        tool_rev=1,
        zone_rev=1,
        expected="line_failed",
    )
    slow = host.run(kind="MOVEL", xyz_mm=[x, y, z + 1], duration_s=6)
    angled = host.run(
        kind="MOVEP",
        xyz_mm=slow["end_tcp"][:3],
        rpy_deg=[*slow["end_tcp"][3:5], slow["end_tcp"][5] + 0.25],
        duration_s=4,
    )
    back = host.run(kind="MOVEJ", q_deg=start["q_deg"], duration_s=6)
    moves = [slow, angled, back]
    for result in moves:
        require(
            result["tcp_error_mm"] < 0.08 and result["angle_error_deg"] < 0.05,
            result["end_tcp"],
        )
        require(result["peak_speed_deg_s"] < 2, result["peak_speed_deg_s"])
    host.call("SUBSCRIBE", period_ms=0)
    final = host.call("STATE")
    require(final["locked"] and not final["enabled"], final)
    if transcript is not None:
        transcript.update(
            profile="m6-v1-virtual",
            source="simulator",
            actuation=False,
            zone="example_only",
            messages=host.messages,
        )
    return dict(
        source="simulator",
        actuation=False,
        profile="m6-v1-virtual",
        snapshot=SNAPSHOT,
        zone="example_only",
        sample_ms=5,
        trace_ms=50,
        start=start,
        rejected=blocked,
        moves=moves,
        final=final,
        requests=host.seq,
        events=host.event_seq,
        transactions_without_heartbeats_or_state_events=host.log,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--report", type=Path, help="Save virtual tasks and 50 ms samples as JSON"
    )
    parser.add_argument(
        "--transcript", type=Path, help="Save all JSON messages in wire order"
    )
    args = parser.parse_args()
    transcript = {}
    result = exercise(transcript=transcript)
    if args.transcript:
        with args.transcript.open("xb") as out:
            out.write(dumps(transcript) + b"\n")
    print("MuJoCo · m6-v1-virtual · actuation=false")
    print("MOVEL +5 mm:", result["rejected"]["error"])
    for m in result["moves"]:
        print(
            f"{m['target']['kind']} DONE {m['elapsed_ms']} ms, "
            f"v_max={m['peak_speed_deg_s']:.4f} deg/s, TCP err={m['tcp_error_mm']:.5f} mm, "
            f"rotation err={m['angle_error_deg']:.5f} deg, tracking={m['max_tracking_deg']:.4f} deg"
        )
    print(
        f"{result['requests']} requests, {result['events']} events, final {result['final']['mode']}"
    )
    if args.report:
        # Never open an arbitrary output device, symlink or existing file.
        with args.report.open("xb") as out:
            out.write(dumps(result) + b"\n")


if __name__ == "__main__":
    main()
