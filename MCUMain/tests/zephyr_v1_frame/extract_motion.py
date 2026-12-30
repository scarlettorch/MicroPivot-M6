"""Regenerate the independent golden motion fixture from a v1 simulator replay.

Use only for intentional updates. Build and test do not read any replay logs.
"""

import json
from pathlib import Path
import sys


def row(values):
    return "{" + ", ".join(f"{x:.12g}" for x in values) + "}"


def extract(log, output):
    assert log["source"] == "simulator" and log["actuation"] is False
    assert log["sample_ms"] == 5 and log["trace_ms"] == 50
    assert [m["target"]["kind"] for m in log["moves"]] == ["MOVEL", "MOVEP", "MOVEJ"]
    assert log["rejected"]["error"] == "line_failed"
    failed = next(
        pair["request"]["args"]
        for pair in log["transactions_without_heartbeats_or_state_events"]
        if pair["reply"] == log["rejected"]
    )
    xyz = log["start"]["tcp"][:3]
    xyz[2] += 5
    assert failed["kind"] == "MOVEL" and failed["xyz_mm"] == xyz
    assert "rpy_deg" not in failed
    print(
        "/* Offline v1 replay with bare coupler. Expected targets every 50 ms. */",
        file=output,
    )
    print("static const m6_move rejected = {", file=output)
    print(
        f"    M6_MOVEL_XYZ, {row(xyz)}, {int(failed['duration_s'] * 1000)}", file=output
    )
    print("};", file=output)
    print("static const struct test_move moves[] = {", file=output)
    for move in log["moves"]:
        target, plan = move["target"], move["planned"]
        kind = target["kind"]
        c_kind = "M6_MOVEL_XYZ" if kind == "MOVEL" else "M6_" + kind
        goal = target.get("q_deg", target.get("xyz_mm", []) + target.get("rpy_deg", []))
        assert len(goal) == (3 if kind == "MOVEL" else 6)
        assert move["transitions"][-1]["status"] == "DONE"
        assert plan["segments"] == 1 and plan["duration_s"] == target["duration_s"]
        duration_ms = int(plan["duration_s"] * 1000)
        start_ms = move["transitions"][0]["at_ms"]
        print("\t{", file=output)
        print(f'\t\t.name = "{kind}",', file=output)
        print(f"\t\t.start_deg = {row(plan['start_deg'])},", file=output)
        print(f"\t\t.move = {{{c_kind}, {row(goal)}, {duration_ms}}},", file=output)
        print(f"\t\t.end_tcp = {row(plan['end_tcp'])},", file=output)
        print("\t\t.target_deg = (const double [][6]){", file=output)
        for n, t in enumerate(range(50, duration_ms + 1, 50)):
            state = move["trace"][n]
            assert state["at_ms"] - start_ms == t
            print(f"\t\t\t{row(state['target_deg'])},", file=output)
        print("\t\t},\n\t},", file=output)
    print("};", file=output)


if __name__ == "__main__":
    extract(json.loads(Path(sys.argv[1]).read_text()), sys.stdout)
