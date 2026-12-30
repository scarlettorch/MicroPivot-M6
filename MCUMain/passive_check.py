"""Reproduce the unpowered, unsupported baseline offline from a saved pose."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np


ROOT = Path(__file__).parent


def simulate(sample):
    if (
        sample.get("source") != "can_readonly"
        or sample.get("drive_state") != [0] * 6
        or sample.get("estop") is not True
        or sample.get("tool_mm") != 0
        or ("tool" in sample and sample["tool"] != {"id": 0, "tcp": [0]*6, "mass_g": None})
    ):
        raise ValueError("Expected a locked, disabled bare flange snapshot")
    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    data = mj.MjData(model)
    q = np.radians(sample["q_deg"])
    if (
        q.shape != (6,)
        or not np.isfinite(q).all()
        or np.any(np.abs(q) > model.jnt_range[:, 1])
    ):
        raise ValueError("Invalid initial pose")
    data.qpos[:] = q
    model.body_gravcomp[:] = 0
    model.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_ACTUATION)
    mj.mj_forward(model, data)
    xyz = data.site("tcp").xpos.copy() * 1000
    if not np.allclose(xyz, sample["tcp"][:3], atol=0.001, rtol=0):
        raise ValueError("Measured and simulated starting poses do not match")
    result = dict(
        source="offline_mujoco",
        assumptions="No fixture, payload, active torques or gravity compensation. Simplified collision shapes.",
        start_xyz_mm=xyz.tolist(),
        initial_gravity_bias_nm=data.qfrc_bias.copy().tolist(),
        first_contact=None,
        samples=[],
    )
    for step in range(round(0.2 / model.opt.timestep) + 1):
        if step:
            mj.mj_step(model, data)
            mj.mj_forward(model, data)
        time_ms = round(data.time * 1000, 3)
        if step % 5 == 0 or data.ncon:
            result["samples"].append(
                dict(
                    ms=time_ms,
                    xyz_mm=(data.site("tcp").xpos * 1000).round(5).tolist(),
                    q_deg=np.degrees(data.qpos).round(5).tolist(),
                )
            )
        if data.ncon:
            contact = data.contact[0]
            result["first_contact"] = dict(
                ms=time_ms,
                bodies=[model.body(model.geom(g).bodyid[0]).name for g in contact.geom],
                tcp_drop_mm=round(float(xyz[2] - data.site("tcp").xpos[2] * 1000), 4),
            )
            break
    return result


if __name__ == "__main__":
    data = json.loads((ROOT / "docs/can-bench-v8.json").read_text())
    print(json.dumps(simulate(data["end"]), indent=2, allow_nan=False))
