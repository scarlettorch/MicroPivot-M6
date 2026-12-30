"""Offline J2 sensitivity with the reported J6 contact as a relative reference."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np


ROOT = Path(__file__).parent


def analyze(log):
    s = log["last"]
    if (
        log["source"] != "can_readonly"
        or s["drive_state"] != [0] * 6
        or not s["estop"]
        or s["tool_mm"] != 0
        or ("tool" in s and s["tool"] != {"id": 0, "tcp": [0]*6, "mass_g": None})
    ):
        raise ValueError("Expected a locked, disabled arm without an added tool")
    samples = np.array([r["q_deg"] for r in log["samples"]])
    if (
        samples.ndim != 2
        or len(samples) < 2
        or samples.shape[1] != 6
        or not np.isfinite(samples).all()
        or np.ptp(samples, axis=0).max() > 0.15
        or any(r["drive_state"] != [0] * 6 or not r["locked"] for r in log["samples"])
    ):
        raise ValueError("Invalid or unstable snapshot")
    spec = mj.MjSpec.from_file(str(ROOT / "model/m6.xml"))
    model = spec.compile()
    data = mj.MjData(model)
    q = np.radians(samples.mean(axis=0))
    if np.any(q < model.jnt_range[:, 0]) or np.any(q > model.jnt_range[:, 1]):
        raise ValueError("Outside model limits")
    j2 = model.joint("J2").id
    link = model.body("link6").id
    parts = []
    for i in range(model.ngeom):
        geom = model.geom(i)
        if geom.bodyid[0] == link and geom.type[0] == mj.mjtGeom.mjGEOM_MESH:
            mesh = model.mesh(geom.dataid[0])
            start, count = int(mesh.vertadr[0]), int(mesh.vertnum[0])
            parts.append((i, mesh.name, model.mesh_vert[start : start + count]))

    def lowest():
        # Mesh coordinates include MuJoCo's compile-time recentering.
        return min(
            (
                float(np.min(vertices @ data.geom_xmat[i, 6:9]) + data.geom_xpos[i, 2]),
                name,
            )
            for i, name, vertices in parts
        )

    data.qpos[:] = q
    mj.mj_forward(model, data)
    origin, part = lowest()
    tcp = data.site("tcp").xpos.copy()
    jac = np.zeros((3, model.nv))
    mj.mj_jacSite(model, data, jac, None, model.site("tcp").id)
    response = dict(
        source="offline_mujoco",
        samples=len(samples),
        q_mean_deg=np.degrees(q).round(5).tolist(),
        j2_span_deg=round(float(np.ptp(samples[:, j2])), 5),
        tcp_xyz_mm=(1000 * tcp).round(5).tolist(),
        lowest_part=part,
        nominal_lowest_mm=round(origin * 1000, 5),
        contact_reference="Reported J6 contact at measured pose. Horizontal plane assumed.",
        j2_tcp_mm_per_deg=(jac[:, j2] * np.pi / 180 * 1000).round(5).tolist(),
        fixed_other_joints=[],
    )
    # This is a geometric finite difference, not a request to a motor.
    for delta in (-0.1, 0, 0.1):
        data.qpos[j2] = q[j2] + np.radians(delta)
        mj.mj_forward(model, data)
        z, name = lowest()
        response["fixed_other_joints"].append(
            dict(
                j2_change_deg=delta,
                lowest_part=name,
                vertical_change_mm=round((z - origin) * 1000, 5),
                tcp_change_mm=((data.site("tcp").xpos - tcp) * 1000).round(5).tolist(),
            )
        )

    # Compare with the other five joints passive, without a physical fixture.
    data.qpos[:] = q
    mj.mj_forward(model, data)
    (cylinder,) = [
        i
        for i in range(model.ngeom)
        if model.geom_bodyid[i] == link
        and model.geom_type[i] == mj.mjtGeom.mjGEOM_CYLINDER
    ]
    radius, half, _ = model.geom_size[cylinder]
    nz = abs(data.geom_xmat[cylinder, 8])
    z0 = (
        data.geom_xpos[cylinder, 2]
        - half * nz
        - radius * np.sqrt(max(0.0, 1 - nz * nz))
    )
    # Add a local support under the wrist, preserving the original base plane.
    spec.worldbody.add_geom(
        name="support",
        type=mj.mjtGeom.mjGEOM_BOX,
        pos=[tcp[0], tcp[1], z0 - 0.005],
        size=[0.075, 0.075, 0.005],
    )
    model = spec.compile()
    data = mj.MjData(model)
    data.qpos[:] = q
    model.body_gravcomp[:] = 0
    a = model.actuator("J2").id
    passive = np.arange(model.nu) != a
    model.actuator_gainprm[passive, 0] = 0
    model.actuator_biasprm[passive, 1:3] = 0
    data.ctrl[:] = q
    mj.mj_forward(model, data)
    trace = []
    for tick in range(101):
        if tick:
            mj.mj_step(model, data)
            mj.mj_forward(model, data)
        if tick % 10 == 0:
            pairs = [
                [
                    model.geom(g).name or model.body(model.geom_bodyid[g]).name
                    for g in c.geom
                ]
                for c in data.contact
            ]
            trace.append(
                dict(
                    ms=round(data.time * 1000, 3),
                    q_change_deg=np.degrees(data.qpos - q).round(5).tolist(),
                    tcp_change_mm=((data.site("tcp").xpos - tcp) * 1000)
                    .round(5)
                    .tolist(),
                    contacts=pairs,
                )
            )
    response["only_j2_position_servo"] = dict(
        assumption="Constant J2 reference, no other actuators, no fixtures, simplified rigid plane.",
        contact_plane_mm=round(z0 * 1000, 5),
        trace=trace,
    )
    return response


if __name__ == "__main__":
    record = json.loads((ROOT / "docs/j2-measured-v8.json").read_text())
    print(json.dumps(analyze(record), indent=2, allow_nan=False))
