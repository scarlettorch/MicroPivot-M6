"""Rehearse wrist separation offline. No serial or HTTP transport."""

import json
import math
import os

import numpy as np

from m6 import ROOT, Twin


def build(snapshot):
    import mujoco as mj

    if (
        snapshot.get("source") != "can_readonly"
        or snapshot.get("drive_state") != [0] * 6
        or snapshot.get("estop") is not True
        or snapshot.get("tool_mm") != 0
        or ("tool" in snapshot and snapshot["tool"] != {"id": 0, "tcp": [0]*6, "mass_g": None})
    ):
        raise ValueError(
            "Expected a locked, disabled six-axis snapshot with no added tool"
        )
    spec = mj.MjSpec.from_file(str(ROOT / "model/m6.xml"))
    model = spec.compile()
    data = mj.MjData(model)
    q = np.radians(snapshot["q_deg"])
    if (
        q.shape != (6,)
        or not np.isfinite(q).all()
        or np.any(np.abs(q) > model.jnt_range[:, 1])
    ):
        raise ValueError("Invalid joint vector")
    data.qpos[:] = q
    mj.mj_forward(model, data)
    wrist = model.body("link6").id
    (cylinder,) = [
        i
        for i in range(model.ngeom)
        if model.geom_bodyid[i] == wrist
        and model.geom_type[i] == mj.mjtGeom.mjGEOM_CYLINDER
    ]
    r, h, _ = model.geom_size[cylinder]

    def bottom(d, geom):
        nz = abs(d.geom_xmat[geom, 8])
        return d.geom_xpos[geom, 2] - h * nz - r * math.sqrt(max(0, 1 - nz * nz))

    support_z = bottom(data, cylinder)
    x, y, _ = data.site("tcp").xpos
    if (
        not 0 < support_z < 0.04
        or not math.dist(snapshot["tcp"][:3], data.site("tcp").xpos * 1000) <= 0.01
    ):
        raise ValueError("Not the measured wrist contact pose")
    spec.worldbody.add_geom(
        name="wrist_pad",
        type=mj.mjtGeom.mjGEOM_BOX,
        pos=[x, y, support_z / 2],
        size=[0.075, 0.075, support_z / 2],
        rgba=[0.82, 0.21, 0.12, 1],
    )
    model = spec.compile()
    sim = Twin(initial=snapshot, model=model)
    pad = model.geom("wrist_pad").id
    (cylinder,) = [
        i
        for i in range(model.ngeom)
        if model.geom_bodyid[i] == model.body("link6").id
        and model.geom_type[i] == mj.mjtGeom.mjGEOM_CYLINDER
    ]

    def gap():
        return 1000 * (bottom(sim.data, cylinder) - support_z)

    return sim, pad, cylinder, gap


def run(snapshot, render=False):
    sim, pad, wrist, gap = build(snapshot)
    start = sim.command("state")
    x, y, z = start["tcp"][:3]
    plan = sim.command(f"movel {x} {y} {z + 5} 3")
    if not plan["ok"]:
        raise ValueError(plan)
    track = []
    result = dict(
        source="offline_mujoco",
        assumptions="Estimated local support at initial contact, ideal gravity compensation, no added tool",
        initial_gap_mm=round(gap(), 6),
        start=start["tcp"],
        samples=track,
    )
    if abs(result["initial_gap_mm"]) > 0.001:
        raise ValueError("Initial contact not established")
    for i in range(800):
        sim.tick()
        state = sim.command("state")
        g = gap()
        if (
            state["mode"] == "fault"
            or g < -0.01
            or any(set(c.geom) != {pad, wrist} for c in sim.data.contact)
        ):
            raise ValueError("Unexpected contact or controller fault")
        track.append(
            dict(
                t=round((i + 1) * 0.005, 3),
                gap_mm=round(g, 6),
                q_deg=state["q_deg"],
                tcp=state["tcp"],
                contacts=sim.data.ncon,
            )
        )
        if state["mode"] == "idle":
            break
    else:
        raise ValueError("Lift did not settle")
    result.update(
        end_gap_mm=track[-1]["gap_mm"],
        end=state["tcp"],
        max_lateral_mm=max(math.dist((x, y), v["tcp"][:2]) for v in track),
        max_orientation_deg=max(
            math.dist(start["tcp"][3:], v["tcp"][3:]) for v in track
        ),
    )
    if (
        abs(result["end_gap_mm"] - 5) > 0.02
        or track[-1]["contacts"]
        or result["max_lateral_mm"] > 0.05
    ):
        raise ValueError("Wrist did not separate as planned")
    if render:
        draw(sim, result)
    return result


def draw(sim, result):
    from PIL import Image, ImageDraw, ImageFont
    import mujoco as mj

    def font(n):
        return ImageFont.truetype(
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc", n, index=2
        )

    m, d = sim.model, sim.data
    cam = mj.MjvCamera()
    mj.mjv_defaultFreeCamera(m, cam)
    x, y, z = result["start"][:3]
    cam.lookat[:] = [x / 1000, y / 1000, z / 1000 + 0.014]
    cam.azimuth, cam.elevation, cam.distance = 100, -3, 0.135
    canvas = Image.new("RGB", (1260, 670), "#eef3f6")
    pen = ImageDraw.Draw(canvas)
    pen.text((32, 15), "MicroPivot M6   /   J6 离地预演", font=font(32), fill="#102e43")
    pen.text(
        (1228, 40),
        "MuJoCo 仿真   ·   实机未运动",
        font=font(23),
        anchor="rm",
        fill="#006d65",
    )
    with mj.Renderer(m, 442, 590) as renderer:
        for j, idx in enumerate((0, -1)):
            f = result["samples"][idx]
            d.qpos[:] = np.radians(f["q_deg"])
            mj.mj_forward(m, d)
            renderer.update_scene(d, camera=cam)
            left = 32 + 606 * j
            canvas.paste(Image.fromarray(renderer.render()), (left, 80))
            label = (
                "初始接触   /   0.00 mm"
                if not j
                else f"抬升后   /   {f['gap_mm']:.2f} mm"
            )
            pen.text((left, 538), label, font=font(25), fill="#102e43")
    pen.text(
        (32, 601),
        "支撑面按现场接触状态估算。图中间隙只代表模型计算结果，未测量实物净空。",
        font=font(21),
        fill="#475f70",
    )
    canvas.save(ROOT / "docs/j6-lift.png")


if __name__ == "__main__":
    os.environ.setdefault("MUJOCO_GL", "egl")
    sample = json.loads((ROOT / "docs/j6-contact-snapshot.json").read_text())
    report = run(sample, render=True)
    (ROOT / "build/readings").mkdir(parents=True, exist_ok=True)
    (ROOT / "build/readings/j6-lift.json").write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k != "samples"}, indent=2))
    print("ticks", len(report["samples"]))
