"""Offline illustration and local form for the archived 11:56 bare-arm pose."""

import base64
from io import BytesIO
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from calibration import load  # noqa: E402
from model.generate import OFFSETS  # noqa: E402

DOC = ROOT / "docs"
STEM = "calibration-20261223-1156"
WIDTH, HEIGHT = 1280, 800
CENTER = np.array([105, 0, 111.0])
SCALE = 3.15
TEAL = "#087264"
BLUE = "#2954a5"
INK = "#183b4c"
ORANGE = "#a94b0a"


def draw_side(report):
    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    data = mj.MjData(model)
    data.qpos[:] = np.deg2rad(report["q_deg"])
    mj.mj_forward(model, data)
    rotation = data.body("link1").xmat.reshape(3, 3)
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:] = rotation @ CENTER / 1000
    cam.distance = 1
    cam.azimuth = 270 + report["q_deg"][0]
    cam.elevation = 0
    cam.orthographic = 1
    model.geom_group[model.geom("floor").id] = 5
    opt = mj.MjvOption()
    opt.geomgroup[5] = 0
    opt.sitegroup[:] = 0
    with mj.Renderer(model, HEIGHT, WIDTH) as renderer:
        renderer.update_scene(data, cam, opt)
        for camera in renderer.scene.camera:
            camera.frustum_top = HEIGHT / SCALE / 2000
            camera.frustum_bottom = -camera.frustum_top
        renderer.scene.flags[mj.mjtRndFlag.mjRND_SKYBOX] = 0
        rgb = renderer.render()
    rgb[rgb.max(axis=2) == 0] = [240, 246, 248]
    picture = Image.fromarray(rgb)
    pen = ImageDraw.Draw(picture)

    def project(point):
        a, _, b = (np.asarray(point) @ rotation - CENTER) * SCALE
        return round(WIDTH / 2 - a), round(HEIGHT / 2 - b)

    def face(link, offset):
        body = data.body(link)
        return project(1000 * body.xpos + body.xmat.reshape(3, 3) @ offset)

    def label(x, y, s, color=INK, size=26, anchor="mm", weight="Bold"):
        font = ImageFont.truetype(
            f"/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc", size, index=2
        )
        pen.text((x, y), s, fill=color, font=font, anchor=anchor)

    def dash(x1, x2, y, color):
        for x in range(x1, x2, 14):
            pen.line([x, y, min(x + 8, x2), y], color, 2)

    # Shoulder and elbow full-circle centres coincide with their CAD axes
    # to within 0.021 mm. J5 face is 6.053 mm along its local +Y axis.
    a = face("link1", [0, 33.5, 40.1])
    b = face("link3", [0, 6, -0.02055])
    c = face("link5", [0, 6.0531, 0])
    tab = project(report["geometry"]["tab_xyz_mm"])
    baseline = project([0, 0, 10])[1]
    if not (c[0] < b[0] < a[0] and b[1] < a[1] < baseline):
        raise ValueError("测点布局仅适用于本次姿态")
    for (x, y), tag, title, col in [
        (a, "A", "肩部 J2 · 四孔", TEAL),
        (b, "B", "肘部 J3 · 六孔", TEAL),
        (c, "C", "手腕 J5 · 选量", BLUE),
    ]:
        pen.line((x, 112, x, y - 25), col, 3)
        pen.rounded_rectangle((x - 124, 39, x + 124, 111), 18, fill=col)
        label(x, 73, tag + "   " + title, "white", 25)
        for w, ink in [(8, "white"), (4, col)]:
            pen.line((x - 20, y, x + 20, y), ink, w)
            pen.line((x, y - 20, x, y + 20), ink, w)
        pen.ellipse((x - 7, y - 7, x + 7, y + 7), col, "white", 2)
    for (x, y), left, tag in [(b, 631, "B"), (a, 786, "A")]:
        dash(left, x - 20, y, TEAL)
        pen.line((left, y, left, baseline), TEAL, 3)
        for end, k in [(y, 1), (baseline, -1)]:
            pen.polygon(
                [(left, end), (left - 8, end + 16 * k), (left + 8, end + 16 * k)], TEAL
            )
        label(left - 20, round((y + baseline) / 2) + 7, tag, TEAL, 34, "rm")
    dash(64, 1230, baseline, INK)
    label(1198, baseline + 55, "统一从底板上表面量起", INK, 27, "rm")
    x, y = tab
    pen.ellipse((x - 23, y - 23, x + 23, y + 23), outline=ORANGE, width=4)
    pen.line([x + 24, y, x + 51, y + 39, 473, y + 39], ORANGE, 3)
    label(468, y + 61, "模型拨片朝底座", ORANGE, 24, "rm")
    label(64, baseline + 43, "正侧视   /   末端在左，底座在右", INK, 24, "lm", "Medium")
    return picture


def main():
    report = load(DOC / (STEM + ".json.gz"))
    pic = draw_side(report)
    buf = BytesIO()
    pic.save(buf, format="PNG", optimize=True)
    png = buf.getvalue()
    (DOC / (STEM + ".png")).write_bytes(png)
    cfg = dict(
        time=report["from_time"],
        q=report["q_deg"],
        g=report["geometry"],
        length=OFFSETS[3][2] + OFFSETS[4][2],
        face_y=OFFSETS[4][1] + 6.0531,
        b_z=-0.02055,
    )
    html = (ROOT / "tools/calibration_form.html").read_text()
    html = html.replace("__DATA__", json.dumps(cfg, allow_nan=False)).replace(
        "__IMAGE__", base64.b64encode(png).decode("ascii")
    )
    (DOC / (STEM + ".html")).write_text(html)


if __name__ == "__main__":
    main()
