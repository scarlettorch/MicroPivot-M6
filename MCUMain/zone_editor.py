"""Local workcell editor using the existing twin UI. No USB or CAN access."""

import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Lock

import mujoco as mj

from jog import HOME, ROOT, SERIAL
from twin_workspace import BARE, Workspace, strict_loads


def reference(model, path=HOME):
    """Draw measured anchors, including out-of-limit angles, for display only."""
    row = strict_loads(path.read_text())
    q = row["q_deg"]
    if (
        row.get("schema") != 1
        or row.get("source") != "signed_xout"
        or row.get("serial") != SERIAL
        or len(q) != 6
        or not all(type(v) in (int, float) and abs(v) <= 180.001 for v in q)
    ):
        raise ValueError("invalid home")
    d = mj.MjData(model)
    d.qpos[:] = [math.radians(v) for v in q]
    mj.mj_kinematics(model, d)
    tcp = (d.body("flange").xpos * 1000).tolist()
    points = (d.xanchor * 1000).tolist() + [tcp, tcp]
    warnings = []
    for i, v in enumerate(q):
        lo, hi = map(math.degrees, model.jnt_range[i])
        if not lo - 1e-6 <= v <= hi + 1e-6:
            warnings.append(
                f"J{i + 1} 为 {v:.2f}°，超出模型范围 {lo:.0f}° 至 {hi:.0f}°。"
            )
        elif min(abs(v - lo), abs(v - hi)) < 1e-6:
            warnings.append(f"J{i + 1} 为 {v:g}°，正好在模型限位。")
    return points, " ".join(warnings), q


def editor(workspace):
    model = workspace.positions.model
    try:
        points, note, q = reference(model)
    except (OSError, ValueError, KeyError, TypeError):
        points, note, q = None, "本机复位参考不可用。", None
    page = (ROOT / "workspace.html").read_text()
    page = page.replace("<!--MAP-->", (ROOT / "twin_map.js").read_text())
    page = page.replace(
        "/*J1_ORBIT*/ null", json.dumps(workspace.positions.first_joint_orbit())
    )
    page = page.replace(
        "collision: result?.collision || null,",
        "collision: " + json.dumps(points) + ",",
    )
    page = page.replace("受限姿态", "复位参考").replace(
        "工作区与轨迹", "工作区与禁入区"
    )
    page = page.replace("实机跟随已锁定　·　J6 净空未确认", "离线编辑　·　仅保存至本机")
    page = page.replace(
        "等待静止的六轴反馈。",
        note + " 红线仅显示复位参考的关节连线。以下检查只针对目标姿态。",
    )
    page = page.replace(
        "区域已编辑。请核对范围并检查当前姿态。",
        "区域已编辑。请按工位实测值核对范围。" + note,
    )
    page = page.replace(
        "保存区域不会允许运动。", "主控仍使用板上配置。同步新版本前点动将被拒绝。"
    )
    page = page.replace(
        '<div class="wc-status" role="status" id="wcResult">',
        '<div class="wc-status" id="homeCheck" role="status"></div>'
        '<div class="wc-status" role="status" id="wcResult">',
    )
    page = page.replace(
        "    function redraw() {",
        """
    let pendingHome, homeSeq = 0;
    function redraw() {
      const s = ++homeSeq, box = document.getElementById("homeCheck");
      clearTimeout(pendingHome);
      box.textContent = "正在核对复位姿态…";
      pendingHome = setTimeout(async () => {
        try {
          const r = await api("/home-check", {spec, q_deg: HOME_Q});
          if (s !== homeSeq) return;
          const g = r.goal, zone = g.zone === "bounds" ? "工作区外框" : g.zone;
          box.classList.toggle("wc-error", !g.ok);
          box.textContent = (editing ? "草稿" : "当前配置") +
            (g.ok ? " · 复位姿态通过几何检查" : " · 复位姿态受限") +
            " · 第 " + g.link.replace("link", "") + " 连杆与" + zone +
            "的模型余量为 " + g.clearance_mm.toFixed(2) + " mm（已计入额外余量）";
        } catch (e) {
          if (s !== homeSeq) return;
          box.classList.add("wc-error");
          box.textContent = "复位姿态检查失败。请核对数值或刷新页面。";
        }
      }, 200);
    """.replace("HOME_Q", json.dumps(q)),
    )
    return (
        """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>MicroPivot M6 · 禁入区编辑</title>
<style>
*{box-sizing:border-box}
body{background:#edf2f5;color:#173046;margin:0;padding:16px;font:15px system-ui,sans-serif}
main{margin:auto;max-width:1360px}
section{background:white;border-radius:14px}
h2{font-size:20px}small{font-weight:400;color:#526b7e;font-size:13px}
button{cursor:pointer}
#wcMove,#wcHere,#workcell .wc-legend a,#workcell .wc-legend span:nth-child(-n+3){display:none}
#workcell #wcResult{background:#fff2dc;color:#854618;line-height:1.55}
</style><main>"""
        + page
        + "</main></html>"
    ).encode()


def serve(port=8766):
    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    workspace = Workspace(model)
    geometry_lock = Lock()

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(5)

        def reply(self, data):
            html = isinstance(data, bytes)
            if not html:
                data = json.dumps(data, allow_nan=False).encode()
            self.send_response(200)
            self.send_header(
                "Content-Type",
                "text/html; charset=utf-8" if html else "application/json",
            )
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(data)

        def local(self):
            host = self.headers.get("Host")
            return host in {f"127.0.0.1:{port}", f"localhost:{port}"}

        def do_GET(self):
            if not self.local():
                return self.send_error(403)
            if self.path == "/":
                with geometry_lock:
                    page = editor(workspace)
                self.reply(page)
            elif self.path == "/zones":
                self.reply(workspace.config())
            else:
                self.send_error(404)

        def do_POST(self):
            if (
                self.path not in ("/zones", "/home-check")
                or not self.local()
                or self.headers.get("Origin") != "http://" + self.headers["Host"]
                or self.headers.get("Content-Type") != "application/json"
            ):
                return self.send_error(403)
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 16384:
                    return self.send_error(400)
                data = strict_loads(self.rfile.read(length))
                if self.path == "/home-check":
                    with geometry_lock:
                        _, _, q = reference(model)
                        if data["q_deg"] != q:
                            raise ValueError("home_changed")
                        goal = workspace.checker.check(data["spec"], [q], BARE)
                    result = dict(ok=True, actuation=False, goal=goal)
                else:
                    result = workspace.save(data)
            except (
                ValueError,
                TypeError,
                KeyError,
                OverflowError,
                RecursionError,
                OSError,
            ) as exc:
                result = dict(ok=False, actuation=False, error=str(exc)[:80])
            self.reply(result)

    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        server.serve_forever()


if __name__ == "__main__":
    serve()
