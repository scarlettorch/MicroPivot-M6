"""Rebuild the offline M6 handbook and shareable archive with Python-Markdown."""

from pathlib import Path
import html
import json
import re
import zipfile

import markdown

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "protocol"
desk = (ROOT / "MCUMain/docs/desk-protocol-bridge.md").read_text(encoding="utf-8")
(SRC / "05-desk-usb.md").write_text(
    desk.replace("](../../protocol/", "]("), encoding="utf-8"
)
FILES = ["README.md", *sorted(p.name for p in SRC.glob("[0-9][0-9]-*.md"))]
NAMES = ["联调总览", "历史 USB v9", "HTTP 与仿真", "USB 帧格式", "控制协议 v1", "桌面 USB 联调指南"]
LABELS = ["r25 · H723 桌面版", "旧版镜像", "本地与虚拟端", "mcu_comm v2", "通用定义与草案", "当前桌面构建"]
assert len(FILES) == len(NAMES)
ANCHOR = {name: f"#doc{i}" for i, name in enumerate(FILES)}
ANCHOR["index.html"] = "#doc0"


def link(m):
    dest = html.unescape(m.group(1))
    if dest in ANCHOR:
        return 'href="' + ANCHOR[dest] + '"'
    path = SRC / dest
    if not path.is_file():
        raise ValueError("Missing local file " + dest)
    return m.group(0)


def code(m):
    raw = m.group(0)
    if 'class="language-json"' in raw:
        obj = json.loads(html.unescape(m.group(1)))
        pretty = json.dumps(obj, ensure_ascii=False, indent=2)
        pretty = re.sub(
            r"\[\s+([\d.,\s-]+)\s+\]",
            lambda a: "[" + " ".join(a[1].split()) + "]",
            pretty,
        )
        return (
            '<pre><code class="language-json">' + html.escape(pretty) + "</code></pre>"
        )
    return raw


content = []
nav = []
for i, source in enumerate(FILES):
    md = (SRC / source).read_text(encoding="utf-8")
    md = re.sub(r"^# .*?\n", "", md, count=1)
    md = re.sub(r"^\[协议目录\]\(README.md\) · ", "", md, count=1, flags=re.M)
    md = re.sub(r"^\[离线单页手册\].*?\*\*联调包.*?\n", "", md, count=1, flags=re.M)
    rendered = markdown.markdown(md, extensions=["tables", "fenced_code", "sane_lists"])
    rendered = re.sub(r'href="(.*?)"', link, rendered)
    rendered = re.sub(
        r'<pre><code(?: class=".*?")?>(.*?)</code></pre>', code, rendered, flags=re.S
    )
    rendered = rendered.replace("<table>", '<div class="scroll"><table>').replace(
        "</table>", "</table></div>"
    )
    titles = []

    def section(m):
        n = len(titles)
        label = m.group(1)
        key = f"s{i}-{n}"
        titles.append(f'<a href="#{key}">{label}</a>')
        return f'<h2 id="{key}">{label}</h2>'

    rendered = re.sub(r"<h2>(.*?)</h2>", section, rendered)
    tag = LABELS[i]
    theme = "draft" if i in (1, 2, 4) else "current"
    nav.append(
        f'<div><a class="navhead" href="#doc{i}"><span>0{i}</span>{NAMES[i]}</a><div class="sub">{"".join(titles)}</div></div>'
    )
    content.append(
        f'<article id="doc{i}" class="{theme}"><div class="label">{tag}</div><h1>{NAMES[i]}</h1>{rendered}</article>'
    )

page = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>MicroPivot-M6 · 上下位机联调协议</title>
<style>
*{box-sizing:border-box}html{scroll-padding-top:85px}body{margin:0;background:#f4f7f9;color:#1b3446;font:15px/1.8 system-ui,"Microsoft YaHei",sans-serif}
header{position:sticky;top:0;z-index:3;background:#102c3c;color:white;border-bottom:3px solid #20ada1}
header div,.layout{max-width:1370px;margin:auto;display:flex;align-items:center;gap:20px;padding:0 26px}
header div{min-height:67px}strong{color:#102f44}header b{font-size:20px;letter-spacing:.2px}header b span{color:#60dfcb}header small{margin-left:auto;color:#c4d8e0}
button{border:1px solid #ffffff60;background:transparent;color:inherit;cursor:pointer;padding:5px 12px;border-radius:6px;font:inherit;font-size:13px}
button:hover{background:#ffffff18}.layout{display:grid;align-items:start;grid-template-columns:223px minmax(0,1fr);gap:24px}
aside{position:sticky;top:80px;max-height:calc(100vh - 100px);overflow:auto;padding:10px 0 22px}
aside div{margin:0}aside .navhead{padding:7px 6px;display:block;font-weight:700;font-size:15px;color:#15374b}
aside span{font:600 13px ui-monospace,monospace;color:#06847d;margin-right:10px}
aside .sub a{display:block;font-size:13px;color:#557081;padding:3px 8px 3px 17px;margin-left:12px;border-left:1px solid #cbd8df}
aside a:hover,aside .sub a:hover,aside .chosen{background:#dcefe9;color:#04675f}
a{color:#006f85;text-underline-offset:3px}aside a{text-decoration:none}
main{min-width:0}article{background:white;border:1px solid #dae4ea;padding:28px clamp(16px,3vw,40px) 33px;border-radius:14px;margin:21px 0;overflow-wrap:anywhere}
.label{display:inline-block;font-weight:650;font-size:13px;color:#04685c;background:#dbf4ed;padding:2px 10px;border-radius:5px}
.draft .label{color:#8a4803;background:#ffebce}.draft{border-top:3px solid #da923a}
h1{font-size:27px;line-height:1.35;margin:9px 0 19px;letter-spacing:.2px}h2{font-size:21px;margin:32px 0 12px;padding-top:19px;border-top:1px solid #dfe8ec;line-height:1.45}h3{font-size:17px;margin:25px 0 8px}
p{margin:11px 0}li+li{margin-top:5px}li{padding-left:4px}ol,ul{padding-left:23px}
code{font: .93em/1.55 "SFMono-Regular",Consolas,"DejaVu Sans Mono",monospace;color:#11536a;background:#eef4f7;border-radius:4px;padding:2px 4px}
.scroll{overflow:auto;margin:13px 0 19px;border:1px solid #dce6ed;border-radius:8px}
table{border-collapse:collapse;width:100%;font-size:14px;line-height:1.65;min-width:525px}
th,td{text-align:left;vertical-align:top;padding:9px 12px;border-bottom:1px solid #e2e9ed}
th{font-weight:650;color:#224a5c;background:#e9f1f5;white-space:nowrap}td:first-child{min-width:100px}tr:last-child td{border:0}tr:nth-child(even){background:#f9fbfc}tr:hover{background:#f1f7fa}
pre{background:#152f40;color:#e5f6f5;border-radius:9px;padding:14px 18px;position:relative;white-space:pre-wrap;overflow-wrap:anywhere;overflow:auto;max-width:100%}
pre code{background:transparent;color:inherit;font-size:13px;line-height:1.65;padding:0}pre button{float:right;font-size:12px;padding:2px 8px;margin:0 0 5px 10px;color:#c4efe7}
footer{color:#637784;margin-bottom:40px;font-size:13px}
@media(max-width:870px){header div,.layout{padding:0 12px;gap:10px}header small,.sub,header button{display:none}header b{font-size:17px}header div{min-height:55px}
.layout{display:block}aside{position:static;max-height:none;padding:9px 0 0;display:flex;gap:4px;flex-wrap:wrap}aside .navhead{font-size:13px}article{padding:17px 14px;margin:13px 0}h1{font-size:23px}h2{font-size:19px}}
@media print{header,aside,button,footer{display:none}body,.layout,main{background:white;display:block;font-size:10pt;padding:0}article{break-before:page;border:0!important;margin:0;padding:0}
article:first-child{break-before:auto}article:first-child h1::before{content:"MicroPivot-M6 · 上下位机联调协议 / "}tr,pre{break-inside:avoid}h1,h2,h3{break-after:avoid}
table{min-width:0;font-size:9pt}td,th{padding:5px}pre,code{background:#eef2f3;color:#123;white-space:pre-wrap}pre code{font-size:9pt}.scroll{overflow:visible}}
</style></head><body>
<header><div><b>MicroPivot <span>M6</span></b> 上下位机联调协议 <small>2026-12-27　/　第 18 版　·　离线手册</small><button onclick="print()">打印 / PDF</button></div></header>
<div class="layout"><aside>!NAV!</aside><main>!MAIN!<footer>MicroPivot-M6　·　上位机与下位机协作调试　·　2026-12-27</footer></main></div>
<script>
for(const pre of document.querySelectorAll("pre")){
 const s=pre.querySelector("code").textContent.trimEnd();
 if(s.includes("→")||s.includes("←"))continue;
 const b=document.createElement("button");b.textContent="复制";
 b.onclick=async()=>{try{await navigator.clipboard.writeText(s);b.textContent="已复制"}
 catch{const r=document.createRange();r.selectNodeContents(pre.querySelector("code"));let selection=getSelection();selection.removeAllRanges();selection.addRange(r);b.textContent="已选中"}
 setTimeout(()=>b.textContent="复制",1500)};
 pre.prepend(b);
}
const heads=Array.from(document.querySelectorAll("article")),links=document.querySelectorAll(".navhead");
function update(){let i=0;heads.forEach((h,k)=>{if(h.getBoundingClientRect().top<=115)i=k});
links.forEach((a,k)=>a.classList.toggle("chosen",k===i))}
addEventListener("scroll",update,{passive:true});update();
</script></body></html>"""
(SRC / "index.html").write_text(
    page.replace("!NAV!", "".join(nav)).replace("!MAIN!", "".join(content)),
    encoding="utf-8",
)
bundle = ROOT / "MicroPivot-M6-protocol-20261229-r25.zip"
with zipfile.ZipFile(bundle, "w", compression=zipfile.ZIP_DEFLATED) as z:
    for filename in [
        *FILES,
        "index.html",
        "control-v1.schema.json",
        "desk-v1.schema.json",
        "tool-catalog.json",
        *sorted(
            str(f.relative_to(SRC))
            for f in (SRC / "examples").glob("*")
            if f.suffix in (".json", ".py")
        ),
    ]:
        z.write(SRC / filename, "protocol/" + filename)
print(bundle.name)
