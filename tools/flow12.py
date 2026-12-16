# SPDX-License-Identifier: GPL-3.0-or-later
"""Draw the two documented paths through the six-tilt host model."""
import argparse
import html
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "docs" / "v012"
INK, TEAL, BLUE, MUTED, GRID = "#102d46", "#006959", "#165a90", "#435e72", "#becfd9"


def draw(zh):
    def pick(cn, en):
        return cn if zh else en

    title = pick("从传感器到飞行响应", "From sensor data to aircraft response")
    desc = pick("每 5 毫秒推进一帧。三路估计和控制经两种表决路径之一驱动六自由度仿真。",
                "Three estimates and control laws. Either voting path advances the same six-axis simulation.")
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="1290" viewBox="0 0 1200 1290" '
           'role="img" aria-labelledby="title desc">', f'<title id="title">{title}</title><desc id="desc">{desc}</desc>',
           '<defs><marker id="arr" markerUnits="userSpaceOnUse" viewBox="0 0 10 10" refX="9" refY="5" '
           'markerWidth="12" markerHeight="12" orient="auto-start-reverse">'
           '<path d="M0 0 L10 5 L0 10Z" fill="#527689"/></marker></defs>',
           '<g font-family="Segoe UI,Arial,Microsoft YaHei,Noto Sans CJK SC,sans-serif">']

    def box(x, y, w, h, fill, stroke="none", r=12):
        svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" '
                   f'stroke="{stroke}" stroke-width="1.6"/>')

    def text(x, y, value, size=22, color=INK, bold=False, anchor="middle"):
        weight = 700 if bold else 400
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
                   f'text-anchor="{anchor}" fill="{color}">{html.escape(value)}</text>')

    def line(d, arrow=True, dashed=False):
        dash = ' stroke-dasharray="8 6"' if dashed else ""
        tip = ' marker-end="url(#arr)"' if arrow else ""
        svg.append(f'<path d="{d}" stroke="#527689" fill="none" stroke-width="2.7" '
                   f'stroke-linejoin="round"{dash}{tip}/>')

    def label(y, step, cn, en):
        text(42, y, step, 21, TEAL, True, "start")
        text(88, y, pick(cn, en), 22, INK, True, "start")

    box(0, 0, 1200, 1290, "#f4f8fb", r=0)
    box(0, 0, 1200, 118, "#0b2941", r=0)
    for x in (45, 62, 79):
        svg.append(f'<path d="M{x} 75 l16 -33" stroke="#61dcc2" stroke-width="9"/>')
    text(120, 54, title, 34, "#ffffff", True, "start")
    text(121, 89, "OpenTriplexFCS    /    " + pick("六倾转推进器 · 软件在环", "Six-tilt aircraft · Software in the loop"),
         21, "#cce1eb", False, "start")
    text(1156, 54, "200 Hz", 34, "#6de4c5", True, "end")
    text(1156, 89, pick("每帧 5 ms 仿真时间", "5 ms of simulated time per frame"), 20, "#cce1eb", False, "end")
    label(159, "01", "三套虚拟传感器，每套按以下频率采集", "Three virtual sensor suites, each sampled as follows")
    sources = [("惯性测量", "Inertial", "ICM-42688-P", "SPI  ·  200 Hz"),
               ("气压高度", "Barometer", "BMP280", "I²C  ·  50 Hz"),
               ("空速差压", "Differential", "MS4525DO", "I²C  ·  50 Hz"),
               ("三轴磁场", "Magnetic", "LIS3MDL", "I²C  ·  40 Hz"),
               ("卫星导航", "GNSS", "UBX-NAV-PVT", "UART  ·  10 Hz")]
    for n, (cn, en, device, rate) in enumerate(sources):
        x = 42 + n * 216
        box(x, 181, 204, 111, "#fff", GRID)
        text(x+102, 213, pick(cn, en), 23, INK, True)
        text(x+102, 244, device, 20, MUTED)
        text(x+102, 273, rate, 20, TEAL, True)
        line(f"M{x+102} 292 V312", False)
    line("M144 312 H1008", False)
    for i, x in enumerate((216, 576, 936)):
        line(f"M{x} 312 V338")
        box(x-174, 340, 348, 96, "#e1f4ef", "#85c9ba")
        text(x, 376, f"P{i+1}   /   " + pick("校验与时间对齐", "Check and align"), 23, TEAL, True)
        text(x, 410, pick("15 状态误差卡尔曼滤波", "15-state error-state EKF"), 21)
        line(f"M{x} 436 V469")
    box(42, 471, 1068, 94, "#fff", GRID)
    text(576, 506, pick("02   /   交叉检查与模式选择", "02   /   Cross-checks and mode selection"), 25, INK, True)
    text(576, 540, pick("高度与空速参照 · 机翼承载 · 推力、倾角、舵位与电源反馈 · 任务目标",
                         "Height and airspeed references, wing support, actuator and supply feedback, mission targets"), 20, MUTED)
    for i, x in enumerate((216, 576, 936)):
        line(f"M{x} 565 V595")
        box(x-174, 597, 348, 114, "#e8f2fd", "#9dbfdc")
        text(x, 631, f"P{i+1}   /   " + pick("控制律", "Flight control law"), 23, BLUE, True)
        text(x, 664, pick("航迹、速度、姿态与倾转", "Path, speed, attitude, tilt"), 21)
        text(x, 693, pick("受限分配与指令复核", "Allocate and recheck"), 21)
        line(f"M{x} 711 V730", False)
    line("M216 730 H936", False)
    line("M576 730 V750")
    box(42, 752, 1068, 58, INK)
    text(576, 789, pick("03   /   隔离异常通道，按程序选择一条表决路径",
                         "03   /   Quarantine suspect lanes, then use one voting path"), 23, "#fff", True)
    for x in (264, 807):
        line(f"M{x} 810 V841")
        line(f"M{x} 985 V1015")
    box(42, 843, 444, 142, "#fff", GRID)
    text(264, 881, "triplex_tilt", 26, BLUE, True)
    text(264, 921, pick("进程内比较候选指令", "Compare offers in process"), 22)
    text(264, 956, pick("直接选取相容指令", "Select a compatible command"), 21, MUTED)
    box(504, 843, 606, 142, "#fff", GRID)
    text(807, 881, "triplex_bench", 26, BLUE, True)
    text(807, 918, pick("时窗许可 → A / B 双链路 → 10 个接收端", "Time gates → paths A / B → 10 receivers"), 22)
    text(807, 954, pick("逐端表决，核对各端结果与原始候选指令", "Vote locally, compare results and original offers"), 21, MUTED)
    box(42, 1017, 1068, 79, "#fff", GRID)
    text(576, 1050, pick("04   /   功率与执行机构检查", "04   /   Power and actuator checks"), 23, INK, True)
    text(576, 1079, pick("6 路推力 + 6 路倾转角 + 4 路舵偏角", "6 thrusts + 6 tilt angles + 4 control surface deflections"), 21, MUTED)
    line("M576 1096 V1121")
    box(42, 1123, 1068, 89, "#e1f4ef", "#85c9ba")
    text(576, 1158, pick("05   /   六自由度模型积分与包线检查", "05   /   Integrate six degrees of freedom and check limits"),
         24, TEAL, True)
    text(576, 1190, pick("整帧通过后提交新状态，生成下一帧观测", "Commit the state only after a complete frame succeeds"), 21)
    line("M1110 1168 H1154 V151 H854", True, True)
    box(1127, 550, 55, 132, "#f4f8fb")
    if zh:
        for i, character in enumerate("下一帧"):
            text(1154, 594 + i * 29, character, 22, TEAL, True)
    else:
        svg.append('<g transform="translate(1161 616) rotate(-90)">')
        text(0, 0, "Next frame", 21, TEAL, True)
        svg.append("</g>")
    text(576, 1260, pick("仅驱动主机内的飞机模型。拒绝提交会停止仿真，实机故障处置仍待验证。",
                         "Host simulation only. A rejected frame stops this run. In-flight recovery remains unverified."),
         20, "#773e13", True)
    svg.append("</g></svg>")
    return "\n".join(svg) + "\n"


def spi(zh):
    """Render five discrete samples from the published replay, without interpolation."""
    page = (ROOT / "Replay.html").read_text(encoding="utf8")
    raw = page.split('<script id="records" type="application/json">', 1)[1].split("</script>", 1)[0]
    data = json.loads(raw)
    samples = {r[0]: dict(zip(data["keys"], r, strict=True)) for r in data["frames"]["spi"]}
    title = "一次 SPI 读取失败后，哪些通道还在投票？" if zh else "Which lanes vote after a missed SPI read?"
    desc = ("第 200 帧 P2 退出，连续 20 帧复核后于第 220 帧重入。" if zh else
            "P2 withdraws at frame 200 and rejoins at 220 after 20 matching frames.")
    out = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 310" width="1200" height="310" '
           'role="img" aria-labelledby="title desc">', f'<title id="title">{title}</title><desc id="desc">{desc}</desc>',
           '<rect width="1200" height="310" rx="14" fill="#f0f6f9"/>',
           '<g font-family="Segoe UI,Arial,Microsoft YaHei,Noto Sans CJK SC,sans-serif">']

    def label(x, y, name, size, color=INK, align="middle", weight=600):
        out.append(f'<text x="{x}" y="{y}" text-anchor="{align}" font-size="{size}" font-weight="{weight}" '
                   f'fill="{color}">{html.escape(name)}</text>')

    label(32, 45, title, 28, align="start", weight=700)
    label(1166, 44, "SIL    /    spi    /    200 Hz", 21, TEAL, "end")
    label(73, 94, "帧号" if zh else "Frame", 21, MUTED)
    for i in range(3):
        y = 128 + 47*i
        label(73, y+8, f"P{i+1}", 23)
        out.append(f'<path d="M132 {y}H1156" stroke="#cfdee6" stroke-width="2"/>')
    labels = (["三路正常", "读取失败", "恢复观测", "复核中", "恢复投票"] if zh else
              ["All voting", "Read fails", "Data returns", "Checking", "Rejoins"])
    for j, frame in enumerate((199, 200, 201, 219, 220)):
        row = samples[frame]
        x = (200, 402, 604, 882, 1084)[j]
        label(x, 95, str(frame), 23, BLUE, weight=700)
        label(x, 279, labels[j], 22, "#893b1d" if j == 1 else MUTED)
        for i in range(3):
            bit = 1 << i
            y = 128 + 47*i
            active = row["vote_mask"] & bit
            error = row["imu_io"] & bit
            fill = TEAL if active else "#b04022" if error else "#fff"
            color = fill if active or error else "#a66917"
            out.append(f'<circle cx="{x}" cy="{y}" r="15" fill="{fill}" stroke="{color}" stroke-width="3"/>')
            path = ("M-8 0l5 5 10-11" if active else "M-6 -6l12 12m0-12l-12 12" if error else "M-6 0h12")
            mark = "#fff" if error or active else color
            out.append(f'<path transform="translate({x} {y})" d="{path}" fill="none" '
                       f'stroke="{mark}" stroke-width="3.5" stroke-linecap="round" stroke-linejoin="round"/>')
    label(742, 92, "···", 29, MUTED)
    out.append('</g></svg>')
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    options = parser.parse_args()
    for name, render in (("Flow", draw), ("SPI", spi)):
        for zh in (False, True):
            dst = ROOT / (name + (".zh-CN.svg" if zh else ".svg"))
            raw = render(zh).encode("utf-8")
            if options.write:
                dst.parent.mkdir(parents=True, exist_ok=True)
                dst.write_bytes(raw)
            if dst.read_bytes() != raw:
                raise SystemExit(f"Different diagram: {dst.name}")
            print("OK", dst.name)
