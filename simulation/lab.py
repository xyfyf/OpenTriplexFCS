# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the local simulation, verify its records and create a bilingual offline review."""
import argparse
import csv
from html import escape
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
from simulation import records
from simulation.viewer import build as viewer
from simulation.viewer import contrast
from simulation.viewer import timing

# Only these project scenarios have curated navigation and reading prompts.
# Additional user cases continue to run in distributed/run.py independently.
SECTIONS = (
    (("局部选源", "Local decisions"),
     ("观察第 200 帧。选源不同会改变实际指令吗？",
      "Inspect frame 200. Did the change of source affect the delivered command?"),
     (("station-split", "推进站选源分歧", "Divergent propulsion station"),
      ("isolated-view", "舵面端选源分歧", "Divergent surface receiver"))),
    (("低空失站", "Loss during climb"),
     ("先看推力边界与分配残差，再看末帧的下沉速度。",
      "Compare thrust bounds, allocation residuals and final down speed."),
     (("loss-during-climb", "第 5 秒失站", "Station lost at 5 s"),
      ("loss-feedforward", "失站与爬升前馈", "Loss with climb feedforward"),
      ("loss-latched", "3.5 ms 锁存后失站", "Loss with a 3.5 ms latch"),
      ("loss-latched-feedforward", "3.5 ms 锁存与前馈", "3.5 ms latch with feedforward"))),
    (("报文截止与恢复", "Cutoff and recovery"),
     ("看第 200–203 帧。4 号站恢复投票时，导航还可信吗？",
      "Watch frames 200–203. Can you trust the navigation when station 4 votes again?"),
     (("latch-edge", "恰好赶上截止时间", "Arrival at the cutoff"),
      ("latch-miss", "晚到 1 µs", "One microsecond late"),
      ("latch-recover", "再复核两帧", "Two clean frames"),
      ("latch-reboot", "重启打断复核", "Restart interrupts recovery"),
      ("latch-common", "共同偏差仍能通过", "Undetected shared bias"))),
    (("导航与共因", "Navigation and common causes"),
     ("比较单路偏差、三路一致偏差和参考丢失后的高度。",
      "Compare height under a single bias, shared bias and loss of the reference."),
     (("single-bias", "单路高度偏差", "One biased lane"),
      ("common-bias", "三路共同偏差", "All lanes biased"),
      ("common-bias-reference", "启用高度参考", "Height reference enabled"),
      ("common-bias-tracker-lost", "高度参考先丢失", "Height reference lost first"))),
    (("辅助参考漂移", "Drift in the reference sensors"),
     ("辅助位置和垂速一起出错时，哪一帧错用了参考？",
      "If both auxiliary measurements drift together, when does a lane select the wrong reference?"),
     (("clean-inertial", "无故障对照", "Undisturbed control"),
      ("reference-drift", "原位置检查", "Position check alone"),
      ("reference-guarded", "增加垂速比较", "With rate comparison"),
      ("reference-inertial", "增加惯性核对", "With inertial checks"))),
    (("主估计漂移", "Drift in the primary estimate"),
     ("第 219 帧检查替代来源。再看第 320 帧 P2 失去惯导样本会怎样。",
      "Inspect the substitution at frame 219, then a missed P2 inertial sample at frame 320."),
     (("primary-drift", "原位置检查", "Position check alone"),
      ("primary-guarded", "仅按速差撤销参考", "Reference veto on rate disagreement"),
      ("primary-inertial", "同时替代位置和垂速", "Substitute both position and rate"),
      ("abrupt-then-gap-inertial", "切换后丢一次惯导样本", "Miss an IMU sample after switching"))),
    (("相关误差与漏检", "Correlated errors and missed detection"),
     ("比较两个时间窗的报警帧和末端高度。慢速偏差仍可能通过检查。",
      "Compare alerts and final height across two time windows. Slow drift may escape detection."),
     (("shared-inertial", "主辅同时突变", "Simultaneous primary and reference step"),
      ("gradual-inertial", "同步渐变 · 100 ms", "Gradual drift · 100 ms"),
      ("gradual-dual", "同步渐变 · 100 ms 和 1 s", "Gradual drift · 100 ms and 1 s"),
      ("slow-inertial", "低速漂移漏检", "Undetected slow drift"))),
    (("前后两次故障", "Successive faults"),
     ("第 289 帧旧许可是否还在？对比第 629 帧和 15 秒时的高度。",
      "Is the original permission still active at frame 289? Check frame 629 and height at 15 seconds."),
     (("stepped-reference", "辅助参考分段漂移", "Stepped drift in the reference"),
      ("successive-faults", "主故障恢复后辅助源漂移", "Reference drift after a primary fault"))),
    (("缺票后的恢复", "Recovery after a missed quorum"),
     ("检查 4 号站保持了几帧，比较重启和共同偏差的影响。",
      "Inspect holds at station 4. Compare a reboot with a shared bias."),
     (("gap-strict", "严格隔离", "Strict isolation"),
      ("gap-revalidate", "单帧缺票后复核", "One-frame revalidation"),
      ("gap-reboot", "重启阻止重入", "Reboot blocks re-entry"),
      ("gap-small-common-error", "复核漏过共同偏差", "Shared bias escapes revalidation"))),
    (("时间与重启", "Timing and restarts"),
     ("传输中的旧副本、时钟偏差和任务迟到影响不同的接收端。",
      "Trace the effects of old packets, clock errors and late tasks."),
     (("sender-drift", "发端时钟漂移", "Sender clock drift"),
      ("receiver-drift", "收端时钟漂移", "Receiver clock drift"),
      ("in-flight-copy", "跨重启的旧副本", "Old copy in transit"),
      ("late-task", "任务超时锁存", "Latched deadline miss"),
      ("pause-reboot", "暂停后冷启动", "Cold start after a pause"))),
    (("完整倾转任务", "Full conversion"),
     ("同一条 138 秒航线。对比前馈对爬升、倾转和下降的影响。",
      "Follow the same 138 s route. Compare climb, conversion and descent."),
     (("conversion", "标称任务", "Nominal mission"),
      ("conversion-feedforward", "启用爬升前馈", "Climb feedforward enabled"),
      ("conversion-monitor", "双窗监视无故障对照", "Nominal mission with both windows"),
      ("conversion-latched", "3.5 ms 锁存", "3.5 ms latch"))),
)


def selection(full):
    return SECTIONS if full else SECTIONS[:-1]


def catalog(entries, full, language):
    """Keep all dynamic text in the index numeric or drawn from fixed public labels."""
    en = language == "en"
    def tr(zh, english):
        return english if en else zh

    blocks = []
    for number, (title, prompt, cases) in enumerate(selection(full), 1):
        links = []
        for name, zh, english in cases:
            status, count = entries[name]
            viewer.require(status in viewer.TERMINALS and type(count) is int and 1 <= count <= 27600)
            links.append(f'<a class="case" href="{name}.html#{language}">'
                         f'<span>{escape(tr(zh, english))}<small>{name}</small></span>'
                         f'<span class="number">{count:,}<small class="{status}">{status}</small></span>'
                         '<span class="go" aria-hidden="true">→</span></a>')
        blocks.append(f'<article><h2><b>{number:02}</b>{escape(tr(*title))}</h2>'
                      f'<p>{escape(tr(*prompt))}</p>{"".join(links)}</article>')
    names = {item[0] for _, _, cases in selection(full) for item in cases}
    viewer.require(set(entries) == names)
    totals = sum(count for _, count in entries.values())
    title = tr("三余度飞控仿真实验室", "Triplex flight control lab")
    label = tr("离线回放", "Offline replay")
    info = tr("三条通道在独立进程里计算，十个接收端各自投票。选择场景查看逐帧指令和机体响应。",
              "Three lanes compute in separate processes. Ten receivers vote locally. "
              "Choose an experiment to inspect decisions and aircraft response frame by frame.")
    caution = tr("仅限仿真研究。GROUND 表示模型参考点达到假设平面。HORIZON 表示时域结束。两者都不能证明安全着陆。",
                 "Simulation research only. GROUND marks the assumed plane. HORIZON marks the end "
                 "of a run. Neither outcome establishes a safe landing.")
    language_link = tr('<a href="english.html" lang="en">English</a>',
                       '<a href="index.html" lang="zh-CN">简体中文</a>')
    comparison = tr("同步对照两条轨迹", "Compare two runs in sync")
    comparison_text = tr("九组高度与垂速实验。查看报警前后飞机实际高度有没有改变。",
                         "Nine navigation comparisons. Check whether height changes after an alert.")
    timing_title = tr("报文晚到 1 微秒", "One microsecond late")
    timing_text = tr("跟踪 4 号站的投票与推力，比较锁存时刻对失站后下沉的影响。",
                     "Follow station 4 votes and thrust. See how latch timing changes a descent after station loss.")
    units = tr(("个场景", "帧", "每帧"), ("cases", "frames", "per frame"))
    css = (HERE / "viewer" / "catalog.css").read_text(encoding="utf-8")
    return f"""<!doctype html>
<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<html lang="{language}"><head><meta charset="utf-8">
<meta name="opentriplex-output" content="local-lab">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="referrer" content="no-referrer">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; base-uri 'none'; form-action 'none'; style-src 'sha256-{viewer.digest(css)}'">
<title>{title} · OpenTriplexFCS</title><style>{css}</style></head>
<body><header><div><strong><svg viewBox="0 0 34 30" aria-hidden="true"><path d="M2 25 16 3l15 22M9 25l7-11 8 11M2 25h29"/></svg>OpenTriplexFCS</strong>
<span>{label}</span>{language_link}</div></header>
<main><section><div><h1>{title}</h1><p>{info}</p></div>
<aside><div><strong>{len(names)}</strong>{units[0]}</div><div><strong>{totals:,}</strong>{units[1]}</div>
<div><strong>5 ms</strong>{units[2]}</div></aside></section><p class="note">{caution}</p>
<div class="shortcuts"><a class="compare" href="timing.html#{language}"><strong>{timing_title} →</strong>
<span>{timing_text}</span></a>
<a class="compare" href="compare.html#{language}"><strong>{comparison} →</strong>
<span>{comparison_text}</span></a></div>
<div class="grid">{''.join(blocks)}</div></main></body></html>
"""


def write_pages(run, output, full):
    output.mkdir(exist_ok=False)
    entries = {}
    comparisons = {}
    clocks = {}
    for _, _, cases in selection(full):
        for name, _, _ in cases:
            folder = run / name
            kind = "missions" if name.startswith("conversion") else "cases"
            raw = viewer.read(folder, "scenario.json", 131072)
            viewer.require(raw == (HERE / "distributed" / kind / (name + ".json")).read_bytes())
            data = viewer.extract(folder)
            viewer.require(data[0] == viewer.PUBLIC.index(name))
            if name in contrast.CASES:
                comparisons[name] = contrast.project(name, data)
            if name in timing.CASES:
                clocks[name] = timing.project(folder, name, data)
            with (output / (name + ".html")).open("xb") as page:
                page.write(viewer.render(data, "zh-CN").encode("utf-8"))
            entries[name] = viewer.TERMINALS[data[1]], len(data[2])
    with (output / "compare.html").open("xb") as page:
        page.write(contrast.render(comparisons).encode("utf-8"))
    with (output / "timing.html").open("xb") as page:
        page.write(timing.render(clocks).encode("utf-8"))
    for language, filename in (("en", "english.html"), ("zh-CN", "index.html")):
        with (output / filename).open("xb") as page:
            page.write(catalog(entries, full, language).encode("utf-8"))


def command(*args):
    subprocess.run(args, stdin=subprocess.DEVNULL, check=True, cwd=ROOT)


def lab(output, build=None, zig=None, full=False, existing=None):
    output = output.resolve()
    if output.is_relative_to(ROOT) or output.exists():
        raise ValueError("use a new output directory outside the repository")
    if existing and not build:
        raise ValueError("replay requires --build and a separate destination")
    names = tuple(name for _, _, cases in selection(full) for name, _, _ in cases)
    if existing:
        # Inspect the original path before resolve() could hide links.
        before = records.validate_run(existing, names)
        if output.is_relative_to(existing.resolve()):
            raise ValueError("keep reports outside the input directory")
    configure = build is None
    if not configure:
        build = build.resolve()
        if not build.is_dir():
            raise ValueError("build directory missing")
    else:
        if not shutil.which("cmake") or not shutil.which("ninja"):
            raise ValueError("CMake and Ninja required")
        config = []
        if zig:
            path = shutil.which(zig)
            if not path:
                raise ValueError("Zig executable missing")
            config = [f"-DOPENTRIPLEX_ZIG:FILEPATH={Path(path).resolve()}"]
        build = output / "build"
    output.mkdir(parents=True)
    if configure:
        command("cmake", "-S", ROOT, "-B", build, "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release",
                "-DOPENTRIPLEX_NAV=15", "-DOPENTRIPLEX_RATE_PID=OFF", *config)
        command("cmake", "--build", build, "--target", "triplex_node", "--parallel", "4")
    run = existing.resolve() if existing else output / "records"
    python = [sys.executable, "-B"]
    runner = [*python, HERE / "distributed" / "run.py", "--build", build]
    options = ["--full"] if full else []
    if not existing:
        command(*runner, "--out", run, *options)
        before = records.validate_run(run, names)
    command(*runner, "--verify", run, *options)
    if not existing:
        # Only execute an engine already selected for a new simulation.
        # Opening an existing run stays independent of executable code in it.
        command(*python, HERE / "distributed" / "replay_lanes.py",
                "--build", build, "--run", run, *options)
    command(*python, ROOT / "assurance" / "simulation" / "distributed.py", "--run", run, *options)
    command(*python, HERE / "reference" / "effects.py", "--review", run)
    # A failed check or a changed file must not leave an apparently
    # complete review. This detects ordinary concurrent changes only.
    viewer.require(before == records.validate_run(run, names))
    pending = output / "pending-review"
    write_pages(run, pending, full)
    viewer.require(before == records.validate_run(run, names))
    pending.rename(output / "review")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="fresh directory outside the repository")
    build = parser.add_mutually_exclusive_group()
    build.add_argument("--build", type=Path, help="reuse a CMake build containing triplex_node")
    build.add_argument("--zig", help="Zig executable for a fresh CMake build")
    parser.add_argument("--from-run", type=Path, help="verify existing data with --build and rebuild reports")
    parser.add_argument("--full", action="store_true", help="include all complete conversions")
    args = parser.parse_args()
    try:
        lab(args.out, args.build, args.zig, args.full, args.from_run)
    except (OSError, ValueError, TypeError, KeyError, IndexError, OverflowError, RecursionError,
            csv.Error, subprocess.SubprocessError) as exc:
        print("Lab incomplete. Check dependencies, inputs and destination.", type(exc).__name__,
              file=sys.stderr)
        return 1
    print("Open review/index.html or review/english.html under the output directory.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
