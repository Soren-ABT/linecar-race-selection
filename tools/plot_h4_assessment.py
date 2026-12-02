"""Draw the H4 held-out finish-time distributions and replay a representative run."""
import csv
import gzip
import io
import json
import math
from pathlib import Path
import statistics
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from compare import ROOT, compile_controller, digest


def recorded(version):
    matches = list((ROOT / "results").glob(version + "-Held-h4-field-pwm1000-*/outcomes.csv"))
    if len(matches) != 1:
        raise ValueError("Expected one held-out H4 cohort")
    with matches[0].open(newline="") as f:
        return list(csv.DictReader(f))


def representative(rows, result):
    passed = [r for r in rows if r["mode"] == "halls_gyro" and r["reason"] == "finish"]
    middle = statistics.median(float(r["s"]) for r in passed)
    car = min(passed, key=lambda r: (abs(float(r["s"]) - middle), int(r["seed"])))
    protocol = json.loads((result / "V009-protocol.json").read_text(encoding="utf-8"))
    for folder, key in (("shared", "controller_sha256"), ("sim", "simulator_sha256")):
        if {p.name: digest(p) for p in (ROOT / folder).glob("*.[ch]")} != protocol[key]:
            raise ValueError("Use the exact V009 release sources for this replay")
    with tempfile.TemporaryDirectory() as scratch:
        tmp = Path(scratch)
        exe = tmp / "race.exe"
        compile_controller(ROOT, exe, 1000)
        trace = tmp / "trace.csv"
        inputs = [str(exe), "--route", "h4", "--environment", "field", "--population", "mixed",
                  "--feedback", "halls_gyro", "--bench-calibration", "--track-mm", "132",
                  "--outline", "sim/data/outlines/three-wheel-example.csv", "--first-seed", car["seed"],
                  "--trials", "1", "--trace", str(trace)]
        output = subprocess.check_output(inputs, cwd=ROOT).decode("ascii")
        summary = next(csv.DictReader(io.StringIO(output)))
        if summary["finished"] != "1" or float(summary["min_finish_s"]) != float(car["s"]):
            raise ValueError("Replay did not reproduce the selected finish")
        content = trace.read_bytes().replace(b"\r\n", b"\n")
    with (result / "V009-h4-example.csv.gz").open("wb") as f:
        with gzip.GzipFile(fileobj=f, mode="wb", filename="", mtime=0) as archive:
            archive.write(content)
    return car, list(csv.DictReader(io.StringIO(content.decode("ascii"))))


def draw():
    result = ROOT / "results"
    data = {version: recorded(version) for version in ("V008", "V009")}
    car, trace = representative(data["V009"], result)
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    plt.rcParams["font.family"] = next((n for n in ("Microsoft YaHei", "Noto Sans CJK SC", "SimHei")
                                        if n in fonts), "sans-serif")
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.1), layout="constrained")
    chart = axes[0, 0]
    angle = [math.pi * i / 120 for i in range(121)]
    for centre, side in ((1, 1), (0, -1)):
        chart.plot([centre + side*.4*math.sin(a) for a in angle], [.4 + .4*math.cos(a) for a in angle],
                   color="#374151", alpha=.32, lw=4.3, zorder=1)
    for ys in ((0, .8), (.8, 0)):
        chart.plot([0, 1], ys, color="#a8adb5", ls="--", lw=.9)
    for lap, color in enumerate(("#1e4488", "#009682", "#cf7620", "#8e529c")):
        values = [r for r in trace if min(int(r["half"]) // 2, 3) == lap]
        chart.plot([float(r["x_m"]) for r in values], [float(r["y_m"]) for r in values],
                   color=color, lw=1.15, alpha=.86, label="第%d圈" % (lap+1))
    for name, x, y in (("A", 0, 0), ("B", 1, 0), ("C", 1, .8), ("D", 0, .8)):
        chart.scatter([x], [y], s=17, color="#202c3c", zorder=5)
        chart.annotate(name, (x, y), xytext=(3, 5), textcoords="offset points", fontsize=9)
    chart.set(aspect="equal", xlim=(-.49, 1.49), ylim=(-.14, .98), xlabel="场地 x（米）", ylabel="场地 y（米）")
    chart.set_title("接近完赛中位数的一辆车  ·  %s 秒" % car["s"], loc="left", fontsize=12)
    chart.legend(loc="lower center", ncol=4, frameon=False, fontsize=8, handlelength=1.3)
    modes = (("halls_gyro", "双霍尔 + MPU6050"), ("halls", "仅双霍尔"), ("gyro_dropout", "MPU6050 在第 6 秒掉线"))
    for axis, (mode, title) in zip((axes[0, 1], axes[1, 0], axes[1, 1]), modes):
        for version, color in (("V008", "#6c7888"), ("V009", "#087e75")):
            rows = [r for r in data[version] if r["mode"] == mode]
            times = sorted(float(r["s"]) for r in rows if r["reason"] == "finish")
            n = len(rows)
            axis.step([24]+times+[48], [0]+[100*(i+1)/n for i in range(len(times))]+[100*len(times)/n],
                      where="post", label="%s   %d/%d 完赛" % (version, len(times), n),
                      color=color, lw=2.2 if version == "V009" else 1.6)
        axis.axvline(35, ls=":", lw=1.3, color="#b65a2d")
        axis.text(35.2, 95, "35 秒", va="top", color="#995027", fontsize=8)
        axis.set(xlim=(24, 48), ylim=(0, 102), xticks=(24, 28, 32, 35, 40, 44, 48),
                 yticks=(0, 25, 50, 75, 100), xlabel="四圈用时（秒）", ylabel="全部起跑中已有效完赛（%）")
        axis.set_title(title, loc="left", fontsize=12)
        axis.grid(axis="y", alpha=.16)
        axis.legend(loc="upper left", frameon=False, fontsize=8)
    for ax in axes.flat:
        ax.spines[["right", "top"]].set_visible(False)
    fig.suptitle("2024 H 题四圈  ·  128 辆独立模拟车，同车配对，PWM 上限 1000‰", fontsize=15)
    fig.savefig(result / "V009-h4-assessment.png", dpi=160, facecolor="white")
    plt.close(fig)
    print("Illustrated car", car["seed"], "finished at", car["s"], "seconds")


if __name__ == "__main__":
    draw()
