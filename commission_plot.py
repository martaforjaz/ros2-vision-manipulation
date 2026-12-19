"""Render the held-out trials and a recorded development transfer, without a GUI."""

import csv
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter

from vision_grasp.commission import ARMS, run, scenario

root = Path(__file__).resolve().parent
evidence = root / "evidence" / "commission"
with (evidence / "test" / "trials.csv").open() as f:
    rows = list(csv.DictReader(f))
summary = json.loads((evidence / "test" / "summary.json").read_text())["results"]
scene = scenario(47190, "outlier")
record = run(scene, record=True)
record.pop("wall_ms")
(evidence / "example.json").write_text(json.dumps(record, indent=2) + "\n")
frames = record["trajectory"]
t, x, y, z, _, _, tool, grip = np.array([r[1:] for r in frames]).T
navy = "#132d46"
teal = "#03786a"
orange = "#b75217"
blue = "#36688f"
gray = "#506279"
plt.rcParams.update(
    {
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "axes.labelcolor": gray,
        "text.color": navy,
        "xtick.color": gray,
        "ytick.color": gray,
    }
)
fig = plt.figure(figsize=(12, 6.1), facecolor="white")
fig.text(0.055, 0.914, "Parcel transfer under camera drift", fontsize=21, weight="bold")
fig.text(
    0.055,
    0.852,
    "MuJoCo simulation   /   540 paired tasks per policy   /   45 g parcel   /   2 mm acceptance tolerance",
    color=gray,
    fontsize=11,
)
a = fig.add_axes([0.075, 0.235, 0.41, 0.47])
b = fig.add_axes([0.686, 0.235, 0.252, 0.47])
fig.text(0.055, 0.766, "Measured height during one transfer", weight="bold", fontsize=13)
fig.text(0.542, 0.766, "Verified placements within tolerance", weight="bold", fontsize=13)
for ax in [a, b]:
    ax.spines[["top", "left", "right", "bottom"]].set_visible(False)
    ax.tick_params(length=0, pad=7)
    ax.set_axisbelow(True)
a.grid(axis="y", color="#e6ebef")
a.plot(t, 1000 * tool, ls="--", lw=1.7, color=blue, label="Gripper centre")
a.plot(t, 1000 * z, lw=2.4, color=teal, label="Parcel centre")
crossing = np.where(abs(y) <= 0.024)[0]
if len(crossing):
    a.fill_between([t[crossing[0]], t[crossing[-1]]], 0, 50, color="#e7b58a")
    a.text(t[crossing[0]] - 0.08, 55, "Divider", ha="center", color=orange)
a.set(
    xlim=(0, t[-1]),
    ylim=(0, 130),
    yticks=[0, 25, 50, 75, 100, 125],
    xlabel="Simulated time (s)",
    ylabel="Height (mm)",
)
a.legend(ncol=2, loc="upper left", frameon=False, fontsize=9, handlelength=2)
a.hlines(5, t[grip == 2].min(), t[grip == 2].max(), color=orange, lw=3)
a.text(2.1, 10, "Two-pad contact", color=orange, ha="center", fontsize=9)
names = ["Fixed calibration", "Recalibration", "+ Frame retry", "+ Wrist control"]
b.set(
    xlim=(0, 1.19), ylim=(-0.65, 3.65), yticks=[3, 2, 1, 0], yticklabels=names, xticks=[0, 0.5, 1.0]
)
b.xaxis.set_major_formatter(PercentFormatter(1))
b.grid(axis="x", color="#e6ebef")
for i, arm in enumerate(ARMS):
    m = summary[arm]["feasible"]
    assert m["n"] == 540
    v = m["correct"] / m["n"]
    b.barh(3 - i, v, height=0.49, color=[gray, blue, blue, teal][i])
    b.text(v + 0.03, 3 - i, f"{m['correct']}", va="center", weight="bold")
b.set_xlabel("Share of the 540 feasible tasks")
fig.text(
    0.055,
    0.079,
    "Left: development case 47190 with one displaced marker. Right: unseen seeds across nine conditions.",
    fontsize=10,
    color=gray,
)
fig.text(
    0.055,
    0.037,
    "The final policy also declined all 480 persistent faults. Its median cycle rose from 3.65 to 4.24 simulated seconds.",
    fontsize=10,
    color=gray,
)
fig.savefig(root / "figures" / "commission.png", dpi=140)
