"""Paired, stratified acceptance tests. No hardware commands or ROS dependency."""

import argparse
import csv
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from vision_grasp.commission import (
    ARMS,
    CASES,
    FAULTS,
    NORMAL,
    RECOVERABLE,
    run,
    scenario,
)
from vision_grasp.contact import Cell

DEV = (47000, 12)
TEST = (804000, 60)
CELL = None


def trial(task):
    global CELL
    case, seed, arms = task
    if CELL is None:
        cv2.setNumThreads(1)
        CELL = Cell()
    fixture = scenario(seed, case)
    # Rotate order to reduce systematic warmup effects.
    offset = seed % len(arms)
    return [run(fixture, policy, cell=CELL) for policy in arms[offset:] + arms[:offset]]


def stats(rows):
    def quantile(key, p, subset):
        values = [r[key] for r in subset if r[key] is not None]
        return round(float(np.percentile(values, p)), 4) if values else None

    valid = [r for r in rows if r["accepted"]]
    return dict(
        n=len(rows),
        moved=sum(r["moved"] for r in rows),
        accepted=len(valid),
        correct=sum(r["correct"] for r in rows),
        false_accept=sum(r["false_accept"] for r in rows),
        unexpected_contacts=sum(r["forbidden_contacts"] > 0 for r in rows),
        median_simulated_s=quantile("simulation_s", 50, rows),
        median_pick_mm=quantile("pick_error_mm", 50, rows),
        p95_pick_mm=quantile("pick_error_mm", 95, rows),
        p95_accepted_mm=quantile("drop_error_mm", 95, valid),
        p95_moved_mm=quantile("drop_error_mm", 95, rows),
        p95_wall_ms=quantile("wall_ms", 95, rows),
        decisions=dict(Counter(r["status"] for r in rows)),
    )


def summarize(rows, arms):
    groups = {
        "normal": NORMAL,
        "recoverable": RECOVERABLE,
        "faults": FAULTS,
        "feasible": NORMAL + RECOVERABLE,
        **{c: [c] for c in CASES},
    }
    res = {}
    for arm in arms:
        sample = [r for r in rows if r["arm"] == arm]
        res[arm] = {
            key: stats([r for r in sample if r["case"] in names]) for key, names in groups.items()
        }
        print(arm, res[arm]["feasible"], flush=True)
        print("Faults", res[arm]["faults"]["accepted"], "accepted", flush=True)
    if "fixed" in arms and "stabilized" in arms:
        good = {(r["seed"], r["arm"]): r["correct"] for r in rows}
        ids = [r["seed"] for r in rows if r["arm"] == "fixed" and r["case"] not in FAULTS]
        diffs = np.array([int(good[i, "stabilized"]) - int(good[i, "fixed"]) for i in ids])
        rng = np.random.default_rng(905)
        res["paired"] = dict(
            gained=int((diffs > 0).sum()),
            lost=int((diffs < 0).sum()),
            change_pp=round(float(100 * diffs.mean()), 2),
            paired_bootstrap95_pp=np.round(
                100 * np.quantile(rng.choice(diffs, (10000, len(ids))).mean(1), [0.025, 0.975]), 2
            ).tolist(),
        )
    return res


def benchmark(start, n, arms, jobs, output):
    tasks = [
        (case, start + j * len(CASES) + k, arms) for j in range(n) for k, case in enumerate(CASES)
    ]
    t0 = perf_counter()
    rows = []
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for i, group in enumerate(pool.map(trial, tasks, chunksize=3)):
            rows.extend(group)
            if i % 170 == 0:
                print(i, len(tasks), round(perf_counter() - t0, 1), flush=True)
    summary = summarize(rows, arms)
    output.mkdir(exist_ok=True, parents=True)
    (output / "summary.json").write_text(
        json.dumps(
            dict(start=start, repeats=n, workers=jobs, arms=arms, results=summary),
            indent=2,
            sort_keys=True,
        )
        + "\n"
    )
    with (output / "trials.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--test", action="store_true")
    ap.add_argument("--arms", nargs="+", choices=ARMS, default=ARMS)
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    directory = Path("evidence/commission") / ("test" if args.test else "development")
    benchmark(*(TEST if args.test else DEV), args.arms, args.jobs, args.out or directory)
