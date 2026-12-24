"""Compare exposure control and encoder-based motion on matched MuJoCo scenes."""
import argparse
import csv
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import product
from pathlib import Path
from time import perf_counter
from xml.etree import ElementTree as ET

import cv2
import mujoco as mj
import numpy as np

from vision_grasp.commission import CASES, FAULTS, run, scenario
from vision_grasp.contact import MODEL, Cell

OUT = Path("evidence/adaptive")
MASSES = (25, 45, 75, 100)
SHAPES = ((32, 32), (29, 39), (36, 30), (35, 40))
FRICTION = (0.6, 0.95, 1.5)
LIGHT = (0.18, 0.50, 1.0)
POLICIES = ("stabilized", "exposure", "speed", "combined")


def scenes(part):
    if part == "replay":
        return [(943068, "dim_blur", g, SHAPES[0], 1.5, 1.0) for g in MASSES]
    if part == "development":
        rng = np.random.default_rng(91417)
        return [(1200000 + k, CASES[k % len(CASES)], int(rng.choice(MASSES)),
                 SHAPES[rng.integers(len(SHAPES))], float(rng.choice(FRICTION)),
                 float(rng.choice(LIGHT))) for k in range(17 * 16)]
    if part == "reference":
        return [(804000 + i * len(CASES) + j, case, 45, SHAPES[0], 1.5, 1.0)
                for i in range(60) for j, case in enumerate(CASES)]
    if part != "test":
        raise ValueError(part)
    return [(1500000 + k, *params) for k, params in enumerate(
        product(CASES, MASSES, SHAPES, FRICTION, LIGHT))]


@lru_cache(maxsize=64)
def fixture(grams, footprint, friction):
    # Compile geometry before MuJoCo derives inertia and collision bounds.
    # Change both fingers because MuJoCo uses the larger sliding coefficient.
    if footprint == SHAPES[0] and friction == 1.5:
        cell = Cell()
        m = cell.model
        p = m.body("parcel").id
        m.body_inertia[p] *= grams / 1000 / m.body_mass[p]
        m.body_mass[p] = grams / 1000
        mj.mj_setConst(m, mj.MjData(m))
        return cell
    tree = ET.fromstring(MODEL)
    obj = tree.find(".//geom[@name='box']")
    w, h = footprint
    obj.set("size", f"{w / 2000} {h / 2000} .015")
    obj.set("mass", str(grams / 1000))
    obj.set("friction", f"{min(1.2, friction)} .003 .0002")
    for key in ("pad1", "pad2"):
        tree.find(f".//geom[@name='{key}']").set("friction", f"{friction} .005 .0005")
    return Cell(ET.tostring(tree, encoding="unicode"))


def trial(params):
    cv2.setNumThreads(1)
    seed, case, grams, footprint, friction, light = params
    scene = scenario(seed, case)
    cell = fixture(grams, footprint, friction)
    offset = seed % len(POLICIES)
    rows = []
    for p in POLICIES[offset:] + POLICIES[:offset]:
        r = run(scene, cell=cell, illumination=light, retake=p in ("exposure", "combined"),
                adaptive=p in ("speed", "combined"))
        r["arm"] = p
        r.setdefault("retakes", 0)
        r.setdefault("exposure_s", round(r["attempts"] * 0.04, 4))
        r.update(mass_g=grams, width_mm=footprint[0], depth_mm=footprint[1],
                 sliding_friction=friction, illumination=light)
        r["within_2mm"] = bool(r["moved"] and r["drop_error_mm"] <= 2 and r["lifted"]
                                and not r["forbidden_contacts"])
        rows.append(r)
    return rows


def stats(rows):
    errors = [r["drop_error_mm"] for r in rows if r["moved"]]
    times = [r["simulation_s"] for r in rows]
    n = sum(r["correct"] for r in rows)
    return dict(n=len(rows), correct=n, accepted=sum(r["accepted"] for r in rows),
                false_accept=sum(r["false_accept"] for r in rows),
                physically_within_2mm=sum(r["within_2mm"] for r in rows),
                retakes=sum(r["retakes"] for r in rows),
                decisions=dict(Counter(r["status"] for r in rows)),
                p95_error_mm=round(float(np.percentile(errors, 95)), 4) if errors else None,
                median_s=round(float(np.median(times)), 4),
                p95_s=round(float(np.percentile(times, 95)), 4),
                total_s=round(sum(times), 4),
                verified_per_sim_hour=round(n * 3600 / sum(times), 2))


def summarize(rows):
    summary = {}
    for policy in POLICIES:
        sample = [r for r in rows if r["arm"] == policy]
        tasks = [r for r in sample if r["case"] not in FAULTS]
        faults = [r for r in sample if r["case"] in FAULTS]
        stats_by_group = {"tasks": stats(tasks)}
        if faults:
            stats_by_group["faults"] = stats(faults)
        for k in ("case", "illumination", "sliding_friction", "mass_g", "width_mm"):
            cohort = sample if k == "case" else tasks
            stats_by_group[k] = {v: stats([r for r in cohort if r[k] == v])
                                  for v in sorted({r[k] for r in cohort})}
        summary[policy] = stats_by_group
        print(policy, stats_by_group["tasks"], "faults", sum(r["accepted"] for r in faults))
    def cohort_for(policy):
        return {(r["seed"], r["mass_g"]): int(r["correct"]) for r in rows
                if r["case"] not in FAULTS and r["arm"] == policy}

    base = cohort_for(POLICIES[0])
    for policy in POLICIES[1:]:
        new = cohort_for(policy)
        assert base.keys() == new.keys()
        diff = Counter(new[key] - base[key] for key in base)
        summary[policy]["paired_vs_stabilized"] = dict(gained=diff[1], lost=diff[-1])
    return summary


def benchmark(part, jobs):
    output = OUT / part
    rows = []
    t0 = perf_counter()
    tasks = scenes(part)
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for i, group in enumerate(pool.map(trial, tasks, chunksize=2)):
            rows.extend(group)
            if i % 250 == 0:
                print(i, len(tasks), round(perf_counter() - t0, 1), flush=True)
    output.mkdir(exist_ok=True, parents=True)
    with (output / "trials.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    data = dict(part=part, jobs=jobs, opencv=cv2.__version__, mujoco=mj.__version__,
                numpy=np.__version__, results=summarize(rows))
    (output / "summary.json").write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("part", choices=("development", "test", "reference", "replay"))
    ap.add_argument("--jobs", type=int, default=5)
    args = ap.parse_args()
    benchmark(args.part, args.jobs)
