"""Stress test release checks with small, random-direction actuator offsets.

The second camera is an offline ablation on the exact combined trajectories.
"""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import product
import csv
import json
import math
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from adaptive_benchmark import MASSES, SHAPES, FRICTION, LIGHT, fixture
from vision_grasp.calibration import Frame, MAX_RELEASE_ERROR, Reject, inspect
from vision_grasp.commission import image, scenario, run

OUT = Path("evidence/boundary")
ARMS = ("stabilized", "combined", "two_views")
OFFSETS = (0.0, 1.80, 1.95, 2.05, 2.25, 2.50)
# A separately rasterized 1.57 px/mm view with a different optical centre.
PROJECTION = np.array([[1570., 0., 28.3], [0., -1570., 378.6], [0., 0., 1.]])
TRIGGER = 1.0


def tasks():
    return [(2100000 + i, *args) for i, args in enumerate(product(
        ("nominal", "perspective", "dim_blur"), MASSES, SHAPES, FRICTION, LIGHT,
        OFFSETS))]


def camera_pair(scene, light, released):
    # These are renderer inputs only. Generate a new calibration fixture view,
    # a different source of camera drift and independent read noise.
    new_scene = replace(scenario(scene.seed + 500000, "perspective"),
                        source=scene.source, case=scene.case, destination=scene.destination)
    for before, xy in ((True, scene.source), (False, released)):
        yield image(new_scene, xy, before, 0, illumination=light, projection=PROJECTION)


def verify(images):
    # Read only second-camera pixels. No injected shift or simulation state.
    try:
        start, end = (inspect(Frame(frame, 0.0, i + 1), 0.015, i, online=True, before=i == 0)
                      for i, frame in enumerate(images))
    except Reject as exc:
        return None, "secondary_" + str(exc)
    err = math.dist(start.goal, end.parcel)
    return round(1000 * err, 5), "verified" if err <= MAX_RELEASE_ERROR else "secondary_mismatch"


def trial(params):
    cv2.setNumThreads(1)
    seed, case, mass, shape, friction, light, mm = params
    angle = float(np.random.default_rng([seed, 790]).uniform(0, 2 * np.pi))
    offset = (mm * 0.001 * math.cos(angle), mm * 0.001 * math.sin(angle))
    scene = scenario(seed, case)
    cell = fixture(mass, shape, friction)
    rows = []
    for adaptive in (False, True):
        log = []
        r = run(scene, cell=cell, illumination=light, retake=adaptive, adaptive=adaptive,
                bias_xy=offset, camera_log=log)
        within = bool(log and r["lifted"] and not r["forbidden_contacts"] and
                      math.dist(log[0], scene.destination) <= 0.002)
        rows.append(dict(seed=seed, case=case, grams=mass, width_mm=shape[0], depth_mm=shape[1],
                         friction=friction, light=light, offset_mm=mm, angle_rad=round(angle, 8),
                         arm=ARMS[int(adaptive)], measured_mm=r["observed_error_mm"],
                         second_mm=None, true_mm=r["drop_error_mm"], motion_complete=bool(log),
                         within=within, accepted=r["accepted"], status=r["status"],
                         simulation_s=r["simulation_s"], checked=False))
    # A second view can only veto, never turn a rejected motion into a success.
    primary = rows[-1]
    extra = dict(primary, arm="two_views")
    if primary["accepted"] and primary["measured_mm"] >= TRIGGER:
        error, verdict = verify(camera_pair(scene, light, log[0]))
        # Charge 40 ms for each of the pair, even for a buffered pre-motion view.
        extra.update(checked=True, second_mm=error, status=verdict, accepted=verdict == "verified",
                     simulation_s=round(primary["simulation_s"] + 0.08, 4))
    rows.append(extra)
    return rows


def summary(rows):
    data = {}
    for arm in ARMS:
        data[arm] = {}
        for level in ("control", "perturbed", *OFFSETS[1:]):
            def selected(mm):
                if level == "control":
                    return mm == 0
                return mm > 0 if level == "perturbed" else mm == level
            cohort = [r for r in rows if r["arm"] == arm and selected(r["offset_mm"])]
            bad = [r for r in cohort if r["motion_complete"] and not r["within"]]
            ok = [r for r in cohort if r["within"]]
            good = sum(r["accepted"] for r in ok)
            data[arm][level] = dict(n=len(cohort), outside=len(bad), inside=len(ok),
                                    incomplete=len(cohort) - len(bad) - len(ok),
                                    false_confirmations=sum(r["accepted"] for r in bad),
                                    verified=good, refused_inside=len(ok) - good,
                                    extra_checks=sum(r["checked"] for r in cohort),
                                    per_hour=round(3600 * good / sum(r["simulation_s"] for r in cohort), 2))
    return data


if __name__ == "__main__":
    start = perf_counter()
    rows = []
    with ProcessPoolExecutor(max_workers=5) as pool:
        for i, group in enumerate(pool.map(trial, tasks(), chunksize=3)):
            rows.extend(group)
            if i % 500 == 0:
                print(i, round(perf_counter() - start, 2), flush=True)
    result = summary(rows)
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "trials.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (OUT / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    for arm, values in result.items():
        print(arm, values["control"], values["perturbed"])
