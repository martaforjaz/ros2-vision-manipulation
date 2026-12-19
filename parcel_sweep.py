"""Independent stress sweep: same 180 new scenes under four parcel masses."""

import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import mujoco as mj

from commission_benchmark import stats
from vision_grasp.commission import NORMAL, RECOVERABLE, run, scenario
from vision_grasp.contact import Cell

CASES = NORMAL + RECOVERABLE
WEIGHTS = (25, 45, 75, 100)
OUT = Path("evidence/commission/mass")
cells = {}


def execute(i):
    cv2.setNumThreads(1)
    scene = scenario(943000 + i, CASES[i % len(CASES)])
    rows = []
    for grams in WEIGHTS:
        if grams not in cells:
            cell = Cell()
            m = cell.model
            parcel = m.body("parcel").id
            factor = grams / 1000 / m.body_mass[parcel]
            m.body_inertia[parcel] *= factor
            m.body_mass[parcel] = grams / 1000
            mj.mj_setConst(m, mj.MjData(m))
            cells[grams] = cell
        rows.append(dict(mass_g=grams, **run(scene, cell=cells[grams])))
    return rows


if __name__ == "__main__":
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = [row for group in pool.map(execute, range(180), chunksize=3) for row in group]
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "trials.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {g: stats([r for r in rows if r["mass_g"] == g]) for g in WEIGHTS}
    (OUT / "summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n")
    print({g: (r["correct"], r["false_accept"], r["decisions"]) for g, r in summary.items()})
