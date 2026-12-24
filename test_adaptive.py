"""Check adaptive motion and paired evidence independently of the summary writer."""
import csv
import json
import unittest
from collections import Counter
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from adaptive_benchmark import OUT, POLICIES, fixture, scenes, trial
from vision_grasp.commission import FAULTS, image, run, scenario

cv2.setNumThreads(1)


def records(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


class TestController(unittest.TestCase):
    def test_compiled_physics(self):
        cell = fixture(75, (29, 39), 0.6)
        m = cell.model
        self.assertEqual(m.body("parcel").mass[0], 0.075)
        np.testing.assert_allclose(m.geom("box").size, [0.0145, 0.0195, 0.015])
        for name in ("box", "pad1", "pad2"):
            self.assertEqual(m.geom(name).friction[0], 0.6)
        self.assertEqual((m.neq, m.nmocap), (0, 0))

    def test_new_frame_and_time_cost(self):
        scene = scenario(1200000, "nominal")
        plain = image(scene, scene.source, True, 0, illumination=0.18)
        frames = []
        result = run(scene, illumination=0.18, retake=True, frames=frames)
        np.testing.assert_array_equal(plain, frames[0])
        self.assertGreater(np.median(frames[1]), np.median(frames[0]))
        self.assertGreater(result["exposure_s"], result["attempts"] * 0.04)
        self.assertEqual(result["motion_count"], 1)
        self.assertLessEqual(result["attempts"], 4)

    def test_regression(self):
        rows = {r["arm"]: r for r in trial(scenes("replay")[1])}
        self.assertEqual(rows["stabilized"]["status"], "placement_mismatch")
        self.assertTrue(rows["stabilized"]["within_2mm"])
        self.assertTrue(rows["combined"]["correct"])
        self.assertTrue(rows["exposure"]["correct"])
        self.assertLess(rows["combined"]["simulation_s"], rows["stabilized"]["simulation_s"])

    def test_decision_does_not_use_hidden_final_xy(self):
        # Counterfactual unit test only. Replay identical camera frames while
        # changing the value used by the scorer. The decision must not change.
        scene = scenario(943068, "dim_blur")
        frames = []
        initial = run(scene, retake=True, adaptive=True, frames=frames)
        self.assertTrue(initial["correct"])
        cell = fixture(45, (32, 32), 1.5)
        transfer = cell.transfer

        def shifted(*args, **kwargs):
            motion = transfer(*args, **kwargs)
            x, y = motion.final_xy
            motion.final_xy = (x + 0.010, y)
            return motion

        with patch("vision_grasp.commission.image", side_effect=frames), \
                patch.object(cell, "transfer", side_effect=shifted):
            scored = run(scene, retake=True, adaptive=True, cell=cell)
        self.assertEqual(initial["observed_error_mm"], scored["observed_error_mm"])
        self.assertTrue(scored["accepted"])
        self.assertTrue(scored["false_accept"])
        self.assertFalse(scored["correct"])

    def test_persistent_faults(self):
        for i, fault in enumerate(FAULTS):
            with self.subTest(fault=fault):
                r = run(scenario(1750000 + i, fault), illumination=0.18,
                        retake=True, adaptive=True)
                self.assertFalse(r["accepted"])
                self.assertLessEqual(r["motion_count"], 1)


class TestArchive(unittest.TestCase):
    def test_paired_coverage_and_rates(self):
        train = {x[0] for x in scenes("development")}
        test = {x[0] for x in scenes("test")}
        self.assertFalse(train & test)
        self.assertEqual(len(test), 2448)
        for part in ("development", "test", "reference", "replay"):
            rows = records(OUT / part / "trials.csv")
            summary = json.loads((OUT / part / "summary.json").read_text())["results"]
            expected = Counter((s, c, m, dims, f, light, p)
                               for s, c, m, dims, f, light in scenes(part) for p in POLICIES)
            actual = Counter((int(r["seed"]), r["case"], int(r["mass_g"]),
                              (int(r["width_mm"]), int(r["depth_mm"])),
                              float(r["sliding_friction"]), float(r["illumination"]), r["arm"])
                             for r in rows)
            self.assertEqual(actual, expected)
            for r in rows:
                self.assertLessEqual(int(r["attempts"]), 4)
                self.assertLessEqual(int(r["motion_count"]), 1)
                within = (r["lifted"] == "True" and int(r["forbidden_contacts"]) == 0
                          and float(r["drop_error_mm"]) <= 2)
                self.assertEqual(r["within_2mm"] == "True", within)
                self.assertEqual(r["correct"] == "True", within and r["accepted"] == "True")
            for policy in POLICIES:
                tasks = [r for r in rows if r["arm"] == policy and r["case"] not in FAULTS]
                faults = [r for r in rows if r["arm"] == policy and r["case"] in FAULTS]
                ok = sum(r["correct"] == "True" for r in tasks)
                rate = 3600 * ok / sum(float(r["simulation_s"]) for r in tasks)
                self.assertEqual(summary[policy]["tasks"]["correct"], ok)
                self.assertEqual(summary[policy]["tasks"]["verified_per_sim_hour"], round(rate, 2))
                if faults:
                    self.assertEqual(summary[policy]["faults"]["accepted"],
                                     sum(r["accepted"] == "True" for r in faults))

    def test_unchanged_baseline(self):
        previous = {r["seed"]: r for r in records(Path("evidence/commission/test/trials.csv"))
                    if r["arm"] == "stabilized"}
        for r in records(OUT / "reference" / "trials.csv"):
            if r["arm"] == "stabilized":
                for key, value in previous[r["seed"]].items():
                    if key != "wall_ms":
                        self.assertEqual(r[key], value, (key, r["seed"]))


if __name__ == "__main__":
    unittest.main()
