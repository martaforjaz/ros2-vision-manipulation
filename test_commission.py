"""Offline checks for perception, physics, dispatch and the published paired comparison."""

import csv
import json
import unittest
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import cv2
import mujoco as mj
import numpy as np

from commission_benchmark import DEV, TEST
from vision_grasp.calibration import Frame, Reject, inspect
from vision_grasp.commission import (
    ARMS,
    CASES,
    FAULTS,
    NORMAL,
    RECOVERABLE,
    image,
    run,
    scenario,
)
from vision_grasp.contact import Cell
from vision_grasp.dispatch import Station

cv2.setNumThreads(1)


class TestFixture(unittest.TestCase):
    def test_no_assisted_grasp(self):
        m = Cell().model
        self.assertEqual(m.nmocap, 0)
        self.assertEqual(m.neq, 0)
        self.assertEqual(m.jnt_type[0], mj.mjtJoint.mjJNT_FREE)
        self.assertEqual(m.nu, 6)
        r = run(scenario(702, "nominal"), record=True)
        self.assertTrue(r["correct"])
        self.assertGreater(r["contact_steps"], 100)
        self.assertGreater(max(x[4] for x in r["trajectory"]), 0.09)
        self.assertEqual(r["forbidden_contacts"], 0)

    def test_incomplete_frames(self):
        s = scenario(1000, "nominal")
        frame = image(s, s.source, True, 0)
        for packet in (Frame(frame, 1.0, 0), Frame(frame, 0.6, 1), Frame(frame, 2.0, 1)):
            with self.assertRaisesRegex(Reject, "stale_frame"):
                inspect(packet, 1.0, 0, online=True, before=True)
        with self.assertRaisesRegex(Reject, "invalid_image"):
            inspect(Frame(frame.astype(float), 1.0, 1), 1.0, 0, online=True, before=True)

    def test_failure_policy(self):
        for i, case in enumerate(FAULTS):
            with self.subTest(case=case):
                row = run(scenario(1000 + i, case))
                self.assertFalse(row["accepted"])
                self.assertEqual(
                    row["moved"], case in ("grip_loss", "release_offset", "blind_after_place")
                )
                if case == "grip_loss":
                    self.assertEqual(row["status"], "grip_lost")
                if case == "release_offset":
                    self.assertEqual(row["status"], "placement_mismatch")

    def test_reacquire_not_remanipulate(self):
        for case in RECOVERABLE:
            with self.subTest(case=case):
                r = run(scenario(702, case))
                self.assertEqual(r["attempts"], 3)
                self.assertTrue(r["correct"])
                self.assertEqual(r["motion_count"], 1)

    def test_reject_single_moved_reference(self):
        r = run(scenario(702, "outlier"), record=True)
        self.assertEqual(r["observations"][0]["landmarks"], 7)
        self.assertLess(r["pick_error_mm"], 1)


class TestDispatch(unittest.TestCase):
    def test_journal(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "cell.db"
            station = Station(path)
            cmd = json.dumps(dict(case="nominal", id="abc", seed=702))
            a = station.process(cmd)
            self.assertEqual(a["motion_count"], 1)
            station.close()
            station = Station(path)
            self.addCleanup(station.close)
            b = station.process(cmd)
            self.assertEqual(b["motion_count"], 0)
            self.assertTrue(b["replayed"])
            self.assertEqual(station.process(cmd.replace("702", "5"))["status"], "id_conflict")
            station.close()

    def test_crash_after_claim(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "cell.db"
            station = Station(path)
            cmd = '{"id":"job","seed":701,"case":"nominal"}'
            with patch("vision_grasp.dispatch.run", side_effect=RuntimeError("crash")):
                with self.assertRaises(RuntimeError):
                    station.process(cmd)
            station.close()
            station = Station(path)
            r = station.process(cmd)
            self.assertEqual((r["status"], r["motion_count"]), ("reconcile", 0))
            station.close()

    def test_bad_requests(self):
        s = Station(":memory:")
        for text in ("{}", '{"case":"nominal","seed":true,"id":"hi"}', "[]", "x" * 3000):
            self.assertEqual(s.process(text)["status"], "invalid_request")
        self.assertEqual(s.db.execute("SELECT count(*) FROM requests").fetchone()[0], 0)
        s.close()


class TestEvidence(unittest.TestCase):
    def test_archive(self):
        path = Path(__file__).parent / "evidence" / "commission"
        previous = set()
        for part, (start, n) in zip(("development", "test"), (DEV, TEST)):
            summary = json.loads((path / part / "summary.json").read_text())["results"]
            with (path / part / "trials.csv").open() as f:
                rows = list(csv.DictReader(f))
            keys = Counter((r["case"], int(r["seed"]), r["arm"]) for r in rows)
            expected = {
                (case, start + i * len(CASES) + k, a)
                for i in range(n)
                for k, case in enumerate(CASES)
                for a in ARMS
            }
            self.assertEqual(keys, Counter(expected))
            ids = {int(r["seed"]) for r in rows}
            self.assertFalse(ids & previous)
            previous.update(ids)
            for row in rows:
                self.assertLessEqual(int(row["motion_count"]), 1)
                if row["correct"] == "True":
                    self.assertEqual(row["accepted"], "True")
                    self.assertEqual(row["lifted"], "True")
                    self.assertEqual(int(row["forbidden_contacts"]), 0)
                    self.assertLessEqual(float(row["drop_error_mm"]), 2.0)
            for arm in ARMS:
                for name, cases in (("feasible", NORMAL + RECOVERABLE), ("faults", FAULTS)):
                    selected = [r for r in rows if r["arm"] == arm and r["case"] in cases]
                    for key in ("correct", "accepted", "false_accept"):
                        self.assertEqual(
                            sum(r[key] == "True" for r in selected), summary[arm][name][key]
                        )
                    errors = [float(r["drop_error_mm"]) for r in selected if r["moved"] == "True"]
                    self.assertAlmostEqual(
                        np.percentile(errors, 95),
                        summary[arm][name]["p95_moved_mm"],
                        delta=0.000051,
                    )


if __name__ == "__main__":
    unittest.main()
