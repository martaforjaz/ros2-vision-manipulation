"""Independent counts and matching checks for the boundary stress test."""
import csv
import json
import unittest
from collections import Counter, defaultdict

from boundary_benchmark import ARMS, OUT, TRIGGER, tasks


class TestBoundary(unittest.TestCase):
    def test_evidence(self):
        with (OUT / "trials.csv").open(newline="") as f:
            rows = list(csv.DictReader(f))
        expected = Counter((k[0], p) for k in tasks() for p in ARMS)
        self.assertEqual(Counter((int(r["seed"]), r["arm"]) for r in rows), expected)
        grouped = defaultdict(dict)
        for r in rows:
            grouped[r["seed"]][r["arm"]] = r
            if r["motion_complete"] == "True":
                self.assertEqual(r["within"] == "True", float(r["true_mm"]) <= 2)
            else:
                self.assertEqual(r["accepted"], "False")
        for group in grouped.values():
            first, second = group["combined"], group["two_views"]
            for key in ("true_mm", "measured_mm", "within", "motion_complete"):
                self.assertEqual(first[key], second[key])
            checked = first["accepted"] == "True" and float(first["measured_mm"]) >= TRIGGER
            self.assertEqual(checked, second["checked"] == "True")
            if second["accepted"] == "True":
                self.assertEqual(first["accepted"], "True")
                if checked:
                    self.assertLessEqual(float(second["second_mm"]), 1.65)
        result = json.loads((OUT / "summary.json").read_text())
        for p in ARMS:
            for key, offset in (("control", False), ("perturbed", True)):
                data = [r for r in rows if r["arm"] == p and (float(r["offset_mm"]) > 0) == offset]
                entry = result[p][key]
                rejected = sum(r["within"] == "True" and r["accepted"] == "False" for r in data)
                unsafe = sum(r["within"] == "False" and r["accepted"] == "True" for r in data)
                self.assertEqual(unsafe, entry["false_confirmations"])
                self.assertEqual(rejected, entry["refused_inside"])
                self.assertEqual(len(data), 2160 if offset else 432)
                self.assertEqual(len(data), entry["outside"] + entry["inside"] + entry["incomplete"])


if __name__ == "__main__":
    unittest.main()
