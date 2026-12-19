"""A durable command journal for a simulated station, with conservative crash handling."""

import json
import re
import sqlite3

from .commission import CASES, run, scenario
from .contact import Cell


class Station:
    def __init__(self, path, cell=None):
        self.cell = cell or Cell()
        self.db = sqlite3.connect(path, timeout=2)
        with self.db:
            self.db.execute("""CREATE TABLE IF NOT EXISTS requests (
                id TEXT PRIMARY KEY, scenario TEXT NOT NULL, seed INTEGER NOT NULL,
                result TEXT)""")

    def close(self):
        self.db.close()

    def process(self, message, frames=None):
        """Reserve before moving. Duplicate pending jobs require manual reconciliation."""
        try:
            if len(message) > 2048:
                raise ValueError()
            cmd = json.loads(message)
            if not isinstance(cmd, dict) or set(cmd) != {"id", "case", "seed"}:
                raise ValueError()
            key, case, seed = cmd["id"], cmd["case"], cmd["seed"]
            if (
                not isinstance(key, str)
                or not re.fullmatch("[A-Za-z0-9_.-]{1,64}", key)
                or case not in CASES
                or type(seed) is not int
                or not 0 <= seed <= 2147483647
            ):
                raise ValueError()
        except (ValueError, TypeError, RecursionError):
            return dict(status="invalid_request", accepted=False, motion_count=0)
        with self.db:
            inserted = self.db.execute(
                "INSERT OR IGNORE INTO requests VALUES(?,?,?,NULL)", (key, case, seed)
            ).rowcount
            if not inserted:
                prev = self.db.execute(
                    "SELECT scenario,seed,result FROM requests WHERE id=?", (key,)
                ).fetchone()
                if prev[:2] != (case, seed):
                    return dict(id=key, status="id_conflict", accepted=False, motion_count=0)
                if prev[2] is None:
                    return dict(id=key, status="reconcile", accepted=False, motion_count=0)
                return {**json.loads(prev[2]), "replayed": True, "motion_count": 0, "moved": False}
        # The reservation has committed. A crash at any point from here until the
        # result commits must never trigger automatic repetition of the grasp.
        outcome = run(scenario(seed, case), cell=self.cell, frames=frames)
        # These fields belong to the evaluator, not to an online decision.
        for k in ("correct", "false_accept", "drop_error_mm", "pick_error_mm", "lifted"):
            outcome.pop(k, None)
        response = dict(id=key, replayed=False, **outcome)
        with self.db:
            self.db.execute(
                "UPDATE requests SET result=? WHERE id=?",
                (json.dumps(response, allow_nan=False), key),
            )
        return response
