# -*- coding: utf-8 -*-
"""雷达信号触发拉取 + 算完绑定：离线自测（不连库、不连工控机、不连 PLC）。

运行： python -m unittest tests.test_radar_db200_link
"""
from __future__ import annotations

import unittest
from datetime import datetime

from services import radar_db200_link as R


class FakeDB:
    def __init__(self):
        self.rows = []
        self.fail_insert = False

    def fetch(self, table, where="", params=(), order="", limit=0):
        if table != R.LINK_TABLE:
            return []
        rows = list(self.rows)
        if where and "sample_key" in where:
            rows = [r for r in rows if str(r.get("sample_key")) == str(params[0])]
        return rows[:limit] if limit else rows

    def insert(self, table, values):
        if self.fail_insert:
            raise RuntimeError("insert failed")
        self.rows.append(dict(values))


RECEIVED = datetime(2026, 12, 9, 16, 11, 30, 120000)
SCAN = datetime(2026, 12, 9, 15, 46, 30, 120000)


class BindTests(unittest.TestCase):
    def test_bind_writes_full_relation(self):
        db = FakeDB()
        stats = R.bind(db, sample_key="sig-1", received_at=RECEIVED,
                       measure_id=42, run_id=7, scan_time=SCAN)
        self.assertEqual(stats["inserted"], 1)
        row = db.rows[0]
        self.assertEqual(row["sample_key"], "sig-1")
        self.assertEqual(row["measure_id"], 42)
        self.assertEqual(row["run_id"], 7)
        self.assertEqual(row["match_time"], R._fmt(RECEIVED))
        self.assertEqual(row["db_received_at"], R._fmt(RECEIVED))
        self.assertEqual(row["scan_time"], R._fmt(SCAN))
        # 25 分钟含时钟差，仅留档，不用于配对
        self.assertEqual(row["time_gap_s"], 1500.0)

    def test_bind_is_idempotent(self):
        db = FakeDB()
        R.bind(db, sample_key="sig-1", received_at=RECEIVED, measure_id=42)
        stats = R.bind(db, sample_key="sig-1", received_at=RECEIVED, measure_id=99)
        self.assertEqual(stats["skipped"], 1)
        self.assertEqual(stats["inserted"], 0)
        self.assertEqual(len(db.rows), 1)
        self.assertEqual(db.rows[0]["measure_id"], 42)

    def test_bind_rejects_missing_key_or_measure(self):
        db = FakeDB()
        self.assertEqual(R.bind(db, sample_key="", received_at=RECEIVED, measure_id=1)["skipped"], 1)
        self.assertEqual(R.bind(db, sample_key="sig-1", received_at=RECEIVED, measure_id=None)["skipped"], 1)
        self.assertEqual(db.rows, [])

    def test_bind_without_scan_time_omits_gap(self):
        db = FakeDB()
        R.bind(db, sample_key="sig-2", received_at=RECEIVED, measure_id=8)
        row = db.rows[0]
        self.assertNotIn("scan_time", row)
        self.assertNotIn("time_gap_s", row)

    def test_bind_handles_db_error(self):
        db = FakeDB()
        db.fail_insert = True
        stats = R.bind(db, sample_key="sig-3", received_at=RECEIVED, measure_id=5)
        self.assertEqual(stats["inserted"], 0)
        self.assertIn("雷达对应写入失败", stats["error"])

    def test_dt_accepts_text(self):
        self.assertEqual(R._dt("2026-12-09 16:11:30.120000"), RECEIVED)
        self.assertEqual(R._dt("2026-12-09 16:11:30"), datetime(2026, 12, 9, 16, 11, 30))


if __name__ == "__main__":
    unittest.main()
