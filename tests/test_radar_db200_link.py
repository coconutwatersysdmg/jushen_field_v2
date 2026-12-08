# -*- coding: utf-8 -*-
"""雷达文件命名解析与 DB200 对应关系离线自测：不连数据库、不连工控机。

运行： python -m unittest tests.test_radar_db200_link
"""
from __future__ import annotations

import unittest
from datetime import datetime

from services import radar_db200_link as R


class FakeDB:
    def __init__(self):
        self.rows = []
        self.measure_rows = []
        self.db200 = []
        self._next = 1

    def insert(self, table, values):
        assert table == R.LINK_TABLE, table
        row = dict(values)
        row["link_id"] = self._next
        self._next += 1
        self.rows.append(row)
        return row["link_id"]

    def fetch(self, table, where="", params=(), order="", limit=0):
        if table == R.MEASURE_TABLE:
            return list(self.measure_rows)
        if table == R.LINK_TABLE:
            if "match_time BETWEEN" in where:
                lo, hi = params
                return [r for r in self.rows if lo <= r.get("match_time", "") <= hi]
            return list(self.rows)
        return []

    def update(self, table, key_col, key_value, values):
        assert table == R.LINK_TABLE, table
        for row in self.rows:
            if row["link_id"] == key_value:
                row.update(values)
                return

    def _run_sql(self, sql, params=None, fetch=False):
        if fetch and R.DB200_TABLE in sql:
            return list(self.db200)
        return 1


def _measure(measure_id, stamp, run_id=7):
    return dict(measure_id=measure_id, run_id=run_id,
                source_file_name=f"radar_{stamp}.pcd",
                scan_time=datetime.strptime(stamp[:15], "%Y%m%d_%H%M%S"))


def _db200(sample_key, received_at):
    return dict(sample_key=sample_key, received_at=received_at)


class FileAndGroupTest(unittest.TestCase):
    def test_file_name_time(self):
        row = _measure(1, "20261203_191504_495")
        self.assertEqual(R.file_scan_time(row), datetime(2026, 12, 3, 19, 15, 4))

    def test_short_name_and_fallback(self):
        self.assertEqual(R.file_scan_time(dict(source_file_name="LaserData-2025-09-14-12-28-45.pcd")),
                         datetime(2025, 9, 14, 12, 28, 45))
        stamp = datetime(2026, 12, 3, 19, 20, 36)
        self.assertEqual(R.file_scan_time(dict(source_file_name="任意.pcd", scan_time=stamp)), stamp)

    def test_group_takes_last_and_splits_at_60s(self):
        rows = [_measure(1, "20261203_191504_495"),
                _measure(2, "20261203_191514_548"),
                _measure(3, "20261203_192036_521")]
        groups = R.group_measures(rows, gap_s=60)
        self.assertEqual(len(groups), 2)
        self.assertEqual(groups[0]["last"]["measure_id"], 2)
        self.assertEqual(groups[0]["scan_time"], datetime(2026, 12, 3, 19, 15, 14))
        self.assertEqual([len(g["scans"]) for g in groups], [2, 1])

    def test_default_offset_uses_measured_25_minutes(self):
        self.assertEqual(R.OFFSET_S, 1500.0)
        self.assertNotEqual(R.OFFSET_S, 420.0, "不得套用梅卡工控机的偏差")
        self.assertEqual(R.MATCH_WINDOW_S, 30.0)


class LinkTest(unittest.TestCase):
    def test_measure_first_then_db200_updates(self):
        db = FakeDB()
        db.measure_rows = [_measure(11, "20261203_191504_495")]
        stats = R.upsert_measure(db, offset_s=1500, window_s=30)
        self.assertEqual(stats["inserted"], 1)
        self.assertEqual(len(db.rows), 1)
        self.assertEqual(db.rows[0]["measure_id"], 11)
        self.assertIsNone(db.rows[0].get("sample_key"))
        self.assertEqual(db.rows[0]["match_time"], "2026-12-03 19:40:04.000000")

        db.db200 = [_db200("key-1", "2026-12-03 19:40:14.000")]
        stats = R.upsert_db200(db, offset_s=1500, window_s=30)
        self.assertEqual(stats["updated"], 1)
        self.assertEqual(len(db.rows), 1, "后到方应补同一条")
        self.assertEqual(db.rows[0]["sample_key"], "key-1")
        self.assertEqual(db.rows[0]["time_gap_s"], 10.0)
        self.assertEqual(db.rows[0]["measure_id"], 11)

    def test_db200_first_then_measure_updates(self):
        db = FakeDB()
        db.db200 = [_db200("key-2", "2026-12-03 19:40:14.000")]
        R.upsert_db200(db, offset_s=1500, window_s=30)
        self.assertEqual(len(db.rows), 1)
        self.assertIsNone(db.rows[0].get("measure_id"))

        db.measure_rows = [_measure(12, "20261203_191504_495")]
        R.upsert_measure(db, offset_s=1500, window_s=30)
        self.assertEqual(len(db.rows), 1)
        self.assertEqual(db.rows[0]["measure_id"], 12)
        self.assertEqual(db.rows[0]["sample_key"], "key-2")
        self.assertEqual(db.rows[0]["time_gap_s"], 10.0)

    def test_repeated_trigger_does_not_duplicate(self):
        db = FakeDB()
        db.measure_rows = [_measure(13, "20261203_191504_495")]
        R.upsert_measure(db, offset_s=1500, window_s=30)
        R.upsert_measure(db, offset_s=1500, window_s=30)
        R.upsert_measure(db, offset_s=1500, window_s=30)
        self.assertEqual(len(db.rows), 1)

    def test_wrong_offset_keeps_both_halves(self):
        """偏差没设对（这里故意用 0）时不把相差 25 分钟的数据硬配。"""
        db = FakeDB()
        db.measure_rows = [_measure(14, "20261203_191504_495")]
        R.upsert_measure(db, offset_s=0)
        db.db200 = [_db200("key-3", "2026-12-03 19:40:14.000")]
        R.upsert_db200(db, offset_s=0)
        self.assertEqual(len(db.rows), 2)
        self.assertIsNone(db.rows[0].get("sample_key"))
        self.assertIsNone(db.rows[1].get("measure_id"))

    def test_window_outside_does_not_pair(self):
        db = FakeDB()
        db.measure_rows = [_measure(15, "20261203_191504_495")]
        R.upsert_measure(db, offset_s=1500, window_s=30)
        db.db200 = [_db200("key-4", "2026-12-03 19:42:14.000")]
        R.upsert_db200(db, offset_s=1500, window_s=30)
        self.assertEqual(len(db.rows), 2)


if __name__ == "__main__":
    unittest.main()
