# -*- coding: utf-8 -*-
"""雷达 ITL 文件名解析与 PLC 信号前驱配对离线自测：不连数据库、不连工控机。

运行： python -m unittest tests.test_radar_db200_link
"""
from __future__ import annotations

import unittest
from datetime import datetime, timedelta

from services import radar_db200_link as R


class FakeDB:
    def __init__(self):
        self.rows: list[dict] = []
        self.measure_rows: list[dict] = []
        self.db200: list[dict] = []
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


# 本机时间 19:40:14 − 偏差1500s = 工控机 19:15:14
NOW = datetime(2026, 12, 3, 19, 41, 0)


class FileNameTest(unittest.TestCase):
    def test_file_name_time(self):
        self.assertEqual(R.file_scan_time("radar_20261203_191504_495.pcd"),
                         datetime(2026, 12, 3, 19, 15, 4))

    def test_laserdata_and_short_name(self):
        self.assertEqual(R.file_scan_time("LaserData-2025-09-14-12-28-45.pcd"),
                         datetime(2025, 9, 14, 12, 28, 45))
        self.assertEqual(R.file_scan_time("20261203_191504.pcd"),
                         datetime(2026, 12, 3, 19, 15, 4))

    def test_default_offset_uses_measured_25_minutes(self):
        self.assertEqual(R.OFFSET_S, 1500.0)
        self.assertNotEqual(R.OFFSET_S, 420.0, "不得套用梅卡工控机的偏差")
        self.assertEqual(R.SETTLE_S, 10.0)


class PredecessorLinkTest(unittest.TestCase):
    def test_signal_pairs_last_file_before_it(self):
        """信号对应工控机 19:15:14，取此前最后一个文件 19:15:04（不是更早的）。"""
        db = FakeDB()
        db.measure_rows = [_measure(11, "20261203_191000_000"),
                           _measure(12, "20261203_191504_495")]
        db.db200 = [_db200("key-1", "2026-12-03 19:40:14.000")]
        stats = R.link_all(db, now=NOW)
        self.assertEqual(stats["inserted"], 1)
        self.assertEqual(len(db.rows), 1)
        self.assertEqual(db.rows[0]["measure_id"], 12, "应取信号前最后一个文件")
        self.assertEqual(db.rows[0]["sample_key"], "key-1")
        self.assertEqual(db.rows[0]["scan_time"], "2026-12-03 19:15:04.000000")
        self.assertEqual(db.rows[0]["match_time"], "2026-12-03 19:40:14.000000")
        self.assertEqual(db.rows[0]["time_gap_s"], 10.0)

    def test_file_after_signal_not_used(self):
        """信号时刻之后的文件不能配给这个信号。"""
        db = FakeDB()
        db.measure_rows = [_measure(13, "20261203_191504_495"),
                           _measure(14, "20261203_191610_000")]
        db.db200 = [_db200("key-2", "2026-12-03 19:40:14.000")]
        R.link_all(db, now=NOW)
        self.assertEqual(db.rows[0]["measure_id"], 13, "19:16:10 的文件在信号之后，不能配")

    def test_one_file_only_one_signal(self):
        """一个文件只被第一个信号占用，第二个信号配不上就留空。"""
        db = FakeDB()
        db.measure_rows = [_measure(15, "20261203_191504_495")]
        db.db200 = [_db200("key-a", "2026-12-03 19:40:14.000"),
                    _db200("key-b", "2026-12-03 19:40:20.000")]
        stats = R.link_all(db, now=NOW)
        self.assertEqual(stats["inserted"], 1)
        self.assertEqual(stats["pending"], 1)
        self.assertEqual(db.rows[0]["sample_key"], "key-a")

    def test_recent_signal_waits_for_file(self):
        """DB 刚写入时先不配，等过了 SETTLE_S 再跑才配。"""
        db = FakeDB()
        db.measure_rows = [_measure(16, "20261203_191504_495")]
        db.db200 = [_db200("key-c", "2026-12-03 19:40:58.000")]
        soon = datetime(2026, 12, 3, 19, 41, 0)  # 距信号仅 2 秒
        stats = R.link_all(db, now=soon)
        self.assertEqual(stats["pending"], 1)
        self.assertEqual(len(db.rows), 0, "信号刚到不能立刻配")
        late = datetime(2026, 12, 3, 19, 41, 12)  # 距信号 14 秒，已过 SETTLE_S
        stats = R.link_all(db, now=late)
        self.assertEqual(stats["inserted"], 1)
        self.assertEqual(len(db.rows), 1)

    def test_repeated_trigger_does_not_duplicate(self):
        db = FakeDB()
        db.measure_rows = [_measure(17, "20261203_191504_495")]
        db.db200 = [_db200("key-d", "2026-12-03 19:40:14.000")]
        R.link_all(db, now=NOW)
        R.link_all(db, now=NOW)
        R.link_all(db, now=NOW)
        self.assertEqual(len(db.rows), 1, "重复触发应去重")

    def test_gap_jump_warns(self):
        """相邻两次残差相差过大时给出告警。"""
        db = FakeDB()
        db.measure_rows = [_measure(18, "20261203_191504_495"),
                           _measure(19, "20261203_192000_000")]
        db.db200 = [_db200("key-e", "2026-12-03 19:40:14.000"),
                    _db200("key-f", "2026-12-03 19:47:00.000")]
        stats = R.link_all(db, now=datetime(2026, 12, 3, 19, 48, 0))
        self.assertEqual(stats["inserted"], 2)
        self.assertTrue(stats["warnings"], "残差跳变应告警")


if __name__ == "__main__":
    unittest.main()
