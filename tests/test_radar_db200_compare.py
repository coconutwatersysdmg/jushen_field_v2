# -*- coding: utf-8 -*-
"""雷达本机角点 ↔ DB200 现场角点对比：离线自测（不连库、不连 PLC）。"""
from __future__ import annotations

import json
import unittest

from services import radar_db200_compare as C


class FakeDB:
    """按表名分仓，支持 fetch 的 where/params/limit 与 insert。"""

    def __init__(self):
        self.tables = {
            C.LINK_TABLE: [], C.MEASURE_TABLE: [],
            C.DB200_TABLE: [], C.COMPARE_TABLE: [],
        }

    def fetch(self, table, where="", params=(), order="", limit=0):
        rows = list(self.tables.get(table, []))
        if where and "sample_key=%s" in where and "corner_no" not in where:
            rows = [r for r in rows if str(r.get("sample_key")) == str(params[0])]
        elif where and "sample_key=%s" in where and "corner_no=%s" in where:
            rows = [r for r in rows
                    if str(r.get("sample_key")) == str(params[0])
                    and r.get("corner_no") == params[1]]
        elif where and "measure_id=%s" in where:
            rows = [r for r in rows if r.get("measure_id") == params[0]]
        return rows[:limit] if limit else rows

    def insert(self, table, values):
        self.tables.setdefault(table, []).append(dict(values))


def _seed(db, corners, site=None, *, run_id=7, measure_id=42, key="sig-radar-1"):
    db.tables[C.LINK_TABLE].append(dict(
        sample_key=key, run_id=run_id, measure_id=measure_id,
        match_time="2026-12-09 16:11:30.120", scan_time="2026-12-09 15:46:30"))
    db.tables[C.MEASURE_TABLE].append(dict(
        measure_id=measure_id, run_id=run_id,
        corners_json=json.dumps(corners), point_cloud_path=r"D:\scan\a.pcd"))
    if site is not None:
        row = dict(sample_key=key)
        for i, xyz in enumerate(site, 1):
            for axis, value in zip("XYZ", xyz):
                row[f"坐标{axis}{i}"] = value
        db.tables[C.DB200_TABLE].append(row)
    return key


class BindTests(unittest.TestCase):
    def test_flat_writes_only_four_corners(self):
        db = FakeDB()
        corners = [[i * 100, i * 100 + 10, i * 100 + 20] for i in range(1, 5)]
        site = [[c[0] + 1, c[1] + 2, c[2] + 3] for c in corners]
        key = _seed(db, corners, site)
        stats = C.bind(db, sample_key=key)
        self.assertEqual(stats["inserted"], 4)
        rows = db.tables[C.COMPARE_TABLE]
        self.assertEqual([r["corner_no"] for r in rows], [1, 2, 3, 4])
        self.assertEqual([r["our_x"] for r in rows], [100.0, 200.0, 300.0, 400.0])
        # 编号直接对齐：第 n 行取 PLC 坐标 Xn/Yn/Zn
        self.assertAlmostEqual(rows[0]["site_x"], corners[0][0] + 1)
        self.assertAlmostEqual(rows[3]["site_z"], corners[3][2] + 3)
        # run_id/measure_id 从 link 反查，不猜
        self.assertTrue(all(r["run_id"] == 7 and r["measure_id"] == 42 for r in rows))
        self.assertTrue(all(r["sample_key"] == key for r in rows))

    def test_high_low_writes_eight_corners(self):
        db = FakeDB()
        corners = [[i * 10, i * 10, i * 10] for i in range(1, 9)]
        site = [[c[0], c[1], c[2]] for c in corners]
        key = _seed(db, corners, site)
        stats = C.bind(db, sample_key=key)
        self.assertEqual(stats["inserted"], 8)
        self.assertEqual([r["corner_no"] for r in db.tables[C.COMPARE_TABLE]], list(range(1, 9)))

    def test_zero_site_coordinates_become_null(self):
        db = FakeDB()
        corners = [[1, 2, 3], [4, 5, 6]]
        site = [[0, 0, 0], [9, 9, 9]]
        key = _seed(db, corners, site)
        C.bind(db, sample_key=key)
        rows = db.tables[C.COMPARE_TABLE]
        self.assertEqual([rows[0]["site_x"], rows[0]["site_y"], rows[0]["site_z"]],
                         [None, None, None])
        self.assertEqual(rows[1]["site_x"], 9.0)

    def test_missing_site_signal_still_writes_our(self):
        db = FakeDB()
        corners = [[1, 2, 3], [4, 5, 6]]
        key = _seed(db, corners, site=None)
        stats = C.bind(db, sample_key=key)
        self.assertEqual(stats["inserted"], 2)
        rows = db.tables[C.COMPARE_TABLE]
        self.assertTrue(all(r["site_x"] is None for r in rows))
        self.assertEqual(rows[0]["our_x"], 1.0)

    def test_bind_is_idempotent(self):
        db = FakeDB()
        corners = [[1, 2, 3], [4, 5, 6]]
        key = _seed(db, corners, [[1, 2, 3], [4, 5, 6]])
        first = C.bind(db, sample_key=key)
        second = C.bind(db, sample_key=key)
        self.assertEqual(first["inserted"], 2)
        self.assertEqual(second["inserted"], 0)
        self.assertEqual(second["skipped"], 2)
        self.assertEqual(len(db.tables[C.COMPARE_TABLE]), 2)

    def test_rejects_unknown_signal_and_empty_corners(self):
        db = FakeDB()
        self.assertIn("不唯一或不存在", C.bind(db, sample_key="no-such")["error"])
        corners = []
        key = _seed(db, corners, None)
        self.assertIn("还没有角点结果", C.bind(db, sample_key=key)["error"])
        self.assertEqual(db.tables[C.COMPARE_TABLE], [])

    def test_site_point_alignment_by_corner_number(self):
        signal = {"坐标X1": 100, "坐标Y1": 101, "坐标Z1": 102,
                  "坐标X2": 200, "坐标Y2": 201, "坐标Z2": 202}
        self.assertEqual(C.site_point(signal, 1), [100.0, 101.0, 102.0])
        self.assertEqual(C.site_point(signal, 2), [200.0, 201.0, 202.0])
        self.assertEqual(C.site_point(signal, 3), [None, None, None])


if __name__ == "__main__":
    unittest.main()
