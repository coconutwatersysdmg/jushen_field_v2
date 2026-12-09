# -*- coding: utf-8 -*-
"""梅卡信号驱动绑定的离线自测：不连数据库、不连工控机。

运行： python -m unittest tests.test_mech_db200_compare
"""
from __future__ import annotations

import unittest
from datetime import datetime
from pathlib import Path

from services import mech_db200_compare as M
from services.mech_photo_groups import group_photos, last_photos, photo_time


class _Photo:
    def __init__(self, name):
        self.name = name


def _p(stamp):
    return _Photo(f"rgb_image_{stamp}.jpg")


class GroupPhotosTest(unittest.TestCase):
    def test_gap_splits_and_keeps_last(self):
        items = [_p("20261208_100000_000"), _p("20261208_100010_000"),
                 _p("20261208_100020_000"), _p("20261208_100220_000"),
                 _p("20261208_100230_000")]
        groups = group_photos(items, gap_s=60)
        self.assertEqual(len(groups), 2)
        self.assertEqual([len(g["photos"]) for g in groups], [3, 2])
        self.assertEqual(groups[0]["last"].name, "rgb_image_20261208_100020_000.jpg")

    def test_exactly_60s_is_new_group(self):
        items = [_p("20261208_100000_000"), _p("20261208_100100_000")]
        self.assertEqual(len(group_photos(items, gap_s=60)), 2)

    def test_last_photos_helper(self):
        items = [_p("20261208_100000_000"), _p("20261208_100010_000")]
        self.assertEqual(last_photos(items, 60), [items[1]])

    def test_photo_time_only_reads_color_stamp(self):
        self.assertEqual(photo_time("rgb_image_20261208_100000_123.jpg"),
                         datetime(2026, 12, 8, 10, 0, 0, 123000))


class FakeDB:
    def __init__(self):
        self.rows: list[dict] = []
        self.db200: dict[str, dict] = {}
        self.pallets: dict[int, dict] = {}
        self._next = 1

    def insert(self, table, values):
        row = dict(values)
        row["compare_id"] = self._next
        self._next += 1
        self.rows.append(row)
        return row["compare_id"]

    def fetch(self, table, where="", params=(), order="", limit=0):
        if table == M.COMPARE_TABLE:
            return list(self.rows)
        if table == "pallet_task" and params:
            row = self.pallets.get(int(params[0]))
            return [dict(row)] if row else []
        return []

    def _run_sql(self, sql, params=None, fetch=False):
        if "plc_db200_fork_send" in sql and params:
            row = self.db200.get(str(params[0]))
            return [dict(row)] if row else []
        return []


def _signal(key, at, site=(1500., 6200., 1300.), capture=(-20., 300., 1800.)):
    return dict(sample_key=key, received_at=at,
                **{f"拍照结果坐标{a}": site[i] for i, a in enumerate("XYZ")},
                **{f"拍照位坐标{a}": capture[i] for i, a in enumerate("XYZ")},
                **{"拍照位坐标R": 90.})


class BindTest(unittest.TestCase):
    def test_bind_writes_both_sides_without_offset(self):
        db = FakeDB()
        stats = M.bind(db, sample_key="sig-1", received_at="2026-12-09 10:00:00.000",
                       run_id=7, pallet_id=3, photo_path="rgb_image_20261209_095500_000.jpg",
                       our_xyz=(1502., 6199., 1301.), site_xyz=(1500., 6200., 1300.),
                       our_capture_xyz=(-19., 301., 1799.),
                       site_capture_xyz=(-20., 300., 1800.))
        self.assertEqual(stats["inserted"], 1)
        row = db.rows[0]
        self.assertEqual(row["match_time"], "2026-12-09 10:00:00.000")
        self.assertEqual([row[f"our_{a}"] for a in "xyz"], [1502., 6199., 1301.])
        self.assertEqual([row[f"site_{a}"] for a in "xyz"], [1500., 6200., 1300.])
        self.assertEqual([row[f"our_capture_{a}"] for a in "xyz"], [-19., 301., 1799.])
        self.assertEqual([row[f"site_capture_{a}"] for a in "xyz"], [-20., 300., 1800.])
        self.assertNotIn("time_gap_s", row)
        self.assertNotIn("sample_key", row)
        self.assertNotIn("our_capture_r", row)
        self.assertNotIn("site_capture_r", row)

    def test_bind_allows_missing_capture_side(self):
        db = FakeDB()
        M.bind(db, sample_key="sig-1", received_at="2026-12-09 10:00:00.000",
               our_xyz=(1., 2., 3.), site_xyz=(1., 2., 3.))
        row = db.rows[0]
        self.assertEqual([row[f"our_capture_{a}"] for a in "xyz"], [None, None, None])
        self.assertEqual([row[f"site_capture_{a}"] for a in "xyz"], [None, None, None])

    def test_same_received_at_is_not_written_twice(self):
        db = FakeDB()
        kw = dict(sample_key="sig-1", received_at="2026-12-09 10:00:00.000",
                  our_xyz=(1., 2., 3.), site_xyz=(1., 2., 3.))
        M.bind(db, **kw)
        stats = M.bind(db, **dict(kw, sample_key="sig-2"))
        self.assertEqual(stats["skipped"], 1)
        self.assertEqual(len(db.rows), 1)

    def test_bind_result_writes_both_capture_and_pick(self):
        db = FakeDB()
        db.db200["sig-9"] = _signal("sig-9", "2026-12-09 11:22:33.456")
        db.pallets[12] = dict(pallet_id=12, run_id=8,
                              pick_photo_path="rgb_image_20261209_111100_000.jpg",
                              **{f"pick_result_{a}": 100. + i for i, a in enumerate("XYZ")},
                              **{f"pick_capture_{a.lower()}": 10. + i for i, a in enumerate("XYZ")})
        stats = M.bind_result(db, sample_key="sig-9", pallet_id=12)
        self.assertEqual(stats["inserted"], 1)
        row = db.rows[0]
        # 插取点取拍照结果坐标，不是拍照位坐标
        self.assertEqual([row[f"site_{a}"] for a in "xyz"], [1500., 6200., 1300.])
        # 拍照位取拍照位坐标，本机侧取 flange_pose 换算的 pick_capture
        self.assertEqual([row[f"site_capture_{a}"] for a in "xyz"], [-20., 300., 1800.])
        self.assertEqual([row[f"our_capture_{a}"] for a in "xyz"], [10., 11., 12.])
        self.assertEqual(row["pallet_id"], 12)
        self.assertEqual(row["run_id"], 8)

    def test_bind_result_capture_can_be_empty(self):
        db = FakeDB()
        db.db200["sig-9"] = _signal("sig-9", "2026-12-09 11:22:33.456")
        db.pallets[12] = dict(pallet_id=12, run_id=8,
                              **{f"pick_result_{a}": 100. + i for i, a in enumerate("XYZ")})
        stats = M.bind_result(db, sample_key="sig-9", pallet_id=12)
        self.assertEqual(stats["inserted"], 1)
        self.assertEqual([db.rows[0][f"our_capture_{a}"] for a in "xyz"], [None, None, None])
        self.assertEqual([db.rows[0][f"site_capture_{a}"] for a in "xyz"], [-20., 300., 1800.])

    def test_bind_result_waits_for_our_coordinates(self):
        db = FakeDB()
        db.db200["sig-9"] = _signal("sig-9", "2026-12-09 11:22:33.456")
        db.pallets[12] = dict(pallet_id=12, run_id=8, pick_result_x=None,
                              pick_result_y=None, pick_result_z=None)
        stats = M.bind_result(db, sample_key="sig-9", pallet_id=12)
        self.assertEqual(stats["inserted"], 0)
        self.assertEqual(db.rows, [])

    def test_no_clock_offset_logic_left(self):
        for name in ("link_all", "upsert_our", "upsert_db200", "OFFSET_S", "SETTLE_S"):
            self.assertFalse(hasattr(M, name), f"{name} 已删除，不应再出现")


if __name__ == "__main__":
    unittest.main()
