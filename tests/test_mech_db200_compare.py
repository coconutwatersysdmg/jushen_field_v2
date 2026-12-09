# -*- coding: utf-8 -*-
"""梅卡分组与 PLC 信号前驱配对离线自测：不连数据库、不连工控机。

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
        self.assertEqual(groups[1]["last"].name, "rgb_image_20261208_100230_000.jpg")

    def test_exactly_60s_is_new_group(self):
        items = [_p("20261208_100000_000"), _p("20261208_100100_000")]
        self.assertEqual(len(group_photos(items, gap_s=60)), 2)

    def test_sample_all_separate(self):
        sample = Path(__file__).resolve().parents[2] / "jushen_field_data" / "mech" / "2026-12-08"
        photos = sorted((sample / "QAA3024BB413C016-color").glob("rgb_image_*.jpg"))
        if not photos:
            self.skipTest("现场样本未拉取，跳过")
        self.assertEqual(len(group_photos(photos)), len(photos))

    def test_last_photos_helper(self):
        items = [_p("20261208_100000_000"), _p("20261208_100010_000")]
        self.assertEqual(last_photos(items, 60), [items[1]])

    def test_photo_time_only_reads_color_stamp(self):
        # 配对侧传的是纯文件名字符串，只认 color 文件名时间戳
        self.assertEqual(photo_time("rgb_image_20261208_100000_123.jpg"),
                         datetime(2026, 12, 8, 10, 0, 0, 123000))

    def test_timeline_ignores_local_captured_at(self):
        """pallet_task 的本机 captured_at 不能污染配对，只认 color 文件名时间。"""
        db = FakeDB()
        db.our_rows = [_our(9, "20261208_100000_123", (100., 200., 300.))]
        db.our_rows[0]["pick_captured_at"] = "2026-12-08 11:00:00.000"
        db.db200 = [_db200("2026-12-08 10:07:30.000", (105., 198., 302.))]
        M.link_all(db, now=NOW)
        self.assertEqual(db.rows[0]["pallet_id"], 9)
        # 残差是按文件名 10:00:00 算的 30 秒，不是按本机 11:00 算的负数
        self.assertNotIn("time_gap_s", db.rows[0])


class FakeDB:
    def __init__(self):
        self.rows: list[dict] = []
        self._next = 1
        self.our_rows: list[dict] = []
        self.db200: list[dict] = []

    def insert(self, table, values):
        row = dict(values)
        row["compare_id"] = self._next
        self._next += 1
        self.rows.append(row)
        return row["compare_id"]

    def fetch(self, table, where="", params=(), order="", limit=0):
        if table == "pallet_task":
            return list(self.our_rows)
        if table == M.COMPARE_TABLE:
            return list(self.rows)
        return []

    def update(self, table, key_col, key_value, values):
        for row in self.rows:
            if row["compare_id"] == key_value:
                row.update(values)
                return

    def _run_sql(self, sql, params=None, fetch=False):
        if fetch and M.DB200_TABLE in sql:
            return list(self.db200)
        return 1


def _our(pallet_id, photo_stamp, xyz, run_id=7):
    return dict(pallet_id=pallet_id, run_id=run_id,
                pick_photo_path=f"rgb_image_{photo_stamp}.jpg",
                pick_result_x=xyz[0], pick_result_y=xyz[1], pick_result_z=xyz[2])


def _db200(at, xyz):
    return dict(sample_key=at, received_at=at,
                拍照结果坐标X=xyz[0], 拍照结果坐标Y=xyz[1], 拍照结果坐标Z=xyz[2])


# 本机 10:07:30 − 偏差420s = 梅卡工控机 10:00:30
NOW = datetime(2026, 12, 8, 10, 8, 0)


class PredecessorLinkTest(unittest.TestCase):
    def test_signal_pairs_last_photo_before_it(self):
        db = FakeDB()
        db.our_rows = [_our(1, "20261208_095800_000", (90., 190., 290.)),
                       _our(2, "20261208_100000_123", (100., 200., 300.))]
        db.db200 = [_db200("2026-12-08 10:07:30.000", (105., 198., 302.))]
        stats = M.link_all(db, now=NOW)
        self.assertEqual(stats["inserted"], 1)
        row = db.rows[0]
        self.assertEqual(row["pallet_id"], 2, "应取信号前最后一张照片的托盘")
        self.assertEqual((row["our_x"], row["our_y"], row["our_z"]), (100., 200., 300.))
        self.assertEqual((row["site_x"], row["site_y"], row["site_z"]), (105., 198., 302.))
        self.assertEqual(row["match_time"], "2026-12-08 10:07:30.000000")
        self.assertEqual(row["photo_path"], "rgb_image_20261208_100000_123.jpg")

    def test_photo_after_signal_not_used(self):
        db = FakeDB()
        db.our_rows = [_our(3, "20261208_100000_123", (100., 200., 300.)),
                       _our(4, "20261208_100200_000", (110., 210., 310.))]
        db.db200 = [_db200("2026-12-08 10:07:30.000", (105., 198., 302.))]
        M.link_all(db, now=NOW)
        self.assertEqual(db.rows[0]["pallet_id"], 3, "10:02 的照片在信号之后，不能配")

    def test_one_pallet_only_one_signal(self):
        db = FakeDB()
        db.our_rows = [_our(5, "20261208_100000_123", (100., 200., 300.))]
        db.db200 = [_db200("2026-12-08 10:07:30.000", (105., 198., 302.)),
                    _db200("2026-12-08 10:07:36.000", (106., 199., 303.))]
        stats = M.link_all(db, now=NOW)
        self.assertEqual(stats["inserted"], 1)
        self.assertEqual(stats["pending"], 1)
        self.assertEqual(db.rows[0]["match_time"], "2026-12-08 10:07:30.000000")

    def test_recent_signal_waits_for_photo(self):
        db = FakeDB()
        db.our_rows = [_our(6, "20261208_100000_123", (100., 200., 300.))]
        db.db200 = [_db200("2026-12-08 10:07:58.000", (105., 198., 302.))]
        soon = datetime(2026, 12, 8, 10, 8, 0)  # 距信号仅 2 秒
        self.assertEqual(M.link_all(db, now=soon)["pending"], 1)
        self.assertEqual(len(db.rows), 0)
        late = datetime(2026, 12, 8, 10, 8, 12)  # 距信号 14 秒
        self.assertEqual(M.link_all(db, now=late)["inserted"], 1)
        self.assertEqual(len(db.rows), 1)

    def test_repeated_trigger_does_not_duplicate(self):
        db = FakeDB()
        db.our_rows = [_our(7, "20261208_100000_123", (100., 200., 300.))]
        db.db200 = [_db200("2026-12-08 10:07:30.000", (105., 198., 302.))]
        M.link_all(db, now=NOW)
        M.link_all(db, now=NOW)
        M.link_all(db, now=NOW)
        self.assertEqual(len(db.rows), 1)

    def test_site_uses_photo_result(self):
        row = _db200("2026-12-08 10:07:30.000", (1500., 6200., 1300.))
        row.update(拍照位坐标X=1., 拍照位坐标Y=2., 拍照位坐标Z=3.)
        self.assertEqual(M._site_pose(row), [1500., 6200., 1300.])

    def test_default_offset_uses_measured_7_minutes(self):
        self.assertEqual(M.OFFSET_S, 420.0)


if __name__ == "__main__":
    unittest.main()
