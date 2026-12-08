# -*- coding: utf-8 -*-
"""梅卡分组与DB200先到先存比对离线自测：不连数据库、不连工控机。

运行： python -m unittest tests.test_mech_db200_compare
"""
from __future__ import annotations

import unittest
from datetime import datetime, timedelta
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

    def test_dict_captured_at_iso(self):
        item = dict(photo_path="x.jpg", captured_at="2026-12-08 10:00:00.000")
        self.assertEqual(photo_time(item), datetime(2026, 12, 8, 10, 0, 0))


class FakeDB:
    """内存比对表：支持 insert/fetch/update，可被两个 upsert 共用。"""
    def __init__(self):
        self.rows = []
        self._next = 1
        self.our_rows = []
        self.db200 = []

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
            if "match_time BETWEEN" in where:
                lo, hi = params
                return [r for r in self.rows if lo <= r.get("match_time", "") <= hi]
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


def _our(pallet_id, photo_stamp, xyz):
    return dict(pallet_id=pallet_id,
                pick_photo_path=f"rgb_image_{photo_stamp}.jpg",
                pick_captured_at=datetime.strptime(photo_stamp[:15], "%Y%m%d_%H%M%S").strftime("%Y-%m-%d %H:%M:%S.%f"),
                pick_result_x=xyz[0], pick_result_y=xyz[1], pick_result_z=xyz[2])


def _db200(at, xyz):
    return dict(sample_key=at, received_at=at,
                拍照结果坐标X=xyz[0], 拍照结果坐标Y=xyz[1], 拍照结果坐标Z=xyz[2])


class UpsertTest(unittest.TestCase):
    def setUp(self):
        self.offset = M.OFFSET_S
        self.window = M.MATCH_WINDOW_S
        M.OFFSET_S = 420.0
        M.MATCH_WINDOW_S = 90.0

    def tearDown(self):
        M.OFFSET_S = self.offset
        M.MATCH_WINDOW_S = self.window

    def test_our_first_then_db200_updates(self):
        """本机先到写半条，DB200 后到补 site。"""
        db = FakeDB()
        # 照片 10:00:00 + 420s = 10:07:00；DB received_at 10:07:30（偏 6.5 分钟，在窗口内）
        db.our_rows = [_our(1, "20261208_100000_000", (100.0, 200.0, 300.0))]
        M.upsert_our(db)
        self.assertEqual(len(db.rows), 1)
        row = db.rows[0]
        self.assertEqual((row["our_x"], row["our_y"], row["our_z"]), (100.0, 200.0, 300.0))
        self.assertIsNone(row.get("site_x"))
        self.assertEqual(row["match_time"], "2026-12-08 10:07:00.000000")

        db.db200 = [_db200("2026-12-08 10:07:30.000", (105.0, 198.0, 302.0))]
        M.upsert_db200(db)
        self.assertEqual(len(db.rows), 1, "后到方应更新同一条，不新建")
        self.assertEqual((db.rows[0]["site_x"], db.rows[0]["site_y"], db.rows[0]["site_z"]),
                         (105.0, 198.0, 302.0))
        self.assertEqual(db.rows[0]["our_x"], 100.0, "补 site 不应覆盖 our")

    def test_db200_first_then_our_updates(self):
        """DB200 先到写半条，本机后到补 our。"""
        db = FakeDB()
        db.db200 = [_db200("2026-12-08 10:07:30.000", (105.0, 198.0, 302.0))]
        M.upsert_db200(db)
        self.assertEqual(len(db.rows), 1)
        self.assertIsNone(db.rows[0].get("our_x"))

        db.our_rows = [_our(2, "20261208_100000_000", (100.0, 200.0, 300.0))]
        M.upsert_our(db)
        self.assertEqual(len(db.rows), 1, "后到方应更新同一条")
        self.assertEqual((db.rows[0]["our_x"], db.rows[0]["our_y"], db.rows[0]["our_z"]),
                         (100.0, 200.0, 300.0))
        self.assertEqual(db.rows[0]["site_x"], 105.0, "补 our 不应覆盖 site")
        self.assertEqual(db.rows[0]["pallet_id"], 2)

    def test_repeated_trigger_does_not_duplicate(self):
        """重复触发（同一托盘算多次）不会写重、不会覆盖。"""
        db = FakeDB()
        db.our_rows = [_our(3, "20261208_100000_000", (100.0, 200.0, 300.0))]
        M.upsert_our(db)
        M.upsert_our(db)
        M.upsert_our(db)
        self.assertEqual(len(db.rows), 1, "重复触发应去重")
        self.assertEqual(db.rows[0]["our_x"], 100.0)

    def test_out_of_window_creates_separate_row(self):
        """偏差超出 6~8 分钟范围 → 不配对，各自建条。"""
        db = FakeDB()
        db.our_rows = [_our(4, "20261208_100000_000", (100.0, 200.0, 300.0))]
        M.upsert_our(db)
        # 照片换算后 10:07:00，DB 10:12:00 相差 300 秒，远超 90 秒窗口
        db.db200 = [_db200("2026-12-08 10:12:00.000", (1.0, 2.0, 3.0))]
        M.upsert_db200(db)
        self.assertEqual(len(db.rows), 2, "窗口外应各建一条，不强配")

    def test_site_uses_photo_result(self):
        row = _db200("2026-12-08 10:07:30.000", (1500.0, 6200.0, 1300.0))
        row.update(拍照位坐标X=1.0, 拍照位坐标Y=2.0, 拍照位坐标Z=3.0)
        self.assertEqual(M._site_pose(row), [1500.0, 6200.0, 1300.0])


if __name__ == "__main__":
    unittest.main()
