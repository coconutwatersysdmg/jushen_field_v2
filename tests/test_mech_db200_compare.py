# -*- coding: utf-8 -*-
"""梅卡分组与DB200配对的离线自测：不连数据库、不连工控机。

运行： python -m unittest tests.test_mech_db200_compare
"""
from __future__ import annotations

import unittest
from datetime import datetime
from pathlib import Path

from services.mech_photo_groups import group_photos, last_photos, photo_time
from services.mech_db200_compare import pair_records, _site_pose


class _Photo:
    def __init__(self, name):
        self.name = name


def _p(stamp):
    return _Photo(f"rgb_image_{stamp}.jpg")


class GroupPhotosTest(unittest.TestCase):
    def test_gap_splits_and_keeps_last(self):
        # 3张间隔10秒归一组，隔120秒再2张归第二组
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
        folder = sample / "QAA3024BB413C016-color"
        photos = sorted(folder.glob("rgb_image_*.jpg"))
        if not photos:
            self.skipTest("现场样本未拉取，跳过")
        self.assertEqual(len(group_photos(photos)), len(photos))

    def test_last_photos_helper(self):
        items = [_p("20261208_100000_000"), _p("20261208_100010_000")]
        self.assertEqual(last_photos(items, 60), [items[1]])

    def test_dict_captured_at_iso(self):
        item = dict(photo_path="x.jpg", captured_at="2026-12-08 10:00:00.000")
        self.assertEqual(photo_time(item), datetime(2026, 12, 8, 10, 0, 0))


def _group(stamp):
    return dict(
        last=dict(photo_path=f"{stamp}.jpg", timestamp=stamp),
        captured_at=datetime.strptime(stamp[:15], "%Y%m%d_%H%M%S"),
        group_no=1, stamp=stamp,
    )


def _db_row(key, at):
    return dict(sample_key=key, received_at=at,
                拍照位坐标X=1.0, 拍照位坐标Y=2.0, 拍照位坐标Z=3.0, 拍照位坐标R=0.0,
                拍照结果坐标X=100.0, 拍照结果坐标Y=200.0, 拍照结果坐标Z=300.0, 拍照结果坐标R=0.0)


class SitePoseTest(unittest.TestCase):
    def test_site_uses_photo_result_not_capture_pose(self):
        """现场确认：拍照结果坐标才是插取点，不是拍照位坐标。"""
        site = _site_pose(_db_row("A", "2026-12-08 10:03:10.000"))
        self.assertEqual(site, [100.0, 200.0, 300.0])


class PairRecordsTest(unittest.TestCase):
    def test_time_match(self):
        db = [_db_row("A", "2026-12-08 10:03:10.000"), _db_row("B", "2026-12-08 10:10:00.000")]
        pair = pair_records([_group("20261208_100000_000")], db, offset_s=180, window_s=60)[0]
        self.assertEqual(pair["pair_mode"], "time")
        self.assertEqual(pair["db"]["sample_key"], "A")
        self.assertEqual(pair["time_gap_s"], 10)

    def test_order_fallback(self):
        db = [_db_row("A", "2026-12-08 10:03:10.000")]
        pair = pair_records([_group("20261208_100000_000")], db, offset_s=0, window_s=10)[0]
        self.assertEqual(pair["pair_mode"], "order")
        self.assertEqual(pair["db"]["sample_key"], "A")
        self.assertIn("人工核对", pair["note"])

    def test_no_db_record(self):
        pair = pair_records([_group("20261208_100000_000")], [], offset_s=0, window_s=60)[0]
        self.assertIsNone(pair["db"])

    def test_one_db_record_used_once(self):
        db = [_db_row("A", "2026-12-08 10:03:10.000"), _db_row("B", "2026-12-08 10:10:00.000")]
        pairs = pair_records([_group("20261208_100000_000"), _group("20261208_101000_000")],
                             db, offset_s=180, window_s=60)
        keys = [p["db"]["sample_key"] for p in pairs]
        self.assertEqual(len(set(keys)), 2)


if __name__ == "__main__":
    unittest.main()
