# -*- coding: utf-8 -*-
"""梅卡信号驱动绑定的离线自测：不连数据库、不连工控机。

运行： python -m unittest tests.test_mech_db200_compare
"""
from __future__ import annotations

import unittest
from datetime import datetime
import sqlite3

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
    """Run actual lookup predicates and guarded updates against an in-memory store."""
    def __init__(self):
        self.conn = sqlite3.connect(":memory:")
        self.conn.row_factory = sqlite3.Row
        self.conn.create_function("SUBSTRING_INDEX", 3,
                                  lambda s, sep, n: s.rsplit(sep, 1)[-1] if s else s)
        points = ", ".join(f"{prefix}_{a} REAL" for prefix in
                           ("our", "site", "our_capture", "site_capture") for a in "xyz")
        self.conn.execute(f"CREATE TABLE {M.COMPARE_TABLE} (compare_id INTEGER PRIMARY KEY, "
                          "plc_sample_key TEXT UNIQUE, plc_photo_hash TEXT UNIQUE, "
                          f"run_id INTEGER, pallet_id INTEGER, photo_path TEXT, match_time TEXT, {points})")
        coords = ", ".join(f"{name}{a} REAL" for name in ("拍照位坐标", "拍照结果坐标") for a in "XYZR")
        self.conn.execute(f"CREATE TABLE {M.DB200_TABLE} (sample_key TEXT UNIQUE, received_at TEXT, {coords})")
        ours = ", ".join(f"pick_{name}_{a} REAL" for name in ("capture", "result") for a in "xyz")
        self.conn.execute(f"CREATE TABLE pallet_task (pallet_id INTEGER PRIMARY KEY, run_id INTEGER, "
                          f"pick_photo_path TEXT, {ours})")

    def _run_sql(self, sql, params=(), fetch=False):
        cur = self.conn.execute(sql.replace("%s", "?"), params)
        return [dict(row) for row in cur.fetchall()] if fetch else cur.lastrowid

    def insert(self, table, values):
        names = ",".join(values)
        marks = ",".join(["?"] * len(values))
        return self._run_sql(f"INSERT INTO {table} ({names}) VALUES ({marks})", tuple(values.values()))

    def fetch(self, table, where="", params=(), order="", limit=0):
        sql = f"SELECT * FROM {table}"
        if where:
            sql += " WHERE " + where
        if order:
            sql += " ORDER BY " + order
        if limit:
            sql += f" LIMIT {limit}"
        return self._run_sql(sql, params, fetch=True)


STAMP = "2026-12-09 11:22:33.456"
PHOTO_A = r"C:\line2\set_a\rgb.jpg"
PHOTO_B = r"C:\line2\set_b\rgb.jpg"


class BindTest(unittest.TestCase):
    def setUp(self):
        self.db = FakeDB()
        self.addCleanup(self.db.conn.close)

    def signal(self, key="s1", at=STAMP, site=(0, 6200, 1300, 75), capture=(-20, 300, 0, 90)):
        values = {"sample_key": key, "received_at": at}
        for prefix, pose in (("拍照结果坐标", site), ("拍照位坐标", capture)):
            values.update({prefix + a: v for a, v in zip("XYZR", pose)})
        self.db.insert(M.DB200_TABLE, values)

    def task(self, path=PHOTO_A, *, result=(None, None, None)):
        values = {"pallet_id": 7, "run_id": 9, "pick_photo_path": path}
        values.update({f"pick_result_{a}": v for a, v in zip("xyz", result)})
        values.update({f"pick_capture_{a}": v for a, v in zip("xyz", (0, -30, 88))})
        self.db.insert("pallet_task", values)

    def lookup(self, path, pallet=7):
        return M.lookup_photo_signal(self.db, photo_path=path, pallet_id=pallet)

    def test_persist_site_immediately_and_complete_same_row_from_lowercase_mysql_columns(self):
        self.signal()
        self.task()
        args = dict(sample_key="s1", pallet_id=7, photo_path=PHOTO_A)
        initial = M.bind_result(self.db, **args)
        self.assertEqual((initial["inserted"], initial["complete"]), (1, False))
        row = self.db.fetch(M.COMPARE_TABLE)[0]
        self.assertEqual(row["plc_sample_key"], "s1")
        self.assertEqual([row["our_" + a] for a in "xyz"], [None] * 3)
        self.assertEqual([row["site_" + a] for a in "xyz"], [0, 6200, 1300])
        self.assertEqual([row["our_capture_" + a] for a in "xyz"], [0, -30, 88])
        self.assertEqual([row["site_capture_" + a] for a in "xyz"], [-20, 300, 0])
        self.assertEqual(self.lookup(PHOTO_A)["拍照结果坐标R"], 75)

        self.db._run_sql("UPDATE pallet_task SET pick_result_x=0, pick_result_y=-18, pick_result_z=42")
        finished = M.bind_result(self.db, **args)
        self.assertEqual((finished["updated"], finished["complete"]), (1, True))
        self.assertEqual(M.bind_result(self.db, **args)["skipped"], 1)
        [after] = self.db.fetch(M.COMPARE_TABLE)
        self.assertEqual(row["compare_id"], after["compare_id"])
        self.assertEqual([after["our_" + a] for a in "xyz"], [0, -18, 42])

    def test_two_paths_same_basename_same_pallet_and_same_millisecond(self):
        self.signal()
        self.signal("s2", site=(14, 15, 16, 17), capture=(21, 22, 23, 24))
        self.task()
        M.bind_result(self.db, sample_key="s1", pallet_id=7, photo_path=PHOTO_A)
        self.db._run_sql("UPDATE pallet_task SET pick_photo_path=?, pick_result_x=50, "
                         "pick_result_y=52, pick_result_z=53", (PHOTO_B,))
        M.bind_result(self.db, sample_key="s2", pallet_id=7, photo_path=PHOTO_B)
        self.assertEqual(self.lookup(PHOTO_A.replace("\\", "/").upper())["sample_key"], "s1")
        raw = self.lookup(PHOTO_B)
        self.assertEqual(raw["sample_key"], "s2")
        self.assertEqual([raw["拍照位坐标" + a] for a in "XYZR"], [21, 22, 23, 24])
        self.assertEqual([raw["拍照结果坐标" + a] for a in "XYZR"], [14, 15, 16, 17])
        self.assertIsNone(self.lookup(PHOTO_A, pallet=8))
        self.assertIsNone(self.lookup(""))
        self.assertIsNone(self.lookup(r"C:\other\rgb.jpg"))

        old = M.bind_result(self.db, sample_key="s1", pallet_id=7, photo_path=PHOTO_A)
        self.assertFalse(old["complete"])
        self.assertIn("error", M.bind_result(self.db, sample_key="s1", pallet_id=7, photo_path=PHOTO_B))
        self.signal("s3")
        self.assertIn("error", M.bind_result(self.db, sample_key="s3", pallet_id=7, photo_path=PHOTO_A))
        rows = self.db.fetch(M.COMPARE_TABLE, order="compare_id")
        self.assertEqual(len(rows), 2)
        self.assertIsNone(rows[0]["our_x"])
        self.assertEqual(rows[1]["our_x"], 50)

    def test_missing_photo_or_unknown_signal_cannot_create_an_unmatched_row(self):
        self.signal()
        self.task("")
        self.assertIn("error", M.bind_result(self.db, sample_key="s1", pallet_id=7))
        self.assertIn("error", M.bind_result(self.db, sample_key="unknown", pallet_id=7, photo_path=PHOTO_A))
        self.assertEqual(self.db.fetch(M.COMPARE_TABLE), [])

    def test_unregistered_path_on_stale_callback_cannot_establish_a_binding(self):
        self.signal()
        self.task(path=PHOTO_B, result=(110, 220, 330))
        stats = M.bind_result(self.db, sample_key="s1", pallet_id=7, photo_path=PHOTO_A)
        self.assertIn("error", stats)
        self.assertIsNone(self.lookup(PHOTO_A))
        self.assertEqual(self.db.fetch(M.COMPARE_TABLE), [])

    def legacy(self, path=PHOTO_A, stamp=STAMP, **extra):
        values = dict(pallet_id=7, run_id=9, photo_path=path, match_time=stamp, **extra)
        return self.db.insert(M.COMPARE_TABLE, values)

    def test_uniquely_resolved_legacy_row_can_be_completed_without_duplication(self):
        self.signal()
        self.task(result=(82, 83, 84))
        old_id = self.legacy()
        self.assertEqual(self.lookup(PHOTO_A)["sample_key"], "s1")
        self.assertIsNone(self.db.fetch(M.COMPARE_TABLE)[0]["plc_sample_key"])
        self.assertEqual(M.bind_result(self.db, sample_key="s1", pallet_id=7)["updated"], 1)
        [row] = self.db.fetch(M.COMPARE_TABLE)
        self.assertEqual((row["compare_id"], row["plc_sample_key"], row["our_x"]), (old_id, "s1", 82))

    def test_legacy_time_matching_requires_unique_signal_and_unique_photo(self):
        self.task()
        self.signal()
        self.signal("s2")
        self.legacy()
        self.assertIsNone(self.lookup(PHOTO_A))
        self.assertIn("error", M.bind_result(self.db, sample_key="s1", pallet_id=7))
        self.db._run_sql(f"DELETE FROM {M.DB200_TABLE} WHERE sample_key=?", ("s2",))
        self.legacy(PHOTO_B)
        self.assertIsNone(self.lookup(PHOTO_A))
        self.assertIsNone(self.lookup(PHOTO_B))
        self.assertTrue(all(row["plc_sample_key"] is None for row in self.db.fetch(M.COMPARE_TABLE)))

    def test_missing_explicit_key_cannot_fall_back_to_a_different_signal_at_same_time(self):
        self.signal()
        self.legacy(plc_sample_key="missing")
        self.assertIsNone(self.lookup(PHOTO_A))

    def test_no_clock_offset_logic_left(self):
        for name in ("link_all", "upsert_our", "upsert_db200", "OFFSET_S", "SETTLE_S"):
            self.assertFalse(hasattr(M, name))


if __name__ == "__main__":
    unittest.main()
