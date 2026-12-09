# -*- coding: utf-8 -*-
"""海康本机角点 ↔ DB200 拍照结果坐标对比：离线自测（不连库、不连 PLC）。"""
from __future__ import annotations

import unittest

from services import hik_db200_compare as C


class FakeDB:
    def __init__(self):
        self.tables = {C.COMPARE_TABLE: [], C.PHOTO_TABLE: []}

    def fetch(self, table, where="", params=(), order="", limit=0):
        rows = list(self.tables.get(table, []))
        if where == "sample_key=%s":
            rows = [r for r in rows if str(r.get("sample_key")) == str(params[0])]
        elif where == "photo_id=%s":
            rows = [r for r in rows if r.get("photo_id") == params[0]]
        return rows[:limit] if limit else rows

    def insert(self, table, values):
        rows = self.tables.setdefault(table, [])
        primary = "compare_id" if table == C.COMPARE_TABLE else "photo_id"
        row = dict(values)
        row[primary] = len(rows) + 1
        rows.append(row)
        return row[primary]

    def update(self, table, key, value, fields):
        for row in self.tables.get(table, []):
            if row.get(key) == value:
                row.update(fields)
                return 1
        return 0


def _photo(key="hik-1", *, photo_id=11, run_id=7, corner_no=1, site=(4001, 5001, 6001)):
    row = dict(sample_key=key, photo_id=photo_id, run_id=run_id, corner_no=corner_no,
               photo_path=r"D:\hik\20261209\intensity\P1.png",
               captured_at="2026-12-09 16:10:20.120")
    for axis, value in zip("xyz", site):
        row[f"site_result_{axis}"] = value
    return row


class BindTests(unittest.TestCase):
    def test_site_result_first_then_algorithm_fills_same_row(self):
        db = FakeDB()
        db.tables[C.PHOTO_TABLE].append(_photo(site=(4001, 5001, 6001)))
        first = C.bind(db, sample_key="hik-1", run_id=7, corner_no=1, photo_id=11,
                       photo_path=r"D:\hik\20261209\intensity\P1.png",
                       match_time="2026-12-09 16:10:20.120", site_xyz=(4001, 5001, 6001))
        self.assertEqual(first["inserted"], 1)
        self.assertFalse(first["complete"])
        second = C.bind_result(db, photo_id=11, our_xyz=(4000, 5000, 6000))
        self.assertEqual(second["updated"], 1)
        self.assertTrue(second["complete"])
        rows = db.tables[C.COMPARE_TABLE]
        self.assertEqual(len(rows), 1)
        self.assertEqual([rows[0][f"site_{a}"] for a in "xyz"], [4001.0, 5001.0, 6001.0])
        self.assertEqual([rows[0][f"our_{a}"] for a in "xyz"], [4000.0, 5000.0, 6000.0])
        self.assertEqual(rows[0]["match_time"], "2026-12-09 16:10:20.120")

    def test_bind_result_follows_photo_identity_not_latest_row(self):
        db = FakeDB()
        db.tables[C.PHOTO_TABLE].append(_photo("hik-a", photo_id=11, corner_no=1))
        db.tables[C.PHOTO_TABLE].append(_photo("hik-b", photo_id=12, corner_no=2, site=(4102, 5102, 6102)))
        C.bind(db, sample_key="hik-a", run_id=7, corner_no=1, photo_id=11,
               photo_path=_photo()["photo_path"], site_xyz=(4001, 5001, 6001))
        C.bind(db, sample_key="hik-b", run_id=7, corner_no=2, photo_id=12,
               photo_path=_photo()["photo_path"], site_xyz=(4102, 5102, 6102))
        stats = C.bind_result(db, photo_id=12, our_xyz=(4100, 5100, 6100))
        self.assertEqual(stats["updated"], 1)
        rows = db.tables[C.COMPARE_TABLE]
        self.assertEqual([r["corner_no"] for r in rows], [1, 2])
        self.assertEqual(rows[1]["our_x"], 4100.0)
        self.assertIsNone(rows[0]["our_x"])

    def test_rebind_is_idempotent(self):
        db = FakeDB()
        args = dict(sample_key="hik-1", run_id=7, corner_no=1, photo_id=11,
                    site_xyz=(4001, 5001, 6001))
        self.assertEqual(C.bind(db, **args)["inserted"], 1)
        again = C.bind(db, **args)
        self.assertEqual((again["inserted"], again["updated"], again["skipped"]), (0, 0, 1))
        self.assertEqual(len(db.tables[C.COMPARE_TABLE]), 1)

    def test_identity_conflict_is_rejected(self):
        db = FakeDB()
        C.bind(db, sample_key="hik-1", run_id=7, corner_no=1, photo_id=11,
               site_xyz=(4001, 5001, 6001))
        conflict = C.bind(db, sample_key="hik-1", run_id=8, corner_no=2, photo_id=12)
        self.assertIn("关联其他车次", conflict["error"])
        self.assertEqual(len(db.tables[C.COMPARE_TABLE]), 1)
        self.assertIsNone(db.tables[C.COMPARE_TABLE][0]["our_x"])

    def test_missing_signal_or_zero_site_is_not_wrongly_bound(self):
        db = FakeDB()
        self.assertIn("缺少 sample_key", C.bind(db, sample_key="")["error"])
        db.tables[C.PHOTO_TABLE].append(_photo(key="", site=(0, 0, 0)))
        error = C.bind_result(db, photo_id=11, our_xyz=(1, 2, 3))["error"]
        self.assertIn("尚未绑定", error)
        self.assertEqual(db.tables[C.COMPARE_TABLE], [])
        C.bind(db, sample_key="hik-zero", site_xyz=(0, 0, 0))
        row = db.tables[C.COMPARE_TABLE][0]
        self.assertIsNone(row.get("site_x"))

    def test_site_point_alignment_with_corner_number(self):
        db = FakeDB()
        for no in (1, 4, 8):
            C.bind(db, sample_key=f"hik-{no}", run_id=7, corner_no=no, photo_id=no,
                   site_xyz=(no * 100, no * 100 + 1, no * 100 + 2))
        rows = db.tables[C.COMPARE_TABLE]
        self.assertEqual([r["corner_no"] for r in rows], [1, 4, 8])
        self.assertEqual([r["site_z"] for r in rows], [102.0, 402.0, 802.0])


if __name__ == "__main__":
    unittest.main()
