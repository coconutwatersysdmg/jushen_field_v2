"""Offline replay of the field archive against isolated local source directories."""
import contextlib
import io
import json
import os
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from scripts.camera_sync_core import mark_prime_pending, prime_source, pull_latest_group, reserve_manual_image
from services.vehicle_archive import ArchiveWorker, archive_camera_capture, archive_run_dir


class Db:
    def __init__(self):
        self.rows = {1: dict(run_id=1, vehicle_serial=128, start_time="2026-12-09 23:57:01")}
        self.saved = []

    def fetch(self, table, *, where, params, limit=0, order=""):
        if table == "vehicle_run":
            return [self.rows[params[0]]]
        return []

    def sync_capture_archive(self, **data):
        self.saved.append(data)


def file(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(value)
    return path


def seed_mech(share, stamp):
    return [file(share / "day" / directory / (name + stamp + suffix), name)
            for directory, name, suffix in (("S-color", "rgb_image_", ".jpg"), ("S-depth", "depth_image_", ".png"),
                                            ("S-flange_pose", "flange_pose_", ".json"), ("properties", "property_", ".json"))]


class VehicleArchiveTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base = Path(self.temp.name)
        self.root, self.stage, self.share = (self.base / name for name in ("data", "staging", "share"))
        self.share.mkdir()
        self.db = Db()

    def test_day_duplicate_and_pending(self):
        day = archive_run_dir(self.db, 1, self.root)
        self.assertEqual(day.name, "2026_12_09+128")
        self.db.rows[1]["start_time"] = "2026-12-10 00:05:03"
        self.assertEqual(archive_run_dir(self.db, 1, self.root), day)
        self.db.rows[2] = dict(run_id=2, vehicle_serial=None, start_time="2026-12-09 19:00:00")
        self.assertIsNone(archive_run_dir(self.db, 2, self.root))
        self.db.rows[2]["vehicle_serial"] = 128
        self.assertEqual(archive_run_dir(self.db, 2, self.root).name, day.name + "__run_2")

    def test_mech_frozen_selection_excess_rejected(self):
        prime_source(self.share, self.stage, "mech")
        def pull(key):
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                pull_latest_group(host="", user="", password="", source=str(self.share),
                                  dest=self.stage, stable_s=0, request_id=key)
            return buf.getvalue()
        a, b, c = ("20261209_100000_001", "20261209_100015_001", "20261209_100025_001")
        seed_mech(self.share, a)
        self.assertIn("GROUP_READY:" + a, pull("first"))
        seed_mech(self.share, b)
        seed_mech(self.share, c)
        self.assertIn("AMBIGUOUS_CAPTURE:", pull("second"))
        self.assertIn("GROUP_READY:" + a, pull("first"))
        self.assertIn("NO_NEW_GROUP:", pull("third").replace("NO_NEW_GROUP：", "NO_NEW_GROUP:"))

    def test_stop_finishes_current_file_and_retry_uses_only_original_group(self):
        from scripts.camera_sync_core import reserved_files
        prime_source(self.share, self.stage, "mech")
        first = seed_mech(self.share, "20261209_110000_001")
        marker = self.base / 'pause'
        copy = shutil.copy2
        def finish_first(*args):
            result = copy(*args)
            marker.touch()
            return result
        def pull():
            pull_latest_group(host="", user="", password="", source=str(self.share),
                              dest=self.stage, stable_s=0, request_id="plc-A")
        with patch.dict(os.environ, {'JUSHEN_CAPTURE_PAUSE_FILE': str(marker)}), patch(
                "scripts.camera_sync_core.shutil.copy2", side_effect=finish_first):
            pull()
        self.assertEqual(sum((self.stage / p.relative_to(self.share)).is_file() for p in first), 1)
        self.assertEqual(reserved_files(self.share, self.stage, 'plc-A'), [str(first[0].relative_to(self.share))])
        second = seed_mech(self.share, "20261209_120000_001")
        pull()
        self.assertTrue(all((self.stage / p.relative_to(self.share)).is_file() for p in first))
        self.assertTrue(all(not (self.stage / p.relative_to(self.share)).exists() for p in second))
        self.assertEqual(reserved_files(self.share, self.stage, 'unseen-event'), [])

    def test_restart_baseline_manual_reservation_and_quarantine(self):
        stage = self.root / "_接收" / "mech"
        prime_source(self.share, stage, "mech")
        stamps = [f"20261209_1000{s:02d}_000" for s in (0, 10, 20, 30, 40)]
        seed_mech(self.share, stamps[0])
        mark_prime_pending(self.share, stage)
        prime_source(self.share, stage, "mech")
        manual = seed_mech(self.share, stamps[1])
        reserve_manual_image(self.share, stage, manual[0])
        seed_mech(self.share, stamps[2])
        def fetch(key):
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                pull_latest_group(host="", user="", password="", source=str(self.share), dest=stage,
                                  request_id=key, stable_s=0)
            return buf.getvalue()
        self.assertIn("GROUP_READY:" + stamps[2], fetch("automatic"))
        seed_mech(self.share, stamps[3])
        seed_mech(self.share, stamps[4])
        self.assertIn("AMBIGUOUS_CAPTURE:", fetch("overlap"))
        worker = ArchiveWorker(self.db, root=self.root)
        with patch("services.vehicle_archive.CAMERA_MECH_SHARE", str(self.share)):
            for _ in range(2):
                worker.sync_once(force=True)
        pending = self.root / "_待核对" / "mech"
        self.assertEqual(len(list(pending.rglob("rgb_image*"))), 2)
        self.assertFalse(self.db.saved)

    def test_hik_late_file_and_atomic_claim(self):
        source = self.share
        stamp = "20261209_235701"
        first = file(source / "20261209" / "intensity" / (stamp + "_003.png"), "A")
        local = file(self.stage / first.relative_to(source), "A")
        kwargs = dict(run_id=1, device="hik", event_key="angle7", stamp=stamp, files=[local],
                      stage_root=self.stage, source_root=source, corner_no=7, root=self.root)
        mapping = archive_camera_capture(self.db, **kwargs)
        expected = self.root / "2026_12_09+128" / "hik" / "P07"
        self.assertEqual(mapping[str(local.resolve())], expected / first.relative_to(source))
        self.assertTrue(mapping[str(local.resolve())].is_file())
        kwargs["corner_no"] = 8
        with self.assertRaisesRegex(ValueError, "领取"):
            archive_camera_capture(self.db, **kwargs)
        worker = ArchiveWorker(self.db, root=self.root)
        for _ in range(2):
            worker.sync_once(force=True)
        late = file(source / "20261209" / "PLY" / "20261209_235706.ply", "ply")
        worker.pause()
        worker.sync_once(force=True)
        self.assertFalse((expected / late.relative_to(source)).exists())
        with patch("services.vehicle_archive.CAMERA_HIK_DIR", self.stage), \
             patch("services.vehicle_archive.CAMERA_MECH_DIR", self.stage / "mech"), \
             patch("services.vehicle_archive._source_root", return_value=source):
            worker.resume()
            for thread in worker._prime_threads:
                thread.join(2)
        for _ in range(3):
            worker.sync_once(force=True)
        self.assertEqual((expected / late.relative_to(source)).read_text(), "ply")
        self.assertEqual(self.db.saved[-1]["archive_status"], "complete")
        self.assertEqual(str(self.db.saved[-1]["captured_at"]), "2026-12-09 23:57:01.003000")

    def test_pending_pallet_then_promote_and_resume_full_round(self):
        self.db.rows[1]["vehicle_serial"] = None
        day = self.share / "托盘01"
        stamp = "20261209_235702_111"
        primary = seed_mech(day, stamp)[0]
        local = file(self.stage / primary.relative_to(self.share), "rgb_image_")
        extra = file(day / "day" / "inspect" / ("audit_" + stamp + ".csv"), "vendor")
        kwargs = dict(run_id=1, device="mech", event_key="fork1", stamp=stamp, files=[local],
                      stage_root=self.stage, source_root=self.share, pallet_seq=1, root=self.root)
        self.assertEqual(archive_camera_capture(self.db, **kwargs)[str(local.resolve())], local)
        self.db.rows[1]["vehicle_serial"] = 128
        worker = ArchiveWorker(self.db, root=self.root)
        for _ in range(3):
            worker.sync_once(force=True)
        dest = self.root / "2026_12_09+128" / "mech" / "托盘01"
        self.assertEqual((dest / extra.relative_to(self.share)).read_text(), "vendor")
        self.assertTrue(local.is_file())
        self.assertEqual(self.db.saved[-1]["archive_status"], "complete")
        marker = json.loads((dest.parents[1] / "车次记录.json").read_text(encoding="utf-8"))
        self.assertEqual(marker["vehicle_serial"], 128)
        self.assertIn("海康角点结果", marker)

    def test_arbitrary_named_round_mirrors_empty_folder_and_untagged_sidecar(self):
        source = self.share / "20261209" / "A班第七包"
        stamp = "20261209_180000_001"
        primary = seed_mech(source, stamp)[0]
        sidecar = file(source / "metadata" / "vendor.ini", "[capture]")
        (source / "original_empty").mkdir()
        local = file(self.stage / primary.relative_to(self.share), "rgb_image_")
        archive_camera_capture(self.db, run_id=1, device="mech", event_key="fork7", stamp=stamp,
                               files=[local], stage_root=self.stage, source_root=self.share,
                               pallet_seq=7, root=self.root)
        for _ in range(3):
            ArchiveWorker(self.db, root=self.root).sync_once(force=True)
        dest = self.root / "2026_12_09+128" / "mech" / "托盘07"
        self.assertEqual((dest / sidecar.relative_to(self.share)).read_text(), "[capture]")
        self.assertTrue((dest / (source / "original_empty").relative_to(self.share)).is_dir())

    def test_manual_standalone_uses_selected_pallet_and_preserves_other_photos(self):
        image = file(self.share / "result.jpg", "place")
        file(self.share / "other.jpg", "other")
        paths = archive_camera_capture(self.db, run_id=1, device="mech", event_key="manual-1",
                                       stamp="result", files=[image], stage_root=self.share,
                                       source_root=self.share, pallet_seq=1, phase="place", root=self.root)
        dest = self.root / "2026_12_09+128" / "mech" / "托盘01" / "放置后监测"
        self.assertEqual(paths[str(image)], dest / image.name)
        ArchiveWorker(self.db, root=self.root).sync_once(force=True)
        self.assertFalse((dest / "other.jpg").exists())


if __name__ == "__main__":
    unittest.main()
