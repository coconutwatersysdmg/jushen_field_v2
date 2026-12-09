# -*- coding: utf-8 -*-
"""雷达 PLC 信号触发拉取→算完绑定的界面线程链路测试（不连库、不连工控机）。"""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
from datetime import datetime
from unittest.mock import patch

from PySide6.QtWidgets import QApplication

import lidar_monitor as module
from services import lidar_runtime

APP = None


def setUpModule():
    global APP
    APP = QApplication.instance() or QApplication([])


class FakeDB:
    def __init__(self):
        self.link_rows = []
        self.fail = False

    def fetch(self, table, where="", params=(), order="", limit=0):
        if table != "radar_db200_link":
            return []
        rows = list(self.link_rows)
        if where and "sample_key" in where:
            rows = [r for r in rows if str(r.get("sample_key")) == str(params[0])]
        return rows[:limit] if limit else rows

    def insert(self, table, values):
        if self.fail:
            raise RuntimeError("boom")
        self.link_rows.append(dict(values))


class RadarSignalFlowTests(unittest.TestCase):
    def setUp(self):
        self.db = FakeDB()
        self.monitor = module.LidarMonitor(self.db)
        self.patched = []

    def tearDown(self):
        for p in reversed(self.patched):
            p.stop()
        self.monitor.stop()

    def _no_fetch(self):
        p = patch.object(self.monitor, '_pump_radar_signals')
        mock = p.start()
        self.patched.append(p)
        return mock

    def test_signal_queue_dedups_and_serializes(self):
        self._no_fetch()
        # sig-1 已在处理中；重复信号和队列里已有的都不应再入队，sig-2 正常排队
        self.monitor._radar_active_key = "sig-1"
        self.monitor.on_plc_radar_signal("sig-1", datetime(2026, 12, 9, 16, 11, 0))
        self.monitor.on_plc_radar_signal("sig-2", datetime(2026, 12, 9, 16, 12, 0))
        self.monitor.on_plc_radar_signal("sig-2", datetime(2026, 12, 9, 16, 12, 0))
        APP.processEvents()
        self.assertEqual([k for k, _ in self.monitor._radar_signal_queue], ["sig-2"])

    def test_empty_pull_releases_active_and_pumps_next(self):
        pump = self._no_fetch()
        self.monitor.on_plc_radar_signal("sig-1", datetime(2026, 12, 9, 16, 11, 0))
        self.monitor.on_plc_radar_signal("sig-2", datetime(2026, 12, 9, 16, 12, 0))
        APP.processEvents()
        # 模拟手工占用 sig-1（跳过列表里已有），验证无文件跳过只放行下一辆
        self.monitor._radar_signal_queue.clear()
        self.monitor._radar_signal_queue.append(("sig-2", "2026-12-09 16:12:00.000000"))
        self.monitor._on_radar_fetched("sig-1", pulled=False)
        self.assertEqual(self.monitor._radar_active_key, None)
        self.assertTrue(pump.called)

    def test_signal_mode_blocks_stale_pcd_until_pulled(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace
        from lidar.file_intake import StablePcdIntake

        self.monitor._intake = StablePcdIntake(stable_seconds=0)
        self.monitor.radar_signal_mode = True
        submitted = []
        self.monitor._submit = lambda path, **kw: submitted.append(path)
        with TemporaryDirectory() as folder:
            p = patch.object(module, 'MONITOR_PCD_DIRS', (Path(folder),))
            p.start(); self.patched.append(p)
            (Path(folder) / 'stale.pcd').write_bytes(b'cloud')
            self.monitor._poll_pcd()
            self.assertEqual(submitted, [])   # 没拉到信号文件，残留 PCD 不提交
            expected = Path(folder) / 'this_truck.pcd'
            expected.write_bytes(b'new cloud')
            self.monitor._radar_files[expected] = ('scan-1', '2026-12-09 16:11:00', 100)
            self.monitor._intake = StablePcdIntake(stable_seconds=0)
            self.monitor._poll_pcd()
            self.assertEqual(submitted, [expected])
            self.assertEqual(self.monitor._radar_files, {})

    def test_copied_itl_tracks_its_cycle_even_when_next_scan_starts(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        self._no_fetch()
        with TemporaryDirectory() as folder:
            itl_dir = Path(folder, 'itl')
            itl_dir.mkdir()
            import json
            config_file = Path(folder) / 'radar.json'
            config_file.write_text(json.dumps({'source_share':str(itl_dir)}), encoding='utf-8')
            scans = {'scan-a': (17, 101), 'scan-b': (18, 102)}
            def fetch(table, *, where, params, limit):
                self.assertEqual(table, 'plc_db200_radar_send')
                run, serial = scans[params[0]]
                return [{'vehicle_cycle_id': run, 'vehicle_serial': serial, 'received_at': params[0] + '-time'}]
            with patch.object(module, 'LIDAR_CONFIG', config_file), \
                    patch.object(self.db, 'fetch', side_effect=fetch):
                self.monitor._radar_archive.journal = Path(folder) / 'journal'
                for key in scans:
                    self.monitor._radar_active_key = key
                    path = itl_dir / (key + '.itl')
                    path.touch()
                    self.monitor._on_radar_fetched(key, str(path))
            receipts = [json.loads(p.read_text(encoding='utf-8'))
                        for p in self.monitor._radar_archive.journal.glob('*.json')]
            self.assertEqual({j['event']:(j['run_id'], Path(j['source'])) for j in receipts},
                             {'scan-a':(17,itl_dir/'scan-a.itl'), 'scan-b':(18,itl_dir/'scan-b.itl')})

    def test_bind_uses_submitted_scan_after_next_vehicle_arrives(self):
        pump = self._no_fetch()
        self.monitor._radar_active_key = "sig-1"
        sampled_at = "2026-12-09 16:11:30.120000"
        result = dict(lidar_measure_id=42, workflow_run_id=7,
                      scan_time="2026-12-09 15:46:30.120000")
        self.monitor._radar_active_key = 'next-vehicle'
        self.monitor._bind_radar_result(('sig-1', sampled_at, 7), result)
        self.assertEqual(len(self.db.link_rows), 1)
        self.assertEqual(self.db.link_rows[0]["sample_key"], "sig-1")
        self.assertEqual(self.monitor._radar_active_key, 'next-vehicle')
        self.assertFalse(pump.called)

    def test_bind_ignores_unbound_algorithm(self):
        self._no_fetch()
        self.monitor._radar_active_key = None
        self.monitor._bind_radar_result(('sig-2', '2026-12-09 17:00:00', 10),
                                        dict(lidar_measure_id=9, workflow_run_id=7))
        self.assertEqual(self.db.link_rows, [])


if __name__ == "__main__":
    unittest.main()
