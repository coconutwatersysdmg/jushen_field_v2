# -*- coding: utf-8 -*-
"""端到端验证：海康 PLC 角点信号与工控机照片组严格一一对应（不串车、不重拉）。"""
import json
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import sys
import unittest
from datetime import datetime, timedelta
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_native_ui_layout import (  # noqa: E402
    FakeDB, FakeEngine, FakeMonitor, FakeCameraProcessor, FakeCloudView, FakeQuick,
)

import camera_workspace  # noqa: E402
import lidar_workspace  # noqa: E402
import ui as ui_module  # noqa: E402


class HikPlcPhotoBindingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        gateway = SimpleNamespace(snapshot=lambda: ([], []), set_mode=lambda **kw: None)
        self.db = FakeDB()
        self.patches = [
            patch.object(camera_workspace, 'CameraImageProcessor', FakeCameraProcessor),
            patch.object(lidar_workspace, 'LidarCloudView', FakeCloudView),
            patch.object(ui_module, 'QQuickWidget', FakeQuick),
            patch.object(ui_module, 'Database', return_value=self.db),
            patch.object(ui_module, 'create_gateway', return_value=gateway),
            patch.object(ui_module, 'FlowEngine', FakeEngine),
            patch.object(ui_module, 'LidarMonitor', FakeMonitor),
            patch.object(ui_module, 'build_state', return_value={}),
        ]
        for item in self.patches:
            item.start()
        self.windows = []

    def tearDown(self):
        for window in self.windows:
            window.timer.stop()
            window.close()
        for item in reversed(self.patches):
            item.stop()

    def window(self, run_id=7, corner_count='4'):
        window = ui_module.MainWindow()
        window.timer.stop()
        window.cb_corner.setCurrentText(corner_count)
        window.engine.running = True
        window.engine.current_run_id = run_id
        self.windows.append(window)
        return window

    def _batch(self, folder, n, run=7):
        from services.hik_corner_groups import parse_group_receipt
        self.db.tables['plc_db200_radar_send'] = [dict(vehicle_cycle_id=run, 高低板车标志=int(n == 6))]
        base = datetime(2026, 12, 9, 11, 15, 6)
        keys = []
        groups = []
        paths = []
        for i in range(n):
            key = f'{run}-{i}'
            keys.append(key)
            when = base + timedelta(seconds=i * 20)
            self.db.corner_rows.append(dict(sample_key=key, vehicle_cycle_id=run, received_at=when,
                拍照位坐标X=100+i, 拍照位坐标Y=67, 拍照位坐标Z=12, 拍照位坐标R=6,
                拍照结果坐标X=500+i, 拍照结果坐标Y=22, 拍照结果坐标Z=43, 拍照结果坐标R=1))
            stamp = when.strftime('%Y%m%d_%H%M%S')
            path = Path('20261209','intensity',f'im_{stamp}_321.png')
            (folder/path).parent.mkdir(parents=True,exist_ok=True)
            (folder/path).write_bytes(b'fake image')
            paths.append(folder/path)
            groups.append(f'{stamp}|{path}')
        return keys, str(n) + '|' + ';'.join(groups), paths

    def test_shape_and_order_use_plc_run_even_after_screen_changes(self):
        for n, points in ((4, [3,4,2,1]), (6, [7,8,4,3,1,2])):
            with self.subTest(n=n), TemporaryDirectory() as temp:
                self.db.tables.clear()
                self.db.corner_rows.clear()
                window = self.window(run_id=999)
                window.engine.running = False
                folder = Path(temp)
                keys, body, paths = self._batch(folder, n)
                with patch.object(ui_module, 'MONITOR_IMAGE_DIRS', (folder,folder)), patch.object(
                        window,'_start_hik_group_fetch') as fetch, patch(
                        'services.vehicle_archive.archive_camera_capture',
                        side_effect=lambda db, **k:{str(Path(p).resolve()):Path(p) for p in k['files']}):
                    for key in keys:
                        window._on_db200_signal('视觉角点send',key,'2026-12-09 11:20:00')
                    window._on_hik_quiet()
                    fetch.assert_called_once_with(n)
                    window._on_hik_group_ready(body)
                rows = self.db.tables['hik_photo']
                self.assertEqual([r['corner_no'] for r in rows],points)
                for shot,(row,cmp) in enumerate(zip(rows,self.db.tables['hik_db200_compare']),1):
                    self.assertEqual((row['shot_no'], row['sample_key'], row['run_id']), (shot,keys[shot-1],7))
                    self.assertEqual(row['capture_x'],99+shot)
                    self.assertEqual(cmp['site_x'],499+shot)
                    self.assertEqual(cmp['corner_no'],points[shot-1])
                    self.assertEqual(row['source_captured_at'].microsecond,321000)
                    self.assertEqual(Path(row['photo_path']),paths[shot-1])

    def test_next_vehicle_during_pull_marks_frozen_batch_ambiguous(self):
        window = self.window()
        with TemporaryDirectory() as temp, patch.object(window,'_start_hik_group_fetch'):
            keys, body, _ = self._batch(Path(temp), 4)
            window._queue_hik_signal(keys[-1], '')
            window._on_hik_quiet()
            self.db.corner_rows.append(dict(vehicle_cycle_id=8,sample_key='next'))
            window._queue_hik_signal('next','')
            window._on_hik_group_ready(body)
        self.assertEqual(self.db.tables.get('hik_photo', []), [])
        self.assertEqual([row['sample_key'] for row in window._hik_signals], ['next'])

    def test_missing_shot_does_not_shift_later_points(self):
        window = self.window()
        with TemporaryDirectory() as temp, patch.object(window,'_start_hik_group_fetch') as fetch:
            keys, _, _ = self._batch(Path(temp), 6)
            self.db.corner_rows.pop(1)
            window._queue_hik_signal(keys[-1],'')
            window._on_hik_quiet()
            fetch.assert_not_called()

if __name__ == '__main__':
    unittest.main()
