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

    def _corner_rows(self, keys):
        base = datetime(2026, 12, 9, 11, 15, 6)
        return [{
            'sample_key': key,
            'received_at': base + timedelta(seconds=index * 20),
            '拍照位坐标X': 1000.0 + index, '拍照位坐标Y': 2000.0 + index,
            '拍照位坐标Z': 3000.0 + index, '拍照位坐标R': 90.0 + index,
            '拍照结果坐标X': 4000.0 + index, '拍照结果坐标Y': 5000.0 + index,
            '拍照结果坐标Z': 6000.0 + index, '拍照结果坐标R': index,
        } for index, key in enumerate(keys, 1)]

    def _group_body(self, folder, n):
        """模拟脚本 HIK_GROUPS_READY 输出：stamp|相对路径,...;..."""
        root = Path(folder)
        (root / '20261209' / 'intensity').mkdir(parents=True, exist_ok=True)
        chunks = []
        for i in range(1, n + 1):
            name = f'P{i}.png'
            (root / '20261209' / 'intensity' / name).write_bytes(b'fakepng')
            chunks.append(
                f'20261209_1115{(i - 1) * 20:02d}|'
                f'20261209/intensity/{name},20261209/Depth/P{i}.png,'
                f'20261209/PLY/P{i}.ply,20261209/XYZ/P{i}.png')
        return ';'.join(chunks)

    def _assert_binding(self, window, keys, n):
        rows = self.db.tables['hik_photo']
        self.assertEqual(len(rows), n)
        for i, key in enumerate(keys, 1):
            row = rows[i - 1]
            # 第 i 个信号 ↔ 第 i 个角点 ↔ 第 i 组照片
            self.assertEqual(row['corner_no'], i)
            self.assertEqual(row['sample_key'], key)
            self.assertEqual(row['run_id'], window.engine.current_run_id)
            for axis in 'xyzr':
                self.assertAlmostEqual(row[f'capture_{axis}'], 1000.0 + i if axis == 'x'
                                      else 2000.0 + i if axis == 'y'
                                      else 3000.0 + i if axis == 'z' else 90.0 + i)
                self.assertAlmostEqual(row[f'site_result_{axis}'], 4000.0 + i if axis == 'x'
                                      else 5000.0 + i if axis == 'y'
                                      else 6000.0 + i if axis == 'z' else i)
            self.assertTrue(row['photo_path'].endswith(f'P{i}.png'))
            meta = json.loads(row['capture_meta_json'])
            self.assertTrue(meta['intensity_path'].endswith(f'P{i}.png'))
            self.assertTrue(meta['pointcloud_path'].endswith(f'P{i}.ply'))
            # 一个角点信号一条对比行，现场坐标直接来自该信号的拍照结果
            compares = self.db.tables['hik_db200_compare']
            self.assertEqual(len(compares), n)
            cmp_row = compares[i - 1]
            self.assertEqual(cmp_row['sample_key'], key)
            self.assertEqual(cmp_row['corner_no'], i)
            self.assertEqual(cmp_row['photo_id'], row['photo_id'])
            self.assertEqual(cmp_row['run_id'], window.engine.current_run_id)
            self.assertAlmostEqual(cmp_row['site_x'], 4000.0 + i)
            self.assertIsNone(cmp_row.get('our_x'))

    def test_four_signals_map_to_four_photo_groups_in_order(self):
        """平板：4 个 PLC 信号按到达顺序 = 4 组照片按时间顺序。"""
        window = self.window(corner_count='4')
        keys = [f'hik-{i}' for i in range(1, 5)]
        self.db.corner_rows = self._corner_rows(keys)
        with TemporaryDirectory() as folder:
            body = self._group_body(folder, 4)
            with patch.object(ui_module, 'MONITOR_IMAGE_DIRS', (Path(folder), Path(folder))):
                for key in keys:
                    window._on_db200_signal('视觉角点send', key,
                                            f'2026-12-09 11:15:{(keys.index(key) + 1) * 20:02d}')
                self.assertEqual(len(window._hik_signals), 4)
                window._on_hik_group_ready(body)
        self._assert_binding(window, keys, 4)
        self.assertEqual(window._hik_signals, [])
        self.assertFalse(window._hik_batch_busy)

    def test_eight_signals_map_to_eight_photo_groups_in_order(self):
        """高低板：8 个 PLC 信号按到达顺序 = 8 组照片按时间顺序。"""
        window = self.window(corner_count='8')
        keys = [f'hik-{i}' for i in range(1, 9)]
        self.db.corner_rows = self._corner_rows(keys)
        with TemporaryDirectory() as folder:
            body = self._group_body(folder, 8)
            with patch.object(ui_module, 'MONITOR_IMAGE_DIRS', (Path(folder), Path(folder))):
                for key in keys:
                    window._on_db200_signal('视觉角点send', key, '2026-12-09 11:15:06')
                self.assertEqual(len(window._hik_signals), 8)
                window._on_hik_group_ready(body)
        self._assert_binding(window, keys, 8)

    def test_no_run_id_keeps_pairs_without_refetching_old_photos(self):
        """车次没建立时暂存已拉到的组；车次一建立直接登记，绝不重拉旧图。"""
        window = self.window()
        window.engine.running = False
        window.engine.current_run_id = None
        keys = [f'hik-{i}' for i in range(1, 5)]
        self.db.corner_rows = self._corner_rows(keys)
        with TemporaryDirectory() as folder:
            body = self._group_body(folder, 4)
            with patch.object(ui_module, 'MONITOR_IMAGE_DIRS', (Path(folder), Path(folder))), \
                 patch.object(window, '_start_hik_group_fetch') as refetch:
                for key in keys:
                    window._on_db200_signal('视觉角点send', key, '2026-12-09 11:15:06')
                window._on_hik_group_ready(body)
                self.assertEqual(self.db.tables.get('hik_photo', []), [])
                self.assertIsNotNone(window._hik_pending_pairs)
                self.assertEqual(window._hik_signals, [])
                # 关键：没车次时不能重新拉，否则按 stamp 去重会取到上一车旧图
                refetch.assert_not_called()

                window.engine.running = True
                window.engine.current_run_id = 8
                window._flush_hik_pending()
                refetch.assert_not_called()
        self._assert_binding(window, keys, 4)
        self.assertTrue(all(row['run_id'] == 8 for row in self.db.tables['hik_photo']))

    def test_mismatched_group_count_drops_batch_without_wrong_binding(self):
        """信号数与照片组数不符时整批丢弃，绝不按错位硬配。"""
        window = self.window()
        keys = [f'hik-{i}' for i in range(1, 5)]
        self.db.corner_rows = self._corner_rows(keys)
        with TemporaryDirectory() as folder:
            body = self._group_body(folder, 3)   # 只拉到 3 组
            with patch.object(ui_module, 'MONITOR_IMAGE_DIRS', (Path(folder), Path(folder))):
                for key in keys:
                    window._on_db200_signal('视觉角点send', key, '2026-12-09 11:15:06')
                window._on_hik_group_ready(body)
        self.assertEqual(self.db.tables.get('hik_photo', []), [])
        self.assertEqual(window._hik_signals, [])
        self.assertFalse(window._hik_batch_busy)


if __name__ == '__main__':
    unittest.main()
