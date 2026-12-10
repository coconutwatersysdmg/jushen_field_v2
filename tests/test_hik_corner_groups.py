# -*- coding: utf-8 -*-
"""海康整车配组：按处理完成时间戳的间隔切分角点组。"""
import os
import sys
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import json
import unittest
from datetime import datetime, timedelta
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from services.hik_corner_groups import (build_capture_meta, collect_groups, compatible_capture_plan,
                                        group_captures, hik_display_corner, kind_of, stamp_of)
from algorithm_modules.truck_corner_yolo_module.capture_io import load_xyz_map_json
import lidar_monitor


BASE = datetime(2026, 12, 9, 11, 15, 6)


def _stamp(offset_s: int) -> str:
    return (BASE + timedelta(seconds=offset_s)).strftime('%Y%m%d_%H%M%S')


class HikCornerGroupTests(unittest.TestCase):
    def test_original_flat_bindings_display_at_correct_points_without_changing_rows(self):
        for shot, old_point, physical_point in ((3, 2, 1), (4, 1, 2)):
            row = dict(shot_no=shot, corner_no=old_point, sample_key=f'key-{shot}',
                       match_status='按顺序匹配', photo_path=f'original-{shot}.tiff')
            original = row.copy()
            self.assertEqual(hik_display_corner(row), physical_point)
            self.assertEqual(row, original)
            self.assertEqual(hik_display_corner(dict(row, corner_no=physical_point)), physical_point)
            self.assertEqual(hik_display_corner(dict(row, match_status='人工登记')), old_point)
            self.assertEqual(hik_display_corner(dict(row, sample_key=None)), old_point)
        for shot, point in enumerate((7, 8, 4, 3, 1, 2), 1):
            row = dict(shot_no=shot, corner_no=point, sample_key=f'high-low-{shot}', match_status='按顺序匹配')
            self.assertEqual(hik_display_corner(row), point)

    def test_saved_shot_plan_is_checked_against_current_board_type(self):
        current_flat = (3, 4, 1, 2)
        old_flat = [3, 4, 2, 1]
        stepped = (7, 8, 4, 3, 1, 2)
        self.assertTrue(compatible_capture_plan(old_flat, current_flat))
        self.assertTrue(compatible_capture_plan(list(current_flat), current_flat))
        self.assertTrue(compatible_capture_plan(list(stepped), stepped))
        self.assertFalse(compatible_capture_plan(old_flat, stepped))
        self.assertFalse(compatible_capture_plan([4, 3, 1, 2], current_flat))

    def test_kind_of_prefers_folder_so_depth_png_is_not_intensity(self):
        self.assertEqual(kind_of(r'20261209/Depth/a_20261209_111506_063.png'), 'depth')
        self.assertEqual(kind_of(r'20261209/intensity/a_20261209_111506_219.png'), 'intensity')
        self.assertEqual(kind_of(r'20261209/PLY/a.ply'), 'ply')
        self.assertEqual(kind_of(r'20261209/XYZ/a.json'), 'xyz')
        # 现场 XYZ 是图片，按目录名判类，后缀不影响
        self.assertEqual(kind_of(r'20261209/XYZ/a_20261209_111513_178.png'), 'xyz')
        self.assertEqual(stamp_of('a_20261209_111506_219.png'), '20261209_111506')

    def test_splits_four_corners_by_gap_not_exact_timestamp(self):
        """现场实测：PLY→XYZ 差 5 秒，角点之间约 23 秒，10 秒阈值能切开。"""
        files = []
        for index, offset in enumerate((0, 23, 46, 69), 1):
            files.append((_stamp(offset), f'20261209/intensity/P{index}_i.png'))
            files.append((_stamp(offset + 2), f'20261209/PLY/P{index}.ply'))
            files.append((_stamp(offset + 5), f'20261209/XYZ/P{index}.png'))  # 现场是图片
            files.append((_stamp(offset + 1), f'20261209/Depth/P{index}_d.png'))
        groups = group_captures(files)
        self.assertEqual(len(groups), 4)
        self.assertEqual([g['stamp'] for g in groups], [_stamp(s) for s in (0, 23, 46, 69)])
        self.assertTrue(all(g['complete'] for g in groups))
        self.assertTrue(all(g['intensity'][0].endswith('_i.png') for g in groups))
        # XYZ 图片也收进组里，后缀不限
        self.assertTrue(all(g['xyz'][0].endswith('.png') for g in groups))

    def test_missing_geometry_still_keeps_intensity_group(self):
        files = [(_stamp(506), 'intensity/a.png'), (_stamp(508), 'Depth/a.png')]
        groups = group_captures(files)
        self.assertEqual(len(groups), 1)
        self.assertFalse(groups[0]['complete'])

    def test_collect_groups_from_local_layout_and_build_meta(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            for name, suffix in (('intensity', '.png'), ('Depth', '.png'),
                                 ('PLY', '.ply'), ('XYZ', '.json')):
                target = root / '20261209' / name
                target.mkdir(parents=True)
                (target / f'a_20261209_111506_001{suffix}').write_text('x')
            groups = collect_groups(root)
            self.assertEqual(len(groups), 1)
            meta = build_capture_meta(groups[0])
            self.assertEqual(meta['source_stamp'], '20261209_111506')
            self.assertTrue(meta['intensity_path'].endswith('.png'))
            self.assertTrue(meta['depth_path'].endswith('.png'))
            self.assertTrue(meta['pointcloud_path'].endswith('.ply'))
            self.assertTrue(meta['xyz_map_path'].endswith('.json'))

    def test_monitor_only_precomputes_intensity_images(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            for name, suffix in (('intensity', '.png'), ('Depth', '.png')):
                target = root / '20261209' / name
                target.mkdir(parents=True)
                (target / f'a_20261209_111506_001{suffix}').write_text('x')
            found = list(lidar_monitor._iter_camera_images(root, 'hik'))
            self.assertEqual(len(found), 1)
            self.assertIn('intensity', found[0].parts)

    def test_load_xyz_map_json_accepts_wrapped_flat_array(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'xyz.json'
            path.write_text(json.dumps({'shape': [2, 2], 'data': [
                1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]}))
            xyz = load_xyz_map_json(path)
            self.assertEqual(xyz.shape, (2, 2, 3))
            self.assertEqual(xyz[1, 1].tolist(), [10.0, 11.0, 12.0])

    def test_load_xyz_map_json_ignores_image(self):
        """现场 XYZ 是图片，不当 JSON 读，返回 None 走 PLY/Depth 降级。"""
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'xyz.png'
            path.write_bytes(b'\x89PNG\r\n\x1a\nnot json')
            self.assertIsNone(load_xyz_map_json(path))


class HikLatestGroupPullTests(unittest.TestCase):
    """单次拉取：只取最新 N 组未拉过的，输出 HIK_GROUPS_READY 格式。"""

    def _seed(self, root, index, stamp):
        for kind, suffix in (('intensity', '.png'), ('Depth', '.png'),
                             ('PLY', '.ply'), ('XYZ', '.png')):
            folder = root / '20261209' / kind
            folder.mkdir(parents=True, exist_ok=True)
            (folder / f'P{index}_{stamp}{suffix}').write_bytes(b'x')

    def test_pull_latest_n_groups_and_skip_seen(self):
        import io
        import sys
        from contextlib import redirect_stdout
        from camera_sync_core import pull_latest_groups_hik

        with TemporaryDirectory() as src, TemporaryDirectory() as dst:
            src_root, dst_root = Path(src), Path(dst)
            base = datetime(2026, 12, 9, 11, 15, 6)
            stamps = [(base + timedelta(seconds=i * 23)).strftime('%Y%m%d_%H%M%S')
                      for i in range(1, 6)]   # 5 组，角点间隔 23 秒
            for i, stamp in enumerate(stamps, 1):
                self._seed(src_root, i, stamp)
            buf = io.StringIO()
            with redirect_stdout(buf):
                pull_latest_groups_hik(host='', user='', password='', source=str(src_root),
                                       dest=dst_root, count=4, stable_s=0, gap_s=10)
            out = buf.getvalue()
            self.assertIn('HIK_GROUPS_READY:4|', out)
            ready = [line for line in out.splitlines() if 'HIK_GROUPS_READY:' in line][0]
            body = ready.split('HIK_GROUPS_READY:', 1)[1]
            self.assertEqual(len(body.split(';')), 4)   # 4 组
            self.assertIn(stamps[4], body)              # 最新 4 组 = 第 2~5 组
            self.assertNotIn(stamps[0], body)           # 最早那组没拉
            self.assertIn('PLY_DONE', out)
            # 三件套按相对路径落地，PLY 也落地了
            self.assertTrue((dst_root / '20261209' / 'PLY' / f'P5_{stamps[4]}.ply').is_file())


if __name__ == '__main__':
    unittest.main()
