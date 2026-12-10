"""海康共享按日期清点：只进最新 YYYYMMDD 文件夹，相对路径身份不变。"""
import os
import sys
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from camera_sync_core import (_DATE_DIR_HIK, _all_files, latest_date_dir,
                              source_baseline_stamp)


def _touch_intensity(folder, stamp):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / f'cap_{stamp}.png').write_bytes(b'fake')


class HikDateScanTests(unittest.TestCase):
    def test_latest_date_dir_picks_newest_valid_YYYYMMDD(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('20261208', '20261210', '20261209'):
                (root / name).mkdir()
            (root / '20261299').mkdir()  # 非法日期，排除
            (root / 'error_data').mkdir()
            picked = latest_date_dir(root, _DATE_DIR_HIK)
            self.assertEqual(picked, root / '20261210')

    def test_baseline_only_scans_latest_day(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            _touch_intensity(root / '20261209' / 'intensity', '20261209_111506_219')
            _touch_intensity(root / '20261210' / 'intensity', '20261210_090000_001')
            high = source_baseline_stamp(root, 'hik')
            self.assertEqual(high, '20261210_090000_001')

    def test_all_files_only_dir_keeps_relative_identity(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            day = latest_date_dir(root, _DATE_DIR_HIK)
            self.assertIsNone(day)
            _touch_intensity(root / '20261210' / 'intensity', '20261210_090000_001')
            day = latest_date_dir(root, _DATE_DIR_HIK)
            files = _all_files(root, only_dir=day)
            rels = {str(p.relative_to(root)).replace('\\', '/') for p in files}
            self.assertEqual(rels, {'20261210/intensity/cap_20261210_090000_001.png'})

    def test_no_date_dir_falls_back_to_whole_tree(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.assertIsNone(latest_date_dir(root, _DATE_DIR_HIK))
            _touch_intensity(root / 'loose' / 'intensity', '20261210_090000_001')
            files = _all_files(root, only_dir=latest_date_dir(root, _DATE_DIR_HIK))
            self.assertTrue(any('loose' in str(p) for p in files))

    def test_mech_baseline_not_filtered_by_hik_date(self):
        """mech 基线不受海康日期过滤影响（仍按整树找 rgb_image）。"""
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            cam = root / '2026-12-10' / 'CAM-color'
            cam.mkdir(parents=True)
            (cam / 'rgb_image_20261210_090000_001.jpg').write_bytes(b'fake')
            high = source_baseline_stamp(root, 'mech')
            self.assertEqual(high, '20261210_090000_001')


if __name__ == '__main__':
    unittest.main()
