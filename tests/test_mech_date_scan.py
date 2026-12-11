"""梅卡共享目录按日期清点：只进最新日期文件夹，历史/非日期目录跳过。"""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from services.mech_source_index import _active_date_folder, _images, write_mech_index


class _Progress:
    def __init__(self):
        self.stage = ''
        self.folder = ''
        self.files = 0
        self.directories = 0


def _touch_photo(camera_dir, stamp):
    camera_dir.mkdir(parents=True, exist_ok=True)
    (camera_dir / f'rgb_image_{stamp}.jpg').write_bytes(b'fake')


class MechDateScanTests(unittest.TestCase):
    def test_only_latest_date_folder_is_scanned(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            old_cam = root / '2026-12-08' / 'CAM-color'
            new_cam = root / '2026-12-10' / 'CAM-color'
            _touch_photo(old_cam, '20261208_104447_167')
            _touch_photo(new_cam, '20261210_090000_001')
            _touch_photo(new_cam, '20261210_090022_002')

            result = root / 'inventory.json'
            write_mech_index(str(root), str(root), result, full=True, progress=_Progress())
            images = _images(json.loads(result.read_text(encoding='utf-8')))

            # 相对路径以日期文件夹打头，与旧实现一致，绑定身份不变。
            self.assertEqual(images, {
                '2026-12-10/CAM-color/rgb_image_20261210_090000_001.jpg': '20261210_090000_001',
                '2026-12-10/CAM-color/rgb_image_20261210_090022_002.jpg': '20261210_090022_002',
            })
            self.assertFalse(any('2026-12-08' in k for k in images))

    def test_current_day_folder_wins_when_present(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            _touch_photo(root / '2026-12-10' / 'CAM-color', '20261210_090000_001')
            _touch_photo(root / '2026-12-11' / 'CAM-color', '20261211_080000_001')
            self.assertEqual(_active_date_folder(str(root)), '2026-12-11')

            result = root / 'inventory.json'
            write_mech_index(str(root), str(root), result, full=True, progress=_Progress())
            images = _images(json.loads(result.read_text(encoding='utf-8')))
            self.assertEqual(images, {
                '2026-12-11/CAM-color/rgb_image_20261211_080000_001.jpg': '20261211_080000_001',
            })

    def test_non_date_and_payload_dirs_are_skipped(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            _touch_photo(root / 'error_data' / 'CAM-color', '20261211_080000_001')
            _touch_photo(root / '2026-12-10' / 'CAM-color', '20261210_090000_001')
            # 同一日期目录下的配套目录不应贡献彩色图。
            _touch_photo(root / '2026-12-10' / 'CAM-depth', 'depth_20261210_090000_001')
            (root / '2026-12-10' / 'CAM-flange_pose').mkdir(parents=True, exist_ok=True)
            (root / '2026-12-10' / 'CAM-flange_pose' / 'flange_pose_20261210_090000_001.json').write_text('{}')

            result = root / 'inventory.json'
            write_mech_index(str(root), str(root), result, full=True, progress=_Progress())
            images = _images(json.loads(result.read_text(encoding='utf-8')))

            self.assertEqual(list(images), ['2026-12-10/CAM-color/rgb_image_20261210_090000_001.jpg'])
            self.assertFalse(any('error_data' in k or 'depth' in k or 'flange' in k for k in images))

    def test_no_date_folder_returns_empty_without_error(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            _touch_photo(root / 'error_data' / 'CAM-color', '20261211_080000_001')
            result = root / 'inventory.json'
            write_mech_index(str(root), str(root), result, full=True, progress=_Progress())
            images = _images(json.loads(result.read_text(encoding='utf-8')))
            self.assertEqual(images, {})

    def test_active_date_folder_uses_name_not_mtime(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / '2026-12-08').mkdir()
            newer = root / '2026-12-10'
            newer.mkdir()
            # 故意让旧目录的 mtime 更新，确认选目录按名字而非修改时间。
            import os
            import time
            now = time.time()
            os.utime(root / '2026-12-08', (now, now))
            os.utime(newer, (now - 3600, now - 3600))
            self.assertEqual(_active_date_folder(str(root)), '2026-12-10')

    def test_invalid_and_plain_named_dirs_ignored(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / '9999-99-99').mkdir()
            (root / '20261210').mkdir()
            (root / '2026-12-10').mkdir()
            self.assertEqual(_active_date_folder(str(root)), '2026-12-10')


if __name__ == '__main__':
    unittest.main()
