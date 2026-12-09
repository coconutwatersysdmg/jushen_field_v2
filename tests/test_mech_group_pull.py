# -*- coding: utf-8 -*-
"""梅卡单次最新照片组拉取的离线自测：用本地临时目录模拟 SMB 共享。"""
from __future__ import annotations

import io
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from scripts import camera_sync_core as core


class MechGroupPullTest(unittest.TestCase):
    def test_latest_complete_group_is_copied_once(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'share'
            dest = root / 'local'
            folder = source / '2026-12-09'
            folder.mkdir(parents=True)
            (folder / 'QAA-color').mkdir()
            (folder / 'QAA-depth').mkdir()
            (folder / 'QAA-flange_pose').mkdir()
            (folder / 'properties').mkdir()
            (folder / 'QAA-EyeInHand-2025-07-25').mkdir()
            stamp = '20261209_100000_000'
            files = {
                'QAA-color/rgb_image_' + stamp + '.jpg': 'rgb',
                'QAA-depth/depth_image_' + stamp + '.png': 'depth',
                'QAA-flange_pose/flange_pose_' + stamp + '.json': '{}',
                'properties/property_' + stamp + '.json': '{}',
                'QAA-EyeInHand-2025-07-25/intri_param.json': '{}',
            }
            for name, content in files.items():
                (folder / name).write_text(content, encoding='utf-8')

            output = io.StringIO()
            with patch.object(core, 'auth', return_value=True), redirect_stdout(output):
                core.pull_latest_group(host='x', user='u', password='p',
                                       source=str(source), dest=dest, stable_s=0)
            text = output.getvalue()
            self.assertIn('GROUP_READY:' + stamp, text)
            for name in files:
                self.assertTrue((dest / '2026-12-09' / name).is_file(), name)

            again = io.StringIO()
            with patch.object(core, 'auth', return_value=True), redirect_stdout(again):
                core.pull_latest_group(host='x', user='u', password='p',
                                       source=str(source), dest=dest, stable_s=0)
            self.assertIn('NO_NEW_GROUP', again.getvalue())

    def test_incomplete_group_is_not_pulled(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'share'
            dest = root / 'local'
            folder = source / '2026-12-09' / 'QAA-color'
            folder.mkdir(parents=True)
            (folder / 'rgb_image_20261209_100000_000.jpg').write_text('rgb', encoding='utf-8')
            output = io.StringIO()
            with patch.object(core, 'auth', return_value=True), redirect_stdout(output):
                core.pull_latest_group(host='x', user='u', password='p',
                                       source=str(source), dest=dest, stable_s=0)
            self.assertIn('NO_NEW_GROUP', output.getvalue())
            self.assertEqual(list(dest.rglob('*.jpg')), [])


if __name__ == '__main__':
    unittest.main()
