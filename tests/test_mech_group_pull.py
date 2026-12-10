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
from services import mech_pick_transfer as transfer
from services.vehicle_archive import _digest, _lock_dir, _save


class MechGroupPullTest(unittest.TestCase):
    def test_restore_locked_capture_from_local_quarantine_without_share(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, inbox = root / 'unavailable-share', root / 'inbox'
            review = root / '_待核对' / 'mech' / _digest(str(source).casefold())[:16]
            stamp = '20261210_155040_495'
            day = Path('2026-12-10')
            primary = day / 'QAA-color' / f'rgb_image_{stamp}.jpg'
            depth = day / 'QAA-depth' / f'depth_image_{stamp}.png'
            calibration = day / 'QAA-EyeInHand-2025-07-25'
            files = {
                primary: 'rgb', depth: 'depth',
                day / 'QAA-flange_pose' / f'flange_pose_{stamp}.json': '[0,0,0,1,0,0,0]',
                day / 'properties' / f'property_{stamp}.json': '{}',
                calibration / 'intri_param.json': '{"camera_id":"QAA"}',
                calibration / 'extri_param.json': '{}',
            }
            observed = {}
            for rel, content in files.items():
                local = review / rel
                local.parent.mkdir(parents=True, exist_ok=True)
                local.write_text(content, encoding='utf-8')
                stat = local.stat()
                observed[rel.as_posix()] = [stat.st_size, stat.st_mtime_ns]
            receipt = _lock_dir(root) / '待核对' / 'mech' / (transfer._review_key(primary) + '.json')
            _save(receipt, {'observed': observed})
            def restore(phase):
                return transfer.restore_review_files(root, source, inbox, primary, stamp, phase)

            self.assertEqual(restore('preview'), [primary.as_posix()])
            self.assertEqual(set(restore('inputs')), {rel.as_posix() for rel in files})
            bundle = transfer.pick_stage(inbox, source, primary)
            self.assertTrue(all((bundle / rel).is_file() and (review / rel).is_file() for rel in files))
            self.assertFalse(source.exists())

            # A changed quarantine member cannot substitute for the recorded version.
            observed[depth.as_posix()][0] += 1
            _save(receipt, {'observed': observed})
            self.assertIsNone(restore('inputs'))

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

            # 现场共享通常保留历史照片；下一次信号不能回头取这些旧组。
            older = '20261209_095500_000'
            for name, content in files.items():
                if stamp in name:
                    (folder / name.replace(stamp, older)).write_text(content, encoding='utf-8')
            again = io.StringIO()
            with patch.object(core, 'auth', return_value=True), redirect_stdout(again):
                core.pull_latest_group(host='x', user='u', password='p',
                                       source=str(source), dest=dest, stable_s=0)
            self.assertIn('NO_NEW_GROUP', again.getvalue())
            self.assertFalse(list(dest.rglob('*' + older + '*')))

            # RGB 拷贝成功但深度曾失败，同一组必须还能补齐。
            missing = dest / '2026-12-09' / 'QAA-depth' / f'depth_image_{stamp}.png'
            missing.unlink()
            retry = io.StringIO()
            with patch.object(core, 'auth', return_value=True), redirect_stdout(retry):
                core.pull_latest_group(host='x', user='u', password='p',
                                       source=str(source), dest=dest, stable_s=0)
            self.assertIn('GROUP_READY:' + stamp, retry.getvalue())
            self.assertTrue(missing.is_file())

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
