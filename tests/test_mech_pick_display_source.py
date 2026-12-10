"""Offline coverage of a locked preview whose business record points to a missing archive file."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

from services.camera_pose_runtime import image_signature
from services.mech_pick_service import MechPickService
from services.mech_pick_transfer import pick_stage
from services.vehicle_archive import _lock_dir, archive_file


class PickDisplaySourceTests(unittest.TestCase):
    def test_accepts_only_the_recorded_exposure_and_version(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            service = MechPickService(None, root / 'source', root / 'stage', root, Mock(), Mock())
            rgb = '2026-12-10/QAA-color/rgb_image_20261210_155040_495.jpg'
            job = dict(key='fork-9', state='register', rgb=rgb, run_id=9, pallet_seq=1)
            service.queue.status = Mock(return_value=[job])
            index = _lock_dir(root) / '车辆' / '9.json'
            index.parent.mkdir(parents=True)
            directory = '2026_12_10+6'
            index.write_text(json.dumps(dict(directory=directory)), encoding='utf-8')
            staged = pick_stage(service.stage, service.source, rgb) / rgb
            staged.parent.mkdir(parents=True)
            staged.write_bytes(b'locked RGB')
            archived = archive_file(staged, root / directory / 'mech' / '托盘01' / rgb)
            signature = image_signature(archived)
            row = dict(run_id=9, round_no=1, pick_photo_path=str(archived), pick_image_signature=signature,
                       pick_algorithm_image_signature=signature)

            def display(record):
                return service.display_rows(9, [record])[0]

            self.assertEqual(display(row)['pick_photo_path'], str(archived))
            archived.unlink()
            preview = display(row)
            self.assertTrue(preview['_pick_preview_only'])
            self.assertEqual(preview['pick_photo_path'], str(staged))
            self.assertEqual(preview['pick_image_signature'], image_signature(staged))
            self.assertNotEqual(preview['pick_image_signature'], preview['pick_algorithm_image_signature'])
            self.assertEqual(row['pick_photo_path'], str(archived))
            self.assertEqual(row['pick_image_signature'], signature)

            # Same file name under another vehicle directory must never match this event.
            other = root / '2026_12_10+8' / 'mech' / '托盘01' / rgb
            wrong_run = dict(row, pick_photo_path=str(other),
                             pick_image_signature=image_signature(other, file_stat=staged.stat()))
            self.assertNotIn('_pick_preview_only', display(wrong_run))
            staged.write_bytes(b'different version')
            self.assertNotIn('_pick_preview_only', display(row))
