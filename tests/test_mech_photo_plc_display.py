"""Offline checks for identity across camera fetch, image selection and late inference."""
from collections import deque
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from services.camera_pose_runtime import image_signature
from ui import MainWindow


class MechPhotoPlcTests(unittest.TestCase):
    def controller(self):
        target = SimpleNamespace(
            db=Mock(), field_receiver=True, _camera_receipts=None, _mech_ready_group=None, _mech_active_key=None,
            _mech_queue=deque(), _mech_fetch_ambiguous=False, _mech_fetch_process=None,
            _mech_pending={}, _mech_wait_logged=False, _mech_display_cache=None,
            _log=Mock(), _on_camera_ready=Mock(),
            mech_store=Mock(), engine=SimpleNamespace(running=True, current_run_id=7),
            _start_mech_group_fetch=Mock(), camera_workspace=SimpleNamespace(mech=SimpleNamespace(preview_active=False))
        )
        for method in ('_pump_mech_signal', '_try_register_mech_group', '_try_bind_mech_pending',
                       '_on_mech_fetch_failed', '_capture_ambiguous'):
            setattr(target, method, getattr(MainWindow, method).__get__(target))
        return target

    def test_overlapping_triggers_wait_for_matching_and_stale_callback_is_ignored(self):
        target = self.controller()
        MainWindow._queue_mech_signal(target, 'first', 'time')
        target._mech_fetch_process = object()
        MainWindow._queue_mech_signal(target, 'second', 'time')
        MainWindow._on_mech_group_ready(target, 'first', 'stamp', 'rgb_image_stamp.jpg')
        self.assertIsNone(target._mech_active_key)
        self.assertIsNone(target._mech_ready_group)
        MainWindow._queue_mech_signal(target, 'third', 'time')
        MainWindow._on_mech_group_ready(target, 'first', 'old', 'rgb_image_20261209_111506_123.jpg')
        MainWindow._on_mech_fetch_failed(target, 'first')
        self.assertEqual(target._mech_active_key, 'third')
        self.assertIsNone(target._mech_ready_group)
        target.mech_store.register.assert_not_called()

    def test_site_relation_is_persisted_before_inference_and_queue_continues(self):
        target = self.controller()
        target.db.fetch.return_value = []
        target.mech_store.register.return_value = {'pallet_id': 12}
        target._mech_active_key = 'first'
        target._mech_queue.append(('next', 'time'))
        with TemporaryDirectory() as folder:
            path = Path(folder, 'rgb_image_20261209_111506_123.jpg')
            path.touch()
            target._mech_ready_group = ('20261209_111506_123', path.name)
            with patch('services.vehicle_archive.archive_camera_capture',return_value={str(path):path}), patch('ui.MONITOR_IMAGE_DIRS', ('', folder)), \
                    patch('services.mech_db200_compare.fetch_signal',
                          return_value={'vehicle_cycle_id': 12, 'pallet_seq': 2, 'vehicle_serial': None}), \
                    patch('services.mech_db200_compare.bind_result',
                          return_value={'inserted': 1, 'complete': False}) as bind:
                target._try_register_mech_group()
            bind.assert_called_once_with(target.db, sample_key='first', pallet_id=12, photo_path=str(path))
            self.assertEqual(target._mech_active_key, 'next')
            self.assertEqual(target._mech_pending, {})
            target.mech_store.register.assert_called_once_with(str(path), 'pick', run_id=12, row_no=1, side='left',captured_at=datetime(2026,12,9,11,15,6,123000),match_status='按顺序匹配')
            target._on_camera_ready.assert_called_once()

            # This result finishes while the next signal is active.
            payload = {'job': {'device': 'mech', 'phase': 'pick', 'path': str(path), 'record': {'pallet_id': 12}}}
            target.mech_store.save_prediction.return_value = True
            with patch('services.mech_db200_compare.lookup_photo_signal', return_value={'sample_key': 'first'}), \
                    patch('services.mech_db200_compare.bind_result', return_value={'updated': 1}) as update:
                MainWindow._on_camera_processed(target, payload)
                update.assert_called_once_with(target.db, sample_key='first', pallet_id=12, photo_path=str(path))
            self.assertEqual(target._mech_active_key, 'next')

    def test_preview_has_no_plc_lookup_and_saved_algorithm_requires_same_image(self):
        target = self.controller()
        with TemporaryDirectory() as folder:
            photo = Path(folder, 'pick.jpg')
            photo.write_bytes(b'original')
            sig = image_signature(photo)
            record = dict(pallet_id=3, pick_photo_path=str(photo), pick_image_signature=sig,
                          pick_algorithm_image_signature=sig, pick_result_x=11, pick_result_y=22, pick_result_z=33)
            self.assertEqual(MainWindow._stored_pick_xyz(record, photo), [11, 22, 33])
            self.assertIsNone(MainWindow._stored_pick_xyz(record, Path(folder, 'other.jpg')))
            preview = dict(record, _sample_preview=True)
            with patch('services.mech_db200_compare.lookup_photo_signal') as lookup:
                self.assertIsNone(MainWindow._plc_signal_for_pick_photo(target, preview, photo)[0])
                lookup.assert_not_called()
            self.assertIsNone(MainWindow._stored_pick_xyz(preview, photo))
            photo.write_bytes(b'updated photo')
            self.assertIsNone(MainWindow._stored_pick_xyz(record, photo))

    def test_pending_photo_displays_arriving_plc_number_on_same_slot(self):
        target = self.controller()
        target._display_run_id = 12
        photo = Path('rgb_image_early.jpg').resolve()
        record = {'pallet_id': 100, 'run_id': 12, 'pick_photo_path': str(photo)}
        early = {'id': 11, 'pallet_seq': 1, 'vehicle_cycle_id': 12, 'vehicle_serial': None}
        with patch('ui.monotonic', side_effect=[0, 2, 2]), \
                patch('services.mech_db200_compare.lookup_photo_signal',
                      side_effect=[early, dict(early, vehicle_serial=317)]):
            pending, first = MainWindow._plc_signal_for_pick_photo(target, record, photo)
            confirmed, after = MainWindow._plc_signal_for_pick_photo(target, record, photo)
        self.assertEqual(pending['vehicle_cycle_id'], record['run_id'])
        self.assertEqual(confirmed['vehicle_cycle_id'], record['run_id'])
        self.assertIn('待下辆车流水号 · 第 1 托', first)
        self.assertIn('流水号 317 · 第 1 托', after)

    def test_previously_registered_photo_cannot_be_reused_for_new_signal(self):
        target = self.controller()
        target.db.fetch.return_value = [{'pallet_id': 8}]
        target._mech_active_key = 'new'
        with TemporaryDirectory() as folder:
            path = Path(folder, 'rgb_image_20261209_111506_123.jpg')
            path.touch()
            target._mech_ready_group = ('20261209_111506_123', path.name)
            with patch('services.vehicle_archive.archive_camera_capture',return_value={str(path):path}), patch('ui.MONITOR_IMAGE_DIRS', ('', folder)), patch('ui.QTimer.singleShot') as timer, \
                    patch('services.mech_db200_compare.fetch_signal',return_value=dict(vehicle_cycle_id=11,pallet_seq=1)), patch('services.mech_db200_compare.lookup_photo_signal', return_value={'sample_key': 'old'}):
                target._try_register_mech_group()
            self.assertIsNone(target._mech_ready_group)
            self.assertIsNone(target._mech_active_key)
            self.assertEqual(target._mech_pending, {})
            timer.assert_not_called()
            target.mech_store.register.assert_not_called()
