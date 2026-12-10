"""Offline checks for identity across camera fetch, image selection and late inference."""
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from services.camera_pose_runtime import image_signature
from ui import MainWindow


class MechPhotoPlcTests(unittest.TestCase):
    def controller(self):
        target = SimpleNamespace(
            db=Mock(), field_receiver=True, _camera_receipts=None, _mech_ready_group=None, _mech_active_key=None,
            _interrupted_captures=Mock(), _mech_picks=Mock(), _field_listening=True, _field_generation=1,
            _mech_pending={}, _mech_wait_logged=False, _mech_display_cache=None,
            _log=Mock(), _on_camera_ready=Mock(),
            mech_store=Mock(), engine=SimpleNamespace(running=True, current_run_id=7),
            camera_workspace=SimpleNamespace(mech=SimpleNamespace(preview_active=False))
        )
        for method in ('_try_register_mech_group', '_try_bind_mech_pending', '_capture_ambiguous'):
            setattr(target, method, getattr(MainWindow, method).__get__(target))
        return target

    def test_two_triggers_are_registered_independently_and_stale_callback_is_ignored(self):
        target = self.controller()
        with patch('services.mech_db200_compare.fetch_signal', side_effect=[
            dict(vehicle_cycle_id=7, pallet_seq=1), dict(vehicle_cycle_id=7, pallet_seq=2),
        ]):
            MainWindow._queue_mech_signal(target, 'first', '09:00')
            MainWindow._queue_mech_signal(target, 'second', '09:05')
        self.assertEqual(target._mech_picks.queue.submit.call_args_list,
                         [call('first', 7, 1), call('second', 7, 2)])
        MainWindow._on_mech_pick_registered(target, 0, 'first', 7, 1, 'old.jpg')
        target._on_camera_ready.assert_not_called()
        target._mech_picks.scheduled.assert_not_called()
        MainWindow._on_mech_pick_registered(target, 1, 'first', 7, 1, 'first.jpg')
        target._on_camera_ready.assert_called_once_with('first.jpg', 'mech', mech_selection=(7, 'pick', 1))
        target._mech_picks.scheduled.assert_called_once_with('first')
        target._mech_picks.queue.complete.assert_not_called()

    def test_legacy_receipt_registers_its_original_pallet_and_late_prediction_binds_to_it(self):
        target = self.controller()
        target.db.fetch.return_value = []
        target.mech_store.register.return_value = {'pallet_id': 12}
        target._camera_receipts = Mock()
        target._interrupted_captures.mech_interruption.return_value = {}
        with TemporaryDirectory() as folder:
            path = Path(folder, 'rgb_image_20261209_111506_123.jpg')
            path.touch()
            target._camera_receipts.pending.return_value = [(dict(
                device='mech', key='first', stamp='20261209_111506_123', paths=path.name), None)]
            with patch('services.vehicle_archive.archive_camera_capture',return_value={str(path):path}), patch('ui.MONITOR_IMAGE_DIRS', ('', folder)), \
                    patch('services.mech_db200_compare.fetch_signal',
                          return_value={'vehicle_cycle_id': 12, 'pallet_seq': 2, 'vehicle_serial': None}), \
                    patch('services.mech_db200_compare.bind_result',
                          return_value={'inserted': 1, 'complete': False}) as bind:
                MainWindow._restore_camera_receipts(target)
            bind.assert_called_once_with(target.db, sample_key='first', pallet_id=12, photo_path=str(path))
            self.assertIsNone(target._mech_active_key)
            self.assertEqual(target._mech_pending, {})
            target._camera_receipts.complete.assert_called_once_with('mech', 'first')
            target.mech_store.register.assert_called_once_with(str(path), 'pick', run_id=12, row_no=1, side='left',captured_at=datetime(2026,12,9,11,15,6,123000),match_status='按顺序匹配')
            target._on_camera_ready.assert_called_once()
            target._mech_picks.queue.complete.reset_mock()

            with patch('services.mech_db200_compare.fetch_signal', return_value=dict(vehicle_cycle_id=13, pallet_seq=1)):
                MainWindow._queue_mech_signal(target, 'next', '10:00')
            # An old prediction must keep its original signal after another vehicle starts.
            payload = {'job': {'device': 'mech', 'phase': 'pick', 'path': str(path), 'record': {'pallet_id': 12}}}
            target.mech_store.save_prediction.return_value = True
            with patch('services.mech_db200_compare.lookup_photo_signal', return_value={'sample_key': 'first'}), \
                    patch('services.mech_db200_compare.bind_result', return_value={'updated': 1}) as update:
                MainWindow._on_camera_processed(target, payload)
                update.assert_called_once_with(target.db, sample_key='first', pallet_id=12, photo_path=str(path))
            target._mech_picks.queue.submit.assert_called_once_with('next', 13, 1)
            target._mech_picks.queue.complete.assert_called_once_with('first')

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
        self.assertIn('待雷达确认流水号 · 第 1 托', first)
        self.assertIn('流水号 317 · 第 1 托', after)

    def test_early_fork_queues_and_displays_its_own_signal_before_radar(self):
        target = self.controller()
        target._display_run_id = None
        early = dict(sample_key='first', vehicle_cycle_id=9, pallet_seq=1, vehicle_serial=None)
        with patch('services.mech_db200_compare.fetch_signal', side_effect=[early, OSError('数据库稍后重试')]):
            MainWindow._queue_mech_signal(target, 'first', '09:00')
            MainWindow._queue_mech_signal(target, 'second', '09:05')
        self.assertEqual(target._mech_picks.queue.submit.call_args_list,
                         [call('first', 9, 1), call('second', None, None)])
        target._mech_picks.queue.scan_gap.assert_not_called()
        record = dict(_pick_pending_vehicle=True, _pick_event_key='first', _pick_signal=early)
        self.assertEqual(MainWindow._plc_signal_for_pick_photo(target, record, None)[0], early)
        record['_pick_event_key'] = 'other'
        self.assertIsNone(MainWindow._plc_signal_for_pick_photo(target, record, None)[0])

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
