"""Operator observations and durable camera receipts without a PLC or MySQL server."""
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from flow import FlowEngine
from services.camera_receipts import CameraReceipts
from services.mech_capture_store import MechCaptureStore


class ManualObservationTests(unittest.TestCase):
    def test_manual_submit_preserves_pick_identity_and_needs_no_photo(self):
        db = Mock()
        db.fetch.side_effect = [[{'run_id': 12}], [{'pallet_id': 23, 'run_id':12, 'round_no': 2}]]
        when = datetime(2026, 12, 9, 8, 11, 13)
        self.assertEqual(MechCaptureStore(db).record_observation(12, 2, when, '李', '向右偏 3 mm'), 23)
        table, key, identity, fields = db.update.call_args.args
        self.assertEqual((table,key,identity), ('pallet_task','pallet_id',23))
        self.assertEqual(fields['manual_observed_at'], when)
        self.assertEqual(fields['manual_note'],'向右偏 3 mm')
        self.assertNotIn('pick_done',fields)
        self.assertNotIn('place_capture_x',fields)

    def test_stepped_vehicle_six_hik_photos_then_one_manual_observation(self):
        engine = FlowEngine(Mock(), SimpleNamespace())
        engine._wait_site_guidance = Mock(return_value=[[1,2,3,4]]*6)
        corner_result = dict(result_x=1,result_y=2,result_z=3,capture_x=2)
        engine._wait_corner_result = Mock(return_value=corner_result)
        engine._send_result = Mock()
        row = dict(pallet_id=5,pick_photo_path='image',pick_done=True,pick_result_x=1,
                   pick_result_y=2,pick_result_z=3,manual_observed_at='08:00',manual_recorded_at='09:00')
        def required(table, where, params, ready, **kwargs):
            if table == 'radar_measure':
                return dict(measure_id=3,corners_json=[[0,1,2]]*8)
            if table == 'hik_photo':
                return dict(photo_path='captured')
            self.assertEqual(table,'pallet_task')
            if engine.step_status['S9'] == '等待' and engine.step_detail['S9']:
                self.assertTrue(ready(row))
            return row
        engine._required_record = required
        engine._process_vehicle(12,1,8,1)
        self.assertEqual([c.args[1] for c in engine._wait_corner_result.call_args_list],[7,8,4,3,1,2])
        self.assertEqual(engine.step_status['S10'],'完成')

    def test_camera_receipt_replays_exact_files_and_rejects_changed_reply(self):
        with TemporaryDirectory() as folder:
            first = CameraReceipts(Path(folder))
            first.retain('mech','sample',stamp='a',paths='first')
            replay = CameraReceipts(Path(folder))
            self.assertEqual(next(replay.pending())[0]['paths'],'first')
            with self.assertRaises(ValueError):
                replay.retain('mech','sample',stamp='b',paths='second')
            replay.complete('mech','sample')
            self.assertEqual(list(replay.pending()),[])
