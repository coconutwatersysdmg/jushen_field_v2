import json
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from flow import FlowEngine


class FieldFlowTests(unittest.TestCase):
    def test_field_transfer_only_archives_local_result_even_with_simulated_ack_requested(self):
        from db200 import FieldDB200
        db = Mock()
        receiver = FieldDB200(db, endpoint="opc.tcp://127.0.0.1:4840")
        engine = FlowEngine(db, receiver)
        with patch("flow.OFFLINE_COMPARE", False):
            self.assertTrue(engine._transfer("RADAR", "S3", {"value": 0}, run_id=7))
        table, row = db.insert.call_args.args
        self.assertEqual(table, "transfer_log")
        self.assertIsNone(row["ack_received"])
        self.assertEqual(row["parse_status"], "仅本地记录")

    def test_waits_for_completed_result_in_exact_workflow(self):
        calls=[];stop=threading.Event()
        def fetch(table,**kw):
            calls.append((table,kw))
            if len(calls)==1:return [dict(run_id=7,processing_status='running')]
            return [dict(run_id=7,processing_status='completed',measure_id=19)]
        owner=SimpleNamespace(db=SimpleNamespace(fetch=fetch),_gate=lambda: not stop.is_set(),stop_event=stop)
        result=FlowEngine._wait_record(owner,'radar_measure','run_id=%s',(7,),
            lambda row:row.get('processing_status')=='completed')
        self.assertEqual(result['measure_id'],19)
        self.assertEqual(calls[0][1]['params'],(7,))
        self.assertEqual(len(calls),2)

    def test_stopping_wait_does_not_create_or_complete_records(self):
        stop=threading.Event()
        def fetch(*args,**kwargs):stop.set();return []
        owner=SimpleNamespace(db=SimpleNamespace(fetch=fetch),_gate=lambda:not stop.is_set(),stop_event=stop)
        self.assertIsNone(FlowEngine._wait_record(owner,'pallet_task','run_id=%s AND round_no=%s',(7,3),lambda row:True))

    def test_empty_input_stays_waiting_and_marks_stop_instead_of_complete(self):
        calls=[];db=SimpleNamespace()
        engine=FlowEngine(db,SimpleNamespace())
        db.insert=lambda table,row:(calls.append(('insert',table,row.copy())) or 11)
        db.update=lambda table,key,ident,row:calls.append(('update',table,row.copy()))
        db.set_state=lambda *args:None
        def fetch(*args,**kwargs):engine.stop_event.set();return []
        db.fetch=fetch
        engine._pause_ms=lambda *args:None
        engine._run('单板',4,2,1)
        self.assertEqual([table for op,table,row in calls if op=='insert'],['vehicle_run'])
        states=[row.get('status') for op,table,row in calls if op=='update' and table=='vehicle_run']
        self.assertIn('已停止',states)
        self.assertNotIn('已完成',states)

    def test_photo_ready_requires_actual_world_coordinates(self):
        self.assertFalse(FlowEngine._world_ready(dict(result_x=None,result_y=None,result_z=None)))
        self.assertFalse(FlowEngine._world_ready(dict(result_x=float('nan'),result_y=2,result_z=3)))
        self.assertTrue(FlowEngine._world_ready(dict(result_x=0,result_y=2,result_z=3)))

    def test_retake_uses_newest_bound_photo_and_its_capture_pose(self):
        db=SimpleNamespace();engine=FlowEngine(db,SimpleNamespace());calls=[]
        def fetch(table,**kw):
            calls.append(kw)
            if len(calls)==1:
                return [dict(photo_id=21,pose_status='not_detected')]
            return [dict(photo_id=22,pose_status='completed',world_coordinate_frame='world',
                         result_x=3,result_y=4,result_z=5,capture_x=99)]
        db.fetch=fetch
        result=engine._wait_corner_result(7,2)
        self.assertEqual(result['photo_id'],22)
        self.assertEqual(result['capture_x'],99)
        self.assertTrue(all(call['params']==(7,2) for call in calls))

    def test_new_pending_retake_cannot_fall_back_to_previous_photo_coordinates(self):
        db=SimpleNamespace();engine=FlowEngine(db,SimpleNamespace())
        def fetch(*args,**kwargs):
            engine.stop_event.set()
            return [dict(photo_id=22,pose_status='running'),
                    dict(photo_id=21,pose_status='completed',world_coordinate_frame='world',
                         result_x=3,result_y=4,result_z=5)]
        db.fetch=fetch
        with self.assertRaises(InterruptedError):engine._wait_corner_result(7,2)


if __name__=='__main__':unittest.main()
