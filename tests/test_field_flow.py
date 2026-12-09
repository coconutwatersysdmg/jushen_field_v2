import json
import os
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from uuid import uuid4

from flow import FlowEngine


class FieldFlowTests(unittest.TestCase):
    def test_field_transfer_only_archives_local_result_even_with_simulated_ack_requested(self):
        from db200 import FieldDB200
        db = Mock()
        db.fetch.return_value = []
        receiver = FieldDB200(db, endpoint="opc.tcp://127.0.0.1:4840")
        engine = FlowEngine(db, receiver)
        with patch("flow.OFFLINE_COMPARE", False):
            self.assertTrue(engine._transfer("RADAR", "S3", {"value": 0}, run_id=7))
        table, row = db.insert.call_args.args
        self.assertEqual(table, "transfer_log")
        self.assertIsNone(row["ack_received"])
        self.assertEqual(row["parse_status"], "仅本地记录")

    def test_field_results_archive_independent_points_and_pallets(self):
        from services.field_workflow_results import FieldWorkflowResults
        from services.offline_replay import ReplayDatabase
        from storage import Database

        db = ReplayDatabase()
        self.addCleanup(db.connection.close)
        # Exercise the production upsert with an in-memory DB. SQLite serializes writes here.
        connection = db.connection
        class Cursor:
            def execute(self, sql, params):
                self.cursor = connection.execute(sql.replace(' FOR UPDATE', '').replace('%s', '?'), params)
            def fetchone(self):
                return self.cursor.fetchone()
        db._db200_transaction = lambda write: write(Cursor())
        db.save_field_result = Database.save_field_result.__get__(db)
        run = db.insert('vehicle_run', {'vehicle_serial': 129})
        def corner(point, x, **extra):
            fields = dict(run_id=run, corner_no=point, photo_path=f'{point}.tiff', pose_status='completed',
                          world_coordinate_frame='world', result_x=x, result_y=2, result_z=3)
            return db.insert('hik_photo', dict(fields, **extra))
        corner(7, 4)
        corner(2, 17)
        corner(7, 15, pose_status='running')  # newest retake has no accepted result
        db.insert('pallet_task', dict(run_id=run, round_no=1))  # no result and no manual observation
        db.insert('pallet_task', dict(run_id=run, round_no=2, pick_result_x=9, pick_result_y=8, pick_result_z=7))
        writer = FieldWorkflowResults(db, lambda message: None)
        with patch.object(FlowEngine, '_pick_result_ready', return_value=True):
            writer.publish(run)
            writer.publish(run)
        records = db.fetch('transfer_log', order='transfer_id')
        self.assertEqual([row['step_code'] for row in records], ['S4-S5-角点2', 'S7-插取2'])
        self.assertEqual(json.loads(records[0]['payload_json'])['角点世界坐标'], [17, 2, 3])
        self.assertTrue(all(row['vehicle_serial'] == 129 for row in records))
        db.update('transfer_log', 'transfer_id', records[0]['transfer_id'], {'vehicle_serial': None})
        writer.publish(run, 'hik', 2)
        self.assertEqual(db.fetch('transfer_log', order='transfer_id')[0]['vehicle_serial'], 129)
        corner(2, 55)
        writer.publish(run, 'hik', 2)
        records = db.fetch('transfer_log', order='transfer_id')
        self.assertEqual(len(records), 2)
        self.assertEqual(json.loads(records[0]['payload_json'])['角点世界坐标'], [55, 2, 3])
        self.assertTrue(all(row['run_id'] == run for row in records))
        from twin_state import build_state
        twin = build_state(db, field_run_id=run, field_board='flat')
        self.assertEqual(twin['meta']['field_steps']['S3'], '等待')
        self.assertEqual(twin['meta']['field_steps']['S5'], '进行中')
        self.assertEqual(twin['meta']['field_steps']['S7'], '完成')
        self.assertEqual(twin['meta']['field_steps']['S8'], '等待')
        self.assertEqual(twin['meta']['step'], 'S7')

    def test_waits_for_completed_result_in_exact_workflow(self):
        calls=[]
        def fetch(table,**kw):
            calls.append((table,kw))
            if len(calls)==1:return [dict(run_id=7,processing_status='running')]
            return [dict(run_id=7,processing_status='completed',measure_id=19)]
        engine=FlowEngine(SimpleNamespace(fetch=fetch),SimpleNamespace())
        result=engine._wait_record('radar_measure','run_id=%s',(7,),
            lambda row:row.get('processing_status')=='completed')
        self.assertEqual(result['measure_id'],19)
        self.assertEqual(calls[0][1]['params'],(7,))
        self.assertEqual(len(calls),2)

    def test_stopping_wait_does_not_create_or_complete_records(self):
        def fetch(*args,**kwargs):engine.stop_event.set();return []
        engine=FlowEngine(SimpleNamespace(fetch=fetch),SimpleNamespace())
        self.assertIsNone(engine._wait_record('pallet_task','run_id=%s AND round_no=%s',(7,3),lambda row:True))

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


    def test_finished_local_steps_leave_field_cycle_open(self):
        from db200 import FieldDB200
        db = Mock()
        engine = FlowEngine(db, FieldDB200(db, endpoint='127.0.0.1', protocol='s7'))
        db.fetch.return_value = [{'run_id': 37}]
        with patch.object(engine, '_process_vehicle') as process:
            engine._run('平板', 4, 1, 1)
        process.assert_called_once_with(37, 1, 4, 1)
        db.insert.assert_not_called()
        db.update.assert_called_once_with('vehicle_run', 'run_id', 37, {'vehicle_type': '平板'})


@unittest.skipUnless(os.getenv('DB200_TEST_MYSQL') == '1', 'Opt-in local MySQL test')
class FieldCycleFlowTests(unittest.TestCase):
    def test_start_waits_for_own_plc_cycle_and_advances_when_plc_ends_it(self):
        from datetime import datetime
        from db200 import FieldDB200
        from storage import Database
        from test_db200_storage import FORK, RADAR, create_test_schema, sample

        db = Database(database=create_test_schema(self.addCleanup))
        self.addCleanup(db.close)
        receiver = FieldDB200(db, endpoint='127.0.0.1', protocol='s7')
        engine = FlowEngine(db, receiver)
        def save(control, *areas):
            raw = {**sample(RADAR), 'Int0': control[2], 'Bool8': control[0], 'Bool9': control[1]}
            db.save_db200_vehicle_poll(
                {a: sample(a) for a in areas}, receiver.endpoint, datetime.now(), str(uuid4()),
                radar_control=control, radar_snapshot={RADAR: raw},
            )
        def wait_for(predicate):
            deadline = time.monotonic() + 4
            while not predicate():
                self.assertLess(time.monotonic(), deadline, 'field workflow did not advance')
                time.sleep(.02)
        def stop_engine():
            if engine.running:
                engine.stop()
            engine._thread.join(4)
            self.assertFalse(engine._thread.is_alive())

        db.insert('vehicle_run', {'plc_endpoint': 'another PLC', 'status': '进行中'})
        self.assertTrue(engine.start('平板', 4, 1, 2))
        self.addCleanup(stop_engine)
        wait_for(lambda: engine.step_status['S1'] == '等待' and engine.step_detail['S1'])
        self.assertIsNone(engine.current_run_id)
        self.assertEqual(len(db.fetch('vehicle_run')), 1)

        save((False, False, 0), FORK)
        first, = db.fetch('vehicle_run', where='plc_endpoint=%s', params=(receiver.endpoint,))
        wait_for(lambda: engine.current_run_id == first['run_id'])
        db.insert('radar_measure', {'run_id': first['run_id'], 'corners_json': '[[1,2,3]]',
                                    'processing_status': 'completed'})
        wait_for(lambda: db.fetch('transfer_log'))
        initial, = db.fetch('transfer_log')
        self.assertEqual(initial['run_id'], first['run_id'])
        self.assertIsNone(initial['vehicle_serial'])
        save((True, False, 40))
        logged, = db.fetch('transfer_log')
        self.assertEqual(logged['vehicle_serial'], 40)
        save((True, True, 40))
        save((True, False, 41))
        second, = db.fetch('vehicle_run', where='vehicle_serial=%s', params=(41,))
        wait_for(lambda: engine.current_run_id == second['run_id'])
        stop_engine()
        stopped, = db.fetch('vehicle_run', where='run_id=%s', params=(second['run_id'],))
        self.assertIsNone(stopped['end_time'])
        self.assertEqual(stopped['status'], '进行中')
        self.assertEqual(len(db.fetch('vehicle_run')), 3)


if __name__=='__main__':unittest.main()
