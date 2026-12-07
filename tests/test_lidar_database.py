"""Opt-in MySQL integration checks in a newly created, isolated test schema."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest
import uuid


@unittest.skipUnless(os.getenv('LIDAR_TEST_MYSQL')=='1','Opt-in local MySQL verification')
class DatabaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import pymysql
        from config import MYSQL_HOST,MYSQL_PORT,MYSQL_USER,MYSQL_PASSWORD
        assert MYSQL_HOST in ('localhost','127.0.0.1'),'Tests are local-only'
        cls.schema='test_lidar_'+uuid.uuid4().hex
        cls.admin=pymysql.connect(host=MYSQL_HOST,port=MYSQL_PORT,user=MYSQL_USER,
            password=MYSQL_PASSWORD,autocommit=True)
        with cls.admin.cursor() as cursor:cursor.execute('CREATE DATABASE `'+cls.schema+'` CHARACTER SET utf8mb4')
        from storage import Database
        cls.db=Database(database=cls.schema)

    @classmethod
    def tearDownClass(cls):
        cls.db.close()
        assert cls.schema.startswith('test_lidar_') and len(cls.schema)==43
        with cls.admin.cursor() as cursor:cursor.execute('DROP DATABASE `'+cls.schema+'`')
        cls.admin.close()

    def test_step_record_binds_at_submission_not_at_completion(self):
        from lidar.records import LidarRecordStore
        from storage import now_text
        store=LidarRecordStore(self.db)
        first=self.db.insert('vehicle_run',{'vehicle_type':'单板','start_time':now_text(),'status':'进行中'})
        second=self.db.insert('vehicle_run',{'vehicle_type':'高低板','start_time':now_text(),'status':'进行中'})
        with TemporaryDirectory() as folder:
            a=Path(folder)/'first.pcd';b=Path(folder)/'second.pcd';a.write_bytes(b'a');b.write_bytes(b'b')
            job_a=store.begin(a,source_mode='automatic',run_id=first)
            job_b=store.begin(b,source_mode='automatic',run_id=second)
            store.complete(job_b,{'success':True,'boards':[]});store.complete(job_a,{'success':True,'boards':[]})
            rows=self.db.fetch('radar_measure',where='measure_id=%s',params=(job_a['measure_id'],))
            self.assertEqual(rows[0]['run_id'],first);self.assertEqual(rows[0]['processing_status'],'completed')
            self.assertIsNone(rows[0]['reference_result_json'])

    def test_unbound_auto_reference_guidance_is_not_replaced_by_algorithm(self):
        from lidar.records import LidarRecordStore
        store=LidarRecordStore(self.db);before=len(self.db.fetch('vehicle_run'))
        with TemporaryDirectory() as folder:
            path=Path(folder)/'history.pcd';path.write_bytes(b'history')
            job=store.begin(path,source_mode='automatic')
            reference={'source':'field','coordinate_frame':'not_aligned',
                       'hik_guide_plc_coordinates':[[1,2,3,4],[5,6,7,8]]}
            store.attach_reference(job['measure_id'],reference)
            with self.assertRaises(ValueError):store.attach_reference(job['measure_id'],reference,run_id=99999)
            store.complete(job,{'success':True,'boards':[],'has_front_board':None})
        row=self.db.fetch('radar_measure',where='measure_id=%s',params=(job['measure_id'],))[0]
        self.assertIsNone(row['run_id']);self.assertIsNone(row['has_front_baffle'])
        self.assertEqual(json.loads(row['reference_result_json']),reference)
        self.assertEqual(json.loads(row['hik_guide_json']),reference['hik_guide_plc_coordinates'])
        self.assertEqual(len(self.db.fetch('vehicle_run')),before)


if __name__=='__main__':unittest.main()
