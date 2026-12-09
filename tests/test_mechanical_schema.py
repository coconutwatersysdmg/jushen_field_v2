"""Exercise the production MySQL schema in a disposable test database."""
import json
import os
import unittest
from datetime import datetime
from uuid import uuid4

from storage import CREATE_SQL, Database
from services.mechanical_views import VIEWS
from test_db200_storage import create_test_schema, sample


@unittest.skipUnless(os.getenv("DB200_TEST_MYSQL") == "1", "Opt-in disposable local MySQL schema")
class MechanicalSchemaTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.db = Database(database=create_test_schema(cls.addClassCleanup))
        cls.addClassCleanup(cls.db.close)

    def test_comments_cover_every_owned_table_column_and_view(self):
        rows = self.db._run_sql(
            'SELECT t.TABLE_NAME,t.TABLE_COMMENT,c.COLUMN_NAME,c.COLUMN_COMMENT '
            'FROM information_schema.TABLES t JOIN information_schema.COLUMNS c '
            'USING(TABLE_SCHEMA,TABLE_NAME) WHERE TABLE_SCHEMA=DATABASE()',fetch=True)
        for r in rows:
            if r['TABLE_NAME'] in CREATE_SQL:
                self.assertTrue(r['TABLE_COMMENT'],r)
                self.assertTrue(r['COLUMN_COMMENT'],r)
        for view,(_,cols,_) in VIEWS.items():
            docs = self.db._run_sql(
                'SELECT field_name,description FROM result_view_dictionary '
                'WHERE view_name=%s ORDER BY field_position',(view,),fetch=True)
            self.assertEqual([r['field_name'] for r in docs],['']+[v[0] for v in cols])
            self.assertTrue(all(r['description'] for r in docs))

    def test_missing_comment_migration_preserves_legacy_default_and_precision(self):
        self.db._run_sql("ALTER TABLE radar_measure MODIFY COLUMN height DECIMAL(12,3) NULL DEFAULT 12.500")
        self.db._ensure_schema()
        spec=self.db._run_sql('SHOW FULL COLUMNS FROM radar_measure WHERE Field=%s',('height',),fetch=True)[0]
        self.assertEqual(spec['Type'],'decimal(12,3)')
        self.assertEqual(str(spec['Default']),'12.500')
        self.assertTrue(spec['Comment'])

    def test_radar_split_dimensions_named_point_and_unknown_capture_time(self):
        run=self.db.insert('vehicle_run',{'start_time':datetime(2026,12,9,23,59)})
        result={'world_points':{'P7':{'x':71,'y':72,'z':73}},'coordinate_frame':'radar_world'}
        measure=self.db.insert('radar_measure',dict(run_id=run,high_low_board_flag=1,length=99,
            front_board_length=4580,front_board_width=2514,front_board_height=1529,
            rear_board_length=8310,rear_board_width=2514,rear_board_height=1216,
            algorithm_result_json=json.dumps(result),scan_time=datetime(2026,12,10)))
        row=self.db.fetch('v_radar_result',where='`测量编号`=%s',params=(measure,))[0]
        self.assertIsNone(row['采集时间'])
        self.assertIsNone(row['平板长度'])
        self.assertEqual([row[k] for k in ('前车板长度','前车板宽度','前车板高度','后车板长度','后车板宽度','后车板高度')],
                         [4580,2514,1529,8310,2514,1216])
        self.assertEqual(row['P7_Z'],73)
        self.assertIsNone(row['P1_X'])
        captured = datetime(2026,12,10,0,0,0,258000)
        self.db.update('radar_measure','measure_id',measure,dict(high_low_board_flag=0,source_captured_at=captured,
            corners_json='[[1,2,3],[4,5,6],[7,8,9],[10,11,12]]',algorithm_result_json=None))
        row=self.db.fetch('v_radar_result',where='`测量编号`=%s',params=(measure,))[0]
        self.assertEqual(row['平板长度'],99)
        self.assertIsNone(row['前车板长度'])
        self.assertEqual(row['采集时间'],captured)
        self.assertEqual(row['P4_Z'],12)
        self.assertIsNone(row['P7_Z'])

    def test_cameras_match_the_same_raw_event_and_preserve_source_time(self):
        run=self.db.insert('vehicle_run',{'start_time':datetime(2026,12,9,23,59)})
        other=self.db.insert('vehicle_run',{'status':'测试'})
        when=datetime(2026,12,10,0,0,0,413000)
        for area in ('视觉角点send','视觉引导叉取send'):
            hik=area=='视觉角点send'
            raw=sample(area)
            raw.update({'拍照位坐标R':12.5,'拍照结果坐标X':88.0})
            key=str(uuid4())
            self.db.save_db200_sample(area,raw,'test',when,key)
            plc='plc_db200_corner_send' if hik else 'plc_db200_fork_send'
            self.db._run_sql('UPDATE '+plc+' SET vehicle_cycle_id=%s'+('' if hik else ',pallet_seq=1')
                             +' WHERE sample_key=%s',(run,key))
            if hik:
                pk=self.db.insert('hik_photo',dict(run_id=run,corner_no=7,shot_no=1,sample_key=key,
                                   source_captured_at=when,result_x=4.2,match_status='按顺序匹配'))
                view='v_hik_result'
            else:
                photo='temp-file-for-view-test'
                pk=self.db.insert('pallet_task',dict(run_id=run,round_no=1,pick_photo_path=photo,pick_result_x=4.2,
                                  pick_source_captured_at=when,pick_match_status='按顺序匹配'))
                self.db.insert('mech_db200_compare',dict(run_id=run,pallet_id=pk,photo_path=photo,plc_sample_key=key))
                view='v_mech_pick_result'
            def read():
                return self.db.fetch(view,where='`车次编号`=%s',params=(run,))[0]
            row=read()
            self.assertEqual((row['现场X'],row['拍照位R'],row['我方X']),(88,12.5,4.2))
            self.assertEqual(row['采集时间'],when)
            self.assertEqual(row['匹配状态'],'按顺序匹配')
            if hik:
                self.assertEqual((row['拍摄序号'],row['角点号']),(1,7))
            else:
                self.assertEqual((row['排号'],row['侧别']),(1,'右'))
            self.db._run_sql('UPDATE '+plc+' SET vehicle_cycle_id=%s WHERE sample_key=%s',(other,key))
            self.assertIsNone(read()['现场X'])
            self.assertEqual(read()['匹配状态'],'待核对')

    def test_archive_idempotence_and_cross_run_conflicts(self):
        run=self.db.insert('vehicle_run',{'status':'测试'})
        kw=dict(run_id=run,channel='mech',source_key=uuid4().hex*2,captured_at=None,event_key=str(uuid4()),
                corner_no=None,pallet_seq=2,phase='pick',archive_status='copying')
        file=dict(source_relpath='one/two/image.png',archive_relpath=None,size_bytes=32,archived_at=None)
        group=self.db.sync_capture_archive(**kw,files=[file])
        when=datetime(2026,12,9,8,9,10,123000)
        file.update(archive_relpath='2026_12_09+123/mech/one/two/image.png',archived_at=when)
        self.assertEqual(self.db.sync_capture_archive(**(kw|dict(archive_status='complete')),files=[file]),group)
        with self.assertRaises(ValueError):
            self.db.sync_capture_archive(**(kw|dict(run_id=run+1000)), files=[file])
        with self.assertRaises(ValueError):
            self.db.sync_capture_archive(**(kw|dict(source_key=uuid4().hex*2)), files=[file])
        with self.assertRaises(ValueError):
            self.db.sync_capture_archive(**kw,files=[file|dict(source_relpath='../bad')])
        rows=self.db._run_sql('SELECT * FROM capture_archive_file WHERE capture_id=%s',(group,),fetch=True)
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0]['archived_at'],when)

    def test_historical_capture_time_only_comes_from_valid_device_filenames(self):
        timestamp = datetime(2024,2,29,23,59,58,321000)
        run=self.db.insert('vehicle_run',{'start_time':timestamp})
        devices = {
            'radar':('radar_measure','point_cloud_path','v_radar_result','测量编号','source_captured_at'),
            'hik':('hik_photo','photo_path','v_hik_result','照片编号','source_captured_at'),
            'mech':('pallet_task','pick_photo_path','v_mech_pick_result','托盘编号','pick_source_captured_at'),
        }
        samples = [
            ('radar','LaserData-socket1-2024-02-29-23-59-58-321.pcd',timestamp),
            ('radar','radar_20240229_235958_321.pcd',timestamp),
            ('radar','LaserData-socket1-2024-02-29-23-59-58.pcd',timestamp.replace(microsecond=0)),
            ('hik',r'20240229\intensity\hk_20240229_235958_321589.png',timestamp),
            ('mech',r'20240229\camera-color\rgb_image_20240229_235958_321.jpg',timestamp),
            ('hik',r'20240229\intensity\run128_corner1_20240229_235958_321.png',None),
            ('hik','random/old_20240229_235958_321.png',None),
            ('radar','other_20240229_235958_321.pcd',None),
            ('radar','LaserData-socket1-2023-02-29-23-59-58.pcd',None),
            ('mech','rgb_image_20241131_235958_321.jpg',None),
            ('mech','rgb_image_20241301_235958_321.jpg',None),
            ('mech','rgb_image_20241201_246100_321.jpg',None),
            ('mech','rgb_image_20240229_235958_321x.jpg',None),
            ('radar','no-time.pcd',None),
        ]
        for kind,path,expected in samples:
            with self.subTest(path=path):
                table,field,view,key,new_column = devices[kind]
                pk=self.db.insert(table,dict(run_id=run,**{field:path}))
                row=self.db.fetch(view,where=f'`{key}`=%s',params=(pk,))[0]
                self.assertEqual(row['采集时间'],expected)
                original_pk={'radar':'measure_id','hik':'photo_id','mech':'pallet_id'}[kind]
                unchanged=self.db.fetch(table,where=f'`{original_pk}`=%s',params=(pk,))[0]
                self.assertIsNone(unchanged[new_column])

