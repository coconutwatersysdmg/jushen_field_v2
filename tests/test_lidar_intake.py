"""Lidar preparation contracts; no IPC connection or model inference."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest


class IntakeTests(unittest.TestCase):
    def test_startup_considers_only_latest_history_but_accepts_new_files(self):
        from lidar.file_intake import StablePcdIntake
        import os
        with TemporaryDirectory() as folder:
            files=[]
            for i in range(3):
                path=Path(folder)/f'{i}.pcd';path.write_bytes(b'cloud')
                os.utime(path,ns=(10**9*(i+1),10**9*(i+1)));files.append(path)
            intake=StablePcdIntake(stable_seconds=0);intake.prime(files)
            self.assertEqual(intake.ready(files,now=0),[files[-1]])
            intake.started(files[-1]);intake.finished(files[-1],success=True,now=1)
            new=Path(folder)/'new.pcd';new.write_bytes(b'new')
            self.assertEqual(intake.ready(files+[new],now=2),[new])

    def test_waits_for_finished_file_and_retries_failed_calculation(self):
        from lidar.file_intake import StablePcdIntake
        with TemporaryDirectory() as folder:
            path=Path(folder)/'scan.pcd';path.write_bytes(b'initial')
            intake=StablePcdIntake(stable_seconds=2,retry_seconds=10)
            self.assertEqual(intake.ready([path],now=0),[])
            self.assertEqual(intake.ready([path],now=1),[])
            self.assertEqual(intake.ready([path],now=2),[path])
            intake.started(path)
            self.assertEqual(intake.ready([path],now=3),[])
            intake.finished(path,success=False,now=3)
            self.assertEqual(intake.ready([path],now=12),[])
            self.assertEqual(intake.ready([path],now=13),[path])

    def test_success_is_persistent_but_updated_file_is_new(self):
        from lidar.file_intake import StablePcdIntake
        with TemporaryDirectory() as folder:
            path=Path(folder)/'scan.pcd';path.write_bytes(b'initial')
            state=Path(folder)/'state.json'
            intake=StablePcdIntake(stable_seconds=0,state_path=state)
            self.assertEqual(intake.ready([path],now=0),[path])
            intake.started(path);intake.finished(path,success=True,now=1)
            intake=StablePcdIntake(stable_seconds=0,state_path=state)
            self.assertEqual(intake.ready([path],now=2),[])
            path.write_bytes(b'updated and longer')
            self.assertEqual(intake.ready([path],now=3),[path])

    def test_file_changed_while_busy_is_not_marked_completed(self):
        from lidar.file_intake import StablePcdIntake
        with TemporaryDirectory() as folder:
            path=Path(folder)/'scan.pcd';path.write_bytes(b'initial')
            intake=StablePcdIntake(stable_seconds=0)
            intake.ready([path],now=0);intake.started(path)
            path.write_bytes(b'a different cloud')
            intake.finished(path,success=True,now=1)
            self.assertEqual(intake.ready([path],now=2),[path])


class RecordTests(unittest.TestCase):
    def result(self):
        return dict(success=True,is_high_low_board=True,coordinate_frame='world',
            coordinate_unit='mm',corner_points_xyz_mm=[[1,2,3]]*8,
            has_front_board=None,has_temporary_support=True,
            truck_rotation={'angle_deg':-1.},boards=[
                dict(board_label='label_2',length_mm=4000,width_mm=3000,height_mean_mm=1500,offset_angle_deg=2),
                dict(board_label='label_3',length_mm=9000,width_mm=3000,height_mean_mm=1100,offset_angle_deg=2)])

    def test_plc_fields_use_measured_angle_and_keep_unknown_values_missing(self):
        from lidar.records import build_result_fields
        fields=build_result_fields(self.result())
        self.assertEqual(fields['deflection_angle'],2)
        self.assertIsNone(fields['has_front_baffle'])
        self.assertEqual(fields['has_dunnage'],1)
        self.assertIsNone(fields['comp_axe1'])
        self.assertEqual(fields['front_board_length'],4000)
        self.assertEqual(fields['rear_board_length'],9000)
        self.assertEqual(len(json.loads(fields['corners_json'])),8)

    def test_result_keeps_full_computed_data_without_fake_site_reference(self):
        from lidar.records import build_result_fields
        result=self.result();fields=build_result_fields(result)
        self.assertEqual(json.loads(fields['algorithm_result_json']),result)
        self.assertNotIn('reference_result_json',fields)
        self.assertNotIn('hik_guide_json',fields)

    def test_source_time_comes_from_filename(self):
        from lidar.records import source_identity
        with TemporaryDirectory() as folder:
            path=Path(folder)/'LaserData-socket1-2025-09-14-12-28-45.pcd'
            path.write_bytes(b'cloud')
            info=source_identity(path)
            self.assertEqual(info['scan_time'],'2025-09-14T12:28:45')

    def test_job_keeps_original_workflow_id_when_new_workflow_arrives(self):
        from lidar.records import LidarRecordStore
        class DB:
            def __init__(self):self.rows={};self.next=0
            def insert(self,table,values):self.next+=1;self.rows[self.next]=dict(values);return self.next
            def update(self,table,column,key,values):self.rows[key].update(values)
        db=DB();records=LidarRecordStore(db)
        with TemporaryDirectory() as folder:
            a=Path(folder)/'first.pcd';b=Path(folder)/'second.pcd'
            a.write_bytes(b'a');b.write_bytes(b'b')
            first=records.begin(a,source_mode='automatic',run_id=17)
            second=records.begin(b,source_mode='automatic',run_id=18)
            records.complete(second,self.result());records.complete(first,self.result())
            self.assertEqual(db.rows[first['measure_id']]['run_id'],17)
            self.assertEqual(db.rows[second['measure_id']]['run_id'],18)

    def test_manual_history_does_not_create_or_switch_a_vehicle(self):
        from lidar.records import LidarRecordStore
        class DB:
            def insert(self,table,values):raise AssertionError('Demo must never insert')
        db=DB()
        with TemporaryDirectory() as folder:
            path=Path(folder)/'history.pcd';path.write_bytes(b'x')
            with self.assertRaisesRegex(ValueError,'手动演示'):
                LidarRecordStore(db).begin(path,source_mode='manual')


if __name__=='__main__':unittest.main()
