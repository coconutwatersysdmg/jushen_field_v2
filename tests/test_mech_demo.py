"""Replay uses production phase jobs but cannot write production records."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
from PySide6.QtCore import QObject
from PySide6.QtTest import QTest
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication
import test_mech_field_samples as sample_tests
from camera_workspace import CornerImageView
from mech_camera_workspace import MechCameraWorkspace
from services.mech_field_samples import load_field_samples


class Processor(QObject):
    def __init__(self):super().__init__();self.jobs=[];self.cancelled=[]
    def submit(self,job):self.jobs.append(job)
    def cancel_mech_waiting(self,**kw):self.cancelled.append(kw)


class MechDemoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def fixture(self,folder,count=20):return sample_tests.SamplesTests().fixture(folder,count)

    def test_color_folder_and_nested_rgb_folder_resolve_sibling_metadata(self):
        with TemporaryDirectory() as folder:
            root=self.fixture(folder,1)
            expected=load_field_samples(root)
            self.assertEqual(load_field_samples(root/'CAM01-color'),expected)
            sub=root/'CAM01-color'/'nested';sub.mkdir()
            (root/'CAM01-color'/Path(expected[0]['photo_path']).name).rename(sub/Path(expected[0]['photo_path']).name)
            found=load_field_samples(sub)
            self.assertEqual(found[0]['flange_path'],expected[0]['flange_path'])

    def test_replay_runs_exactly_40_events_right_before_left_and_retains_live_records(self):
        with TemporaryDirectory() as folder:
            root=self.fixture(folder,21);samples=load_field_samples(root)
            processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view.sync([dict(run_id=42,pallet_id=99,round_no=1,pick_capture_x=123)],42)
                view.start_simulation(samples,source=root)
                view.set_phase('place');view.select_round(7)
                observed=[]
                for i in range(40):
                    self.assertEqual(len(processor.jobs),i+1)
                    job=processor.jobs[-1]
                    observed.append((job['phase'],job['round_no'],job['focus_edge']))
                    self.assertEqual((view.phase,view._selected_round),('place',7))
                    self.assertTrue(job['record']['_sample_preview']);self.assertTrue(job['run_algorithm'])
                    self.assertEqual(job['path'],samples[i//2]['photo_path'])
                    view.on_processed(dict(job=job,prediction={}),QImage(10,10,QImage.Format.Format_RGB888))
                    view._simulation_timer.stop();view.advance_simulation()
                expected=[(phase,n,('left' if n%2 else 'right') if phase=='place' else None) for n in range(1,21) for phase in ('pick','place')]
                self.assertEqual(observed,expected)
                self.assertEqual(len(view._records),20);self.assertTrue(view.simulation_complete)
                self.assertEqual(set(view._results),{(p,n) for n in range(1,21) for p in ('pick','place')})
                view.end_preview();self.assertFalse(view.preview_active)
                self.assertEqual(view.current_record['pick_capture_x'],123)
                view.advance_simulation();self.assertEqual(len(processor.jobs),40)
            finally:view.shutdown()

    def test_paused_or_ended_replay_does_not_advance_on_late_completion(self):
        with TemporaryDirectory() as folder:
            root=self.fixture(folder);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view.start_simulation(load_field_samples(root),source=root);old=processor.jobs[-1]
                view.toggle_simulation_pause()
                view.on_processed(dict(job=old),QImage(10,10,QImage.Format.Format_RGB888))
                view.advance_simulation();self.assertEqual(len(processor.jobs),1)
                view.toggle_simulation_pause();view._simulation_timer.stop();view.advance_simulation()
                self.assertEqual(processor.jobs[-1]['phase'],'place')
                view.end_preview();view.on_processed(dict(job=old),QImage());view.advance_simulation()
                self.assertFalse(view.preview_active);self.assertEqual(len(processor.jobs),2)
            finally:view.shutdown()

    def test_monitor_focus_uses_upright_inner_edge_without_changing_raw_offsets(self):
        from services.pallet_vision_runtime import PalletVisionRuntime
        runtime=PalletVisionRuntime();raw=dict(task='offset',success=True,status='success',cargo=dict(success=True,box=[1,2,5,6],left_offset=7,right_offset=-3))
        for edge,value in (('left',7),('right',-3)):
            prediction,_,_=runtime.process(np.zeros((10,20,3),np.uint8),'place',cached_prediction=raw,focus_edge=edge)
            self.assertEqual(prediction['monitoring_focus']['edge'],edge)
            self.assertEqual(prediction['monitoring_focus']['offsets']['cargo'],value)
            self.assertEqual(prediction['cargo']['left_offset'],7)
            self.assertEqual(prediction['cargo']['right_offset'],-3)
            self.assertEqual(prediction['model_image_size'],[10,20])
        self.assertNotIn('monitoring_focus',raw)

    def test_qt_timer_advances_after_result_and_return_to_live_stops_it(self):
        with TemporaryDirectory() as folder:
            root=self.fixture(folder);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view._simulation_timer.setInterval(5)
                view.start_simulation(load_field_samples(root),source=root)
                QTest.qWait(20);self.assertEqual(len(processor.jobs),1)
                view.on_processed(dict(job=processor.jobs[-1]),QImage(10,10,QImage.Format.Format_RGB888))
                QTest.qWait(30);self.assertEqual(len(processor.jobs),2)
                self.assertEqual(processor.jobs[-1]['phase'],'place')
                self.assertEqual(view.phase,'pick')
                view.on_processed(dict(job=processor.jobs[-1]),QImage(10,10,QImage.Format.Format_RGB888))
                view.end_preview();QTest.qWait(20)
                self.assertEqual(len(processor.jobs),2);self.assertFalse(view.preview_active)
            finally:view.shutdown()

    def test_live_runtime_chooses_focus_from_actual_placement_not_cached_focus(self):
        from services.camera_pose_runtime import CameraPoseRuntime,image_signature
        with TemporaryDirectory() as folder:
            root=self.fixture(folder,1);photo=load_field_samples(root)[0]['photo_path']
            old=dict(task='offset',success=True,cargo=dict(success=True,box=[1,2,5,6],left_offset=7,right_offset=-3),
                monitoring_focus=dict(edge='left'))
            runtime=CameraPoseRuntime()
            for number,edge,value in ((1,'left',7),(2,'right',-3)):
                payload=runtime.process(dict(device='mech',phase='place',round_no=number,path=photo,
                    signature=image_signature(photo),run_algorithm=True,cached_prediction=old,record=dict(round_no=number)))
                focus=payload['prediction']['monitoring_focus']
                self.assertEqual(focus['edge'],edge);self.assertEqual(focus['offsets']['cargo'],value)

    def test_missing_pending_sample_is_skipped_without_stalling_replay(self):
        with TemporaryDirectory() as folder:
            root=self.fixture(folder);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view.start_simulation(load_field_samples(root),source=root);old=processor.jobs[-1]
                Path(old['path']).unlink()
                view.sync(*view._live_sync[:2],default_count=view._live_sync[2])
                view.on_processed(dict(job=old,error='missing sample'),QImage())
                self.assertIsNone(view._simulation_waiting)
                view._simulation_timer.stop();view.advance_simulation()
                self.assertEqual(view._simulation_index,2)
            finally:view.shutdown()


if __name__=='__main__':unittest.main()
