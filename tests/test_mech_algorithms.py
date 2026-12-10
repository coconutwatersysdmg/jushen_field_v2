import os,json,unittest
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
import cv2


class AlgorithmTests(unittest.TestCase):
    def fixture(self,root):
        root=Path(root);stamp='20261019_105022_018';serial='CAM'
        for name in (serial+'-color/partA',serial+'-depth/partA',serial+'-flange_pose/different',serial+'-EyeInHand-2025-01-01'):(root/name).mkdir(parents=True)
        photo=root/(serial+'-color/partA')/f'rgb_image_{stamp}.png'
        cv2.imencode('.png',np.zeros((7,9,3),np.uint8))[1].tofile(photo)
        depth=np.full((7,9),1000,dtype='<f4').view(np.uint8).reshape(7,9,4)
        cv2.imencode('.png',depth)[1].tofile(root/(serial+'-depth/partA')/f'depth_image_{stamp}.png')
        (root/(serial+'-flange_pose/different')/f'flange_pose_{stamp}.json').write_text(json.dumps([1,2,3,1,0,0,0]))
        c=root/(serial+'-EyeInHand-2025-01-01')
        K=dict(intrinsic=[10,10,4,3],dist_coefficients=[0]*5,image_size=[9,7])
        (c/'intri_param.json').write_text(json.dumps(dict(camera_id=serial,intrinsic_2d_camera=K,intrinsic_3d_camera=K,intrinsic_cam3d_in_cam2d=[0,0,0,1,0,0,0])))
        (c/'extri_param.json').write_text(json.dumps(dict(depthInBase=[.1,0,0,1,0,0,0],is_eye_in_hand=True,depthToCloud_offset={},segment_params=dict(image_size=[9,7]))))
        return photo

    def test_nested_bundle_matches_timestamp_across_different_subfolder_names(self):
        from services.mech_field_samples import load_field_samples,resolve_field_sample
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);rows=load_field_samples(folder)
            self.assertEqual(len(rows),1);self.assertTrue(Path(rows[0]['depth_path']).is_file())
            self.assertEqual(rows[0]['flange_pose_xyz_wxyz_m'][:3],[1,2,3])
            self.assertEqual(resolve_field_sample(photo)['timestamp'],rows[0]['timestamp'])

    def test_png_float_depth_and_eye_in_hand_use_correct_units_and_rotation(self):
        from services.mech_field_samples import resolve_field_sample
        from services.mech_geometry import locate_pick_center
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);bundle=resolve_field_sample(photo)
            result=locate_pick_center(dict(success=True,center_x=3,center_y=4),bundle,(9,7),True)
            self.assertTrue(result['world_ready'],result)
            np.testing.assert_allclose(result['world_xyz_mm'],[1100,2000,4000],atol=1e-5)

    def test_missing_depth_and_rejected_holes_do_not_make_world_coordinates(self):
        from services.mech_geometry import locate_pick_center
        self.assertFalse(locate_pick_center(dict(success=True,center_x=1,center_y=2),None,(9,7),False)['world_ready'])
        self.assertFalse(locate_pick_center(dict(success=False,status='review'),{},(9,7),False)['world_ready'])

    def test_resized_rgb_is_not_used_with_original_intrinsics(self):
        from services.mech_field_samples import resolve_field_sample
        from services.mech_geometry import locate_pick_center
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);bundle=resolve_field_sample(photo)
            self.assertFalse(locate_pick_center(dict(success=True,center_x=8,center_y=6),bundle,(18,14),False)['world_ready'])

    def test_duplicate_rgb_timestamp_is_rejected(self):
        from services.mech_field_samples import load_field_samples
        import shutil
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);second=photo.parent.parent/'partB';second.mkdir();shutil.copy2(photo,second/photo.name)
            with self.assertRaises(ValueError):load_field_samples(folder)

    def test_record_uses_actual_capture_time_from_bundle(self):
        from services.mech_capture_store import MechCaptureStore
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);rows=[]
            class DB:
                def fetch(self,*a,**k):return rows
                def insert(self,*args):rows.append(args[-1]);return 1
            row=MechCaptureStore(DB()).register(photo,'pick',run_id=7,row_no=1,side='right')
            self.assertEqual(row['pick_captured_at'],'2026-10-19T10:50:22.018')

    def test_runtime_infers_before_thumbnail_and_reuses_correct_models_by_phase(self):
        from services.pallet_vision_runtime import PalletVisionRuntime
        calls=[];created=[];hole_calls=[]
        def hole_detect(image):
            hole_calls.append(image.size)
            return dict(task='center',success=False,status='review',unit='px',failure_reason='check')
        runtime=PalletVisionRuntime(
            detector_factory=lambda task:(created.append(task) or object()),
            hole_detector=hole_detect)
        def detect(source,task,**kw):
            calls.append((source.size,task));return dict(task=task,success=False,status='review',unit='px',failure_reason='check')
        bgr=np.zeros((1500,2000,3),np.uint8)  # 竖图数组；pick 会还原成横图喂整图模型
        with patch('algorithm_modules.pallet_vision_module.common.engine.detect',side_effect=detect):
            runtime.process(bgr,'pick');runtime.process(bgr,'pick');runtime.process(bgr,'place')
        # pick 走注入的整图双孔检测器（横图 2000x1500），place 走 direct.pt 竖图链路
        self.assertEqual(hole_calls,[(2000,1500),(2000,1500)])
        self.assertEqual([t for size,t in calls],['offset'])
        self.assertTrue(all(size==(1500,2000) for size,t in calls))
        self.assertEqual(created,['offset'])

    def test_preview_pixels_do_not_write_database_and_pixel_center_is_not_xyz(self):
        from services.mech_capture_store import MechCaptureStore
        from services.camera_pose_runtime import image_signature
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);row=dict(pallet_id=1,run_id=7,round_no=1,pick_photo_path=str(photo),pick_image_signature=image_signature(photo))
            class DB:
                def fetch(self,*a,**k):return [row.copy()]
                def update(self,*a):row.update(a[-1])
            store=MechCaptureStore(DB());job=dict(device='mech',phase='pick',path=str(photo),signature=image_signature(photo),record=row.copy(),model_signature='m')
            from services.pallet_vision_runtime import PalletVisionRuntime
            job['model_signature']=PalletVisionRuntime.model_signature('pick')
            result=dict(job=job,prediction=dict(success=True,task='center',unit='px',center_x=12,center_y=34),world_result=dict(world_ready=False),elapsed_s=.1)
            self.assertTrue(store.save_prediction(result));self.assertIsNone(row.get('pick_result_x'))
            job['record']['_sample_preview']=True
            self.assertFalse(store.save_prediction(result))

    def test_changed_capture_pose_cannot_receive_old_world_result(self):
        from services.mech_capture_store import MechCaptureStore
        from services.camera_pose_runtime import image_signature
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);row=dict(pallet_id=1,run_id=7,round_no=1,pick_photo_path=str(photo),pick_image_signature=image_signature(photo),pick_capture_x=123)
            class DB:
                def fetch(self,*a,**k):return [row.copy()]
                def update(self,*a):raise AssertionError('stale result written')
            old=dict(row,pick_capture_x=1)
            job=dict(device='mech',phase='pick',path=str(photo),signature=image_signature(photo),record=old,model_signature='m')
            self.assertFalse(MechCaptureStore(DB()).save_prediction(dict(job=job,prediction={},world_result=dict(world_ready=True,world_xyz_mm=[1,2,3]))))

    def test_live_is_automatic_and_preview_needs_explicit_phase_run(self):
        from PySide6.QtWidgets import QApplication
        from PySide6.QtCore import QObject,Signal
        from camera_workspace import CornerImageView
        from mech_camera_workspace import MechCameraWorkspace
        from services.mech_field_samples import resolve_field_sample
        class Processor(QObject):
            completed=Signal(dict)
            def __init__(self):super().__init__();self.jobs=[];self.cancelled=[]
            def submit(self,job):self.jobs.append(job)
            def cancel_mech_waiting(self,**kwargs):self.cancelled.append(kwargs)
        app=QApplication.instance() or QApplication([])
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view.sync([dict(pallet_id=1,run_id=7,round_no=1,pick_photo_path=str(photo))],7)
                self.assertTrue(processor.jobs[-1]['run_algorithm'])
                view.show_preview([resolve_field_sample(photo)],source=folder)
                self.assertNotIn(dict(scope=7),processor.cancelled)
                self.assertFalse(any(j['run_algorithm'] for j in processor.jobs[-2:]))
                view.run_preview_algorithm('pick')
                self.assertTrue(processor.jobs[-1]['run_algorithm']);self.assertEqual(processor.jobs[-1]['phase'],'pick')
                self.assertNotIn('place',view._preview_inference)
                count=len(processor.jobs);view.run_preview_algorithm('pick')
                self.assertGreater(len(processor.jobs),count)
                view.end_preview();self.assertIn(dict(preview_only=True),processor.cancelled)
            finally:view.shutdown()

    def test_legacy_photo_record_resolves_same_bundle_for_store_and_consumer(self):
        from services.mech_capture_store import MechCaptureStore,saved_prediction
        from services.mech_field_samples import record_bundle,bundle_signature,capture_context_signature
        from services.pallet_vision_runtime import PalletVisionRuntime
        from services.camera_pose_runtime import image_signature
        from flow import FlowEngine
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder)
            row=dict(pallet_id=1,run_id=7,round_no=1,pick_photo_path=str(photo),pick_image_signature=image_signature(photo))
            class DB:
                def fetch(self,*a,**k):return [row]
                def update(self,*args):row.update(args[-1])
            job=dict(device='mech',phase='pick',path=str(photo),signature=image_signature(photo),record=row.copy(),
                model_signature=PalletVisionRuntime.model_signature('pick'),context_signature=capture_context_signature(row,'pick'),
                bundle_signature=bundle_signature(record_bundle(row,'pick')))
            result=dict(job=job,prediction=dict(success=True,task='center'),
                world_result=dict(world_ready=True,world_xyz_mm=[1,2,3],unit='mm',coordinate_frame='plc_base'))
            self.assertTrue(MechCaptureStore(DB()).save_prediction(result))
            self.assertTrue(saved_prediction(row,'pick'));self.assertTrue(FlowEngine._pick_result_ready(row))
            depth=record_bundle(row,'pick')['depth_path'];pixels=np.full((7,9),1200,dtype='<f4').view(np.uint8).reshape(7,9,4)
            cv2.imencode('.png',pixels)[1].tofile(depth)
            self.assertFalse(saved_prediction(row,'pick'));self.assertFalse(FlowEngine._pick_result_ready(row))

    def test_preview_queue_cancellation_keeps_live_and_hik_jobs(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from services.camera_pose_runtime import CameraImageProcessor
        processor=CameraImageProcessor(runtime=SimpleNamespace(model_signature=lambda:'m'))
        preview,live,hik=Future(),Future(),Future()
        processor._pending={preview:dict(device='mech',record=dict(_sample_preview=True)),
                            live:dict(device='mech',record={}),hik:dict(device='hik',record={})}
        try:
            processor.cancel_mech_waiting(preview_only=True)
            self.assertTrue(preview.cancelled());self.assertFalse(live.cancelled());self.assertFalse(hik.cancelled())
        finally:processor._pending={};processor.shutdown()

    def test_live_depth_change_invalidates_ui_store_and_workflow_results(self):
        from PySide6.QtWidgets import QApplication
        from PySide6.QtCore import QObject,Signal
        from PySide6.QtGui import QImage
        from camera_workspace import CornerImageView
        from mech_camera_workspace import MechCameraWorkspace
        from services.mech_capture_store import MechCaptureStore,saved_prediction
        from services.mech_field_samples import bundle_signature,record_bundle
        from services.pallet_vision_runtime import PalletVisionRuntime
        from flow import FlowEngine
        class Processor(QObject):
            completed=Signal(dict)
            def __init__(self):super().__init__();self.jobs=[]
            def submit(self,job):self.jobs.append(job)
            def mech_model_signature(self,*args):return PalletVisionRuntime.model_signature(*args)
        class DB:
            def __init__(self):self.rows=[]
            def fetch(self,*a,**k):return self.rows
            def insert(self,table,fields):self.rows.append(dict(fields,pallet_id=1));return 1
            def update(self,*args):self.rows[0].update(args[-1])
        app=QApplication.instance() or QApplication([])
        with TemporaryDirectory() as folder:
            photo=self.fixture(folder);db=DB();store=MechCaptureStore(db)
            store.register(photo,'pick',run_id=7,row_no=1,side='right')
            processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view.sync(db.rows,7);job=processor.jobs[-1]
                job['bundle_signature']=bundle_signature(record_bundle(job['record'],'pick'))
                payload=dict(job=job,prediction=dict(success=True,task='center',status='success',unit='px'),
                    world_result=dict(world_ready=True,world_xyz_mm=[1,2,3],unit='mm',coordinate_frame='plc_base'),elapsed_s=.1)
                self.assertTrue(store.save_prediction(payload))
                view.on_processed(payload,QImage(str(photo)))
                self.assertTrue(view.current_output['world_result']['world_ready'])
                self.assertTrue(saved_prediction(db.rows[0],'pick'))
                self.assertTrue(FlowEngine._pick_result_ready(db.rows[0]))
                bundle=record_bundle(db.rows[0],'pick')
                pixels=np.full((7,9),1200,dtype='<f4').view(np.uint8).reshape(7,9,4)
                cv2.imencode('.png',pixels)[1].tofile(bundle['depth_path'])
                self.assertEqual(view.current_output,{})
                self.assertFalse(saved_prediction(db.rows[0],'pick'))
                self.assertFalse(FlowEngine._pick_result_ready(db.rows[0]))
                self.assertFalse(store.save_prediction(payload))
                count=len(processor.jobs);view.sync(db.rows,7);self.assertGreater(len(processor.jobs),count)
            finally:view.shutdown()


if __name__=='__main__':unittest.main()
