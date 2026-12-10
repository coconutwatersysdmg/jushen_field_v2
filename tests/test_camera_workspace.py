import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch
import numpy as np
from PySide6.QtCore import QObject,Signal
from PySide6.QtGui import QImage,QColor
from PySide6.QtWidgets import QApplication

from services.camera_pose_runtime import CameraPoseRuntime,image_signature
from services.camera_capture_store import CameraCaptureStore
from camera_workspace import CameraWorkspace,CornerImageView


class Processor(QObject):
    completed=Signal(dict)
    model_signature='test-model'
    def __init__(self):super().__init__();self.jobs=[]
    def submit(self,job):self.jobs.append(job)
    def cancel_waiting(self):pass
    def shutdown(self):pass


class CameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def images(self,folder,count=8,run=1):
        result=[]
        for i in range(1,count+1):
            path=Path(folder)/f'image-{run}-{i}.png'
            image=QImage(100,60,QImage.Format.Format_RGB888);image.fill(QColor('gray'));image.save(str(path))
            result.append(dict(photo_id=run*100+i,run_id=run,corner_no=i,photo_path=str(path)))
        return result

    def test_out_of_order_point_bindings_and_single_highlow_switch(self):
        with TemporaryDirectory() as folder:
            rows=self.images(folder);processor=Processor();view=CameraWorkspace(processor=processor)
            try:
                view.sync(list(reversed(rows)),[],run_id=1,board_result={'is_high_low_board':True})
                self.assertEqual(len(processor.jobs),8)
                for i in range(1,9):
                    item=view.board_grid.indexOf(view.cards[f'P{i}'])
                    row,col,_,_=view.board_grid.getItemPosition(item)
                    self.assertEqual((row,col),((i-1)//2,0 if i%2 else 2))
                    self.assertEqual(view._jobs[f'P{i}']['record']['corner_no'],i)
                view.sync(rows,[],run_id=1,board_result={'is_high_low_board':True})
                self.assertEqual(len(processor.jobs),8)
                view.sync(rows[:4],[],run_id=1,board_result={'is_high_low_board':False})
                self.assertTrue(view.cards['P5'].isHidden());self.assertNotIn('P5',view._bindings)
            finally:view.shutdown()

    def test_new_workflow_rejects_old_completion_and_unbound_photo_is_not_guessed(self):
        with TemporaryDirectory() as folder:
            rows=self.images(folder,1,1);new=self.images(folder,1,2)
            processor=Processor();view=CameraWorkspace(processor=processor)
            try:
                view.receive_image(rows[0]['photo_path'],'hik')
                view.sync([],[],run_id=1,board_result={'is_high_low_board':False})
                # An unbound image can run pixel inference before it belongs to a vehicle.
                self.assertEqual(len(processor.jobs), 1)
                self.assertTrue(processor.jobs[0].get('precompute'))
                self.assertFalse(processor.jobs[0]['record'])
                self.assertFalse(view._bindings)
                view.sync(rows,[],run_id=1);old=processor.jobs[-1]
                view.sync(rows+new,[],run_id=2)
                view._on_processed(dict(job=old,rgb=np.zeros((60,100,3),dtype=np.uint8),prediction={'detections':[]}))
                self.assertTrue(view.cards['P1'].view.image.isNull())
                self.assertEqual(view._bindings['P1']['run_id'],2)
            finally:view.shutdown()

    def test_marker_uses_original_image_coordinates_with_letterboxing(self):
        image=QImage(1000,500,QImage.Format.Format_RGB888);image.fill(QColor('gray'))
        view=CornerImageView();view.resize(300,300);view.set_image(image,[500,250])
        self.assertEqual((view.marker_position().x(),view.marker_position().y()),(150,158))
        pixel=view.grab().toImage().pixelColor(150,158)
        self.assertGreater(pixel.green(),170);self.assertLess(pixel.red(),50)
        view.resize(600,300)
        self.assertEqual((view.marker_position().x(),view.marker_position().y()),(300,158))
        view.close()

    def test_16bit_tiff_visible_before_prediction_and_survives_failed_geometry(self):
        import cv2
        with TemporaryDirectory() as folder:
            path = Path(folder) / '角点强度.tiff'
            source = np.tile(np.linspace(16, 1023, 160, dtype=np.uint16), (80, 1))
            cv2.imencode('.tiff', source)[1].tofile(path)
            original_bytes = path.read_bytes()
            row = dict(photo_id=7, run_id=10, corner_no=7, photo_path=str(path))
            processor = Processor()
            workspace = CameraWorkspace(processor=processor)
            try:
                workspace.sync([row], [], run_id=10, board_result={'is_high_low_board': True})
                card = workspace.cards['P7'].view
                deadline = time.monotonic() + 5
                while card.image.isNull() and time.monotonic() < deadline:
                    self.app.processEvents()
                    time.sleep(.01)
                self.assertEqual((card.image.width(), card.image.height()), (160, 80))
                self.assertGreater(card.image.pixelColor(159, 30).red() - card.image.pixelColor(0, 30).red(), 220)
                card.mouseDoubleClickEvent(None)
                self.assertTrue(card._detail_dialog.isVisible())
                self.assertFalse(card._detail_dialog.isModal())
                old_job = processor.jobs[-1]
                workspace._on_processed(dict(job=old_job, rgb=None, error='无配套几何'))
                self.assertFalse(card.image.isNull())
                workspace._on_processed(dict(job=old_job, rgb=None, prediction={'detections':[dict(pixel_xy=[80, 40])]}))
                self.assertEqual(card.pixel, [80, 40])
                self.assertEqual(card._detail_image.pixel, [80, 40])
                old_image = card.image
                workspace.sync([], [], run_id=11)
                self.assertIsNone(card._detail_dialog)
                workspace._on_preview('P7', old_job['preview_key'], old_image)
                self.assertTrue(card.image.isNull())
                self.assertEqual(path.read_bytes(), original_bytes)
            finally:
                workspace.shutdown()

    def test_mech_images_decode_without_hik_pose_calls(self):
        with TemporaryDirectory() as folder:
            row=self.images(folder,1)[0];runtime=CameraPoseRuntime()
            class Detector:
                def predict_array(self,*a,**k):raise AssertionError('Mech image must not use Hik YOLO')
            runtime._detector=Detector()
            result=runtime.process(dict(path=row['photo_path'],signature=image_signature(row['photo_path']),device='mech'))
            self.assertEqual(result['rgb'].shape,(100,60,3));self.assertFalse(result['prediction'])

    def test_live_pick_shows_its_photo_before_inference_and_keeps_it_on_failure(self):
        with TemporaryDirectory() as folder:
            path = self.images(folder, 1)[0]['photo_path']
            row = dict(run_id=9, pallet_id=81, round_no=1, _pick_event_key='fork-A',
                       pick_photo_path=path, pick_image_signature=image_signature(path))
            processor = Processor()
            workspace = CameraWorkspace(processor=processor)
            try:
                workspace.sync([], [row], run_id=9, strict_scope=True)
                card = workspace.mech.pages['pick'].cards[1].image
                deadline = time.monotonic() + 5
                while card.image.isNull() and time.monotonic() < deadline:
                    self.app.processEvents()
                    time.sleep(.01)
                self.assertEqual((card.image.width(), card.image.height()), (60, 100))
                self.assertEqual(card.image.pixelColor(0, 0).rgb(), QColor('gray').rgb())
                job, = processor.jobs
                workspace._on_processed(dict(job=job, rgb=None, error='识别失败'))
                self.assertFalse(card.image.isNull())
                self.assertEqual(card.image.pixelColor(0, 0).rgb(), QColor('gray').rgb())

                workspace.sync([], [], run_id=10, strict_scope=True)
                workspace._on_processed(dict(job=job, rgb=np.ones((4, 4, 3), dtype=np.uint8)))
                self.assertTrue(card.image.isNull())
            finally:
                workspace.shutdown()

    def test_runtime_reuses_detector_and_valid_cached_predictions(self):
        with TemporaryDirectory() as folder:
            row=self.images(folder,1)[0];runtime=CameraPoseRuntime();calls=[]
            class Detector:
                def predict_array(self,image,**kwargs):
                    calls.append(image.shape);return {'detections':[dict(x=5.,y=6.,pixel_xy=[5.,6.],confidence=.9)]}
            runtime._detector=Detector()
            job=dict(path=row['photo_path'],signature=image_signature(row['photo_path']),device='hik')
            prediction=runtime.process(job)['prediction']
            cached=runtime.process(dict(job,cached_prediction=prediction))
            self.assertEqual(calls,[(60,100,3)]);self.assertTrue(cached['from_cache'])

    def test_fork_before_radar_previews_exact_photo_and_promotes_selection_by_event(self):
        with TemporaryDirectory() as folder:
            path = self.images(folder, 1)[0]['photo_path']
            early = dict(_pick_pending_vehicle=True, _pick_event_key='fork-A', run_id=9,
                         round_no=2, pick_photo_path=path, pick_capture_meta_json='{}')
            orphan = dict(run_id=None, round_no=1, pick_photo_path=path)
            processor = Processor()
            view = CameraWorkspace(processor=processor)
            view.mech.manual_capture_enabled = True
            completed = []
            view.captureProcessed.connect(completed.append)
            try:
                view.sync([], [orphan, early], strict_scope=True)
                job, = processor.jobs
                self.assertTrue(view.mech.awaiting_radar)
                self.assertEqual(set(view.mech._records), {2})
                self.assertIsNone(job['run_id'])
                self.assertFalse(job['run_algorithm'])
                view.mech.select_round(2)
                view._on_processed(dict(job=job, rgb=np.zeros((12, 20, 3), dtype=np.uint8)))
                self.assertFalse(view.mech.pages['pick'].cards[2].image.image.isNull())
                self.assertEqual(completed, [])
                view.mech.set_phase('place')
                self.assertFalse(view.mech.current_path)
                self.assertFalse(view.mech.observation_button.isEnabled())
                self.assertFalse(view.mech.arm_manual_button.isEnabled())
                view.mech.set_phase('pick')

                view.reset_live_scope(next_run=9)
                confirmed = dict(early, _pick_pending_vehicle=False, round_no=3, pallet_id=11)
                view.sync([], [confirmed], run_id=9, strict_scope=True)
                self.assertFalse(view.mech.awaiting_radar)
                self.assertEqual(view.mech.current_record['round_no'], 3)
                self.assertFalse(view.mech.pages['pick'].cards[3].image.image.isNull())
                self.assertTrue(processor.jobs[-1]['run_algorithm'])
                view._on_processed(dict(job=job, rgb=np.zeros((12, 20, 3), dtype=np.uint8)))
                self.assertTrue(view.mech.pages['pick'].cards[2].image.image.isNull())
                self.assertEqual(completed, [])
            finally:
                view.shutdown()

    def test_manual_field_observation_decodes_its_photo_without_starting_inference(self):
        with TemporaryDirectory() as folder:
            path = self.images(folder, 1)[0]['photo_path']
            record = dict(run_id=8, pallet_id=80, round_no=1, place_photo_path=path,
                          manual_note='实测完毕', manual_operator='测试')
            processor = Processor()
            view = CameraWorkspace(processor=processor)
            try:
                view.sync([], [record], run_id=8, board_result={'is_high_low_board': False}, strict_scope=True)
                job, = processor.jobs
                self.assertEqual(job['phase'], 'place')
                self.assertFalse(job['run_algorithm'])
                view._on_processed(CameraPoseRuntime().process(job))
                self.assertFalse(view.mech.pages['place'].cards[1].image.image.isNull())
                view.submit_archived_capture(record, 'mech', 'place')
                self.assertEqual(len(processor.jobs), 1)
            finally:
                view.shutdown()

    def test_pixel_result_is_saved_only_to_explicit_matching_photo(self):
        with TemporaryDirectory() as folder:
            row=self.images(folder,1)[0]
            class DB:
                def __init__(self):self.writes=[]
                def fetch(self,*args,**kwargs):return [row]
                def update(self,*args):self.writes.append(args)
            db=DB();store=CameraCaptureStore(db)
            job=dict(device='hik',record=dict(row),point_id='P1',path=row['photo_path'],signature=image_signature(row['photo_path']),model_signature='model')
            payload=dict(job=job,prediction={'detections':[dict(x=12.25,y=27.5,pixel_xy=[12.25,27.5],confidence=.9)]},elapsed_s=.1)
            self.assertTrue(store.save_prediction(payload))
            self.assertEqual(db.writes[-1][2],row['photo_id'])
            self.assertEqual(db.writes[-1][3]['pixel_u'],12.25)
            self.assertIsNone(db.writes[-1][3]['result_x'])
            changed=dict(job,record=dict(row,run_id=99))
            self.assertFalse(store.save_prediction(dict(payload,job=changed)))
            self.assertEqual(len(db.writes),1)


if __name__=='__main__':unittest.main()
