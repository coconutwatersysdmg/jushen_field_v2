import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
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

    def test_mech_images_decode_without_hik_pose_calls(self):
        with TemporaryDirectory() as folder:
            row=self.images(folder,1)[0];runtime=CameraPoseRuntime()
            class Detector:
                def predict_array(self,*a,**k):raise AssertionError('Mech image must not use Hik YOLO')
            runtime._detector=Detector()
            result=runtime.process(dict(path=row['photo_path'],signature=image_signature(row['photo_path']),device='mech'))
            self.assertEqual(result['rgb'].shape,(100,60,3));self.assertFalse(result['prediction'])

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
