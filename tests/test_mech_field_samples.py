import os,json,math
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np
from PySide6.QtCore import QObject,Signal
from PySide6.QtGui import QImage,QColor
from PySide6.QtWidgets import QApplication
from camera_workspace import CornerImageView
from services.camera_pose_runtime import CameraPoseRuntime,image_signature
from mech_camera_workspace import MechCameraWorkspace,PoseCoordinatesGrid
from services.mech_field_samples import load_field_samples

class Processor(QObject):
    completed=Signal(dict)
    def __init__(self):super().__init__();self.jobs=[]
    def submit(self,job):self.jobs.append(job)

class SamplesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def fixture(self,root,count=1):
        root=Path(root);serial='CAM01'
        for name in (serial+'-color',serial+'-depth',serial+'-flange_pose',serial+'-EyeInHand-2025-07-25','properties'):(root/name).mkdir()
        calib=root/(serial+'-EyeInHand-2025-07-25')
        (calib/'intri_param.json').write_text(json.dumps(dict(camera_id=serial)),encoding='utf-8')
        (calib/'extri_param.json').write_text(json.dumps(dict(is_eye_in_hand=True)),encoding='utf-8')
        for i in range(count):
            stamp=f'20261021_124300_{i:03}'
            image=QImage(200,150,QImage.Format.Format_RGB888);image.fill(QColor('gray'))
            image.save(str(root/(serial+'-color')/f'rgb_image_{stamp}.jpg'))
            image.save(str(root/(serial+'-depth')/f'depth_image_{stamp}.png'))
            (root/(serial+'-flange_pose')/f'flange_pose_{stamp}.json').write_text(json.dumps([3.2,6.3,.95,math.sqrt(.5),0,0,math.sqrt(.5)]))
            (root/'properties'/f'property_{stamp}.json').write_text('{"values":[[]]}')
        return root

    def test_bundle_pairs_timestamp_and_keeps_raw_pose_and_calibration(self):
        with TemporaryDirectory() as folder:
            root=self.fixture(folder,2);rows=load_field_samples(root)
            self.assertEqual(len(rows),2)
            first=rows[0]
            self.assertIn('000',first['photo_path']);self.assertIn('000',first['depth_path'])
            self.assertEqual(first['capture_xyzr_mm_deg'][:3],[3200,6300,950])
            self.assertAlmostEqual(first['capture_xyzr_mm_deg'][3],90)
            self.assertEqual(len(first['flange_pose_xyz_wxyz_m']),7)
            self.assertIsNone(first['site_pick_xyz_mm'])
            self.assertTrue(Path(first['intri_path']).is_file())
            self.assertNotIn('phase',first);self.assertNotIn('row_no',first)

    def test_twenty_four_preview_slots_do_not_replace_live_data(self):
        with TemporaryDirectory() as folder:
            root=self.fixture(folder,24);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                live=dict(pallet_id=1,run_id=42,round_no=1,pick_capture_x=123)
                view.sync([live],42,default_count=3)
                self.assertEqual(len(view.pages['pick'].cards),24)
                view.show_preview(load_field_samples(root),source=root)
                for number in range(1,25):
                    view.select_round(number)
                    self.assertEqual(view.current_record['pick_capture_x'],3200)
                    self.assertTrue(view.current_record['_sample_preview'])
                    self.assertEqual(len(view.pages['place'].cards),24)
                view.sync([dict(live,pick_capture_x=456)],42)
                self.assertTrue(view.preview_active)
                view.end_preview()
                self.assertFalse(view.preview_active)
                self.assertEqual(view.current_record['pick_capture_x'],456)
                self.assertEqual(view.current_record['run_id'],42)
            finally:view.shutdown()

    def test_xyz_grid_has_no_rotation_column(self):
        grid=PoseCoordinatesGrid(axes='XYZ');grid.set_pose([1,2,3,4])
        self.assertEqual(grid.axes,tuple('XYZ'));self.assertEqual(grid.display_values,('1','2','3'));grid.close()

    def test_mech_landscape_rotates_clockwise_without_rewriting_source(self):
        import cv2
        with TemporaryDirectory() as folder:
            path=Path(folder)/'image.png';pixels=np.zeros((2,3,3),np.uint8);pixels[0,0]=(0,0,255)
            cv2.imencode('.png',pixels)[1].tofile(path);before=path.read_bytes()
            result=CameraPoseRuntime().process(dict(device='mech',path=str(path),signature=image_signature(path)))
            self.assertEqual(result['rgb'].shape,(3,2,3))
            self.assertEqual(result['rgb'][0,1].tolist(),[255,0,0])
            self.assertEqual(path.read_bytes(),before)

    def test_fullsize_view_rejects_replacement_source_and_keeps_accepted_image(self):
        with TemporaryDirectory() as folder:
            path=Path(folder)/'shot.png';accepted=QImage(80,100,QImage.Format.Format_RGB888);accepted.fill(QColor('red'));accepted.save(str(path))
            view=CornerImageView();view.set_image(accepted);view.source_path=str(path);view.source_signature=image_signature(path)
            replacement=QImage(81,100,QImage.Format.Format_RGB888);replacement.fill(QColor('blue'));replacement.save(str(path))
            self.assertEqual(view.full_image().pixelColor(0,0),QColor('red'));view.close()

    def test_three_rows_fit_viewport_and_portrait_image_has_no_vertical_padding(self):
        view=MechCameraWorkspace(Processor(),CornerImageView);page=view.pages['pick']
        try:
            page.resize(780,620);page.show();view.sync([],None);self.app.processEvents()
            height=page.scroll.viewport().height();card=page.cards[1]
            self.assertLessEqual(3*card.height(),height)
            self.assertLess(height-3*card.height(),3)
            self.assertEqual(page.grid.verticalSpacing(),0)
            image=QImage(150,200,QImage.Format.Format_RGB888);image.fill(QColor('gray'));card.image.set_image(image)
            rect=card.image.image_rect()
            self.assertLess(abs(rect.top()),1)
            self.assertLess(abs(rect.height()-card.image.height()),1)
        finally:view.shutdown()

if __name__=='__main__':unittest.main()
