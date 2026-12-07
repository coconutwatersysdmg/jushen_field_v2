"""Background arrivals keep user navigation while continuing async processing."""
import os,unittest
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
from PySide6.QtGui import QImage
import test_native_ui_layout as helpers


class BackgroundNavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):helpers.NativeLayoutTests.setUpClass()

    def setUp(self):
        self.case=helpers.NativeLayoutTests();self.case.setUp()

    def tearDown(self):self.case.tearDown()

    def test_all_pages_stay_selected_when_each_source_arrives_or_finishes(self):
        window=self.case.window()
        self.assertFalse(hasattr(window,'cb_autotab'))
        for index in range(6):
            window.center_tab_bar.setCurrentIndex(index)
            state=(window.camera_workspace.device,window.camera_workspace.mech.phase)
            with self.subTest(tab=index):
                window._on_camera_ready('hik-new.png','hik')
                window._on_camera_ready('mech-new.png','mech')
                window._on_lidar_queued('auto-new.pcd',dict(source_mode='automatic',measure_id=index+1,run_id=42))
                window._on_radar_ready('auto-new.pcd',dict(input_source='automatic',success=True,lidar_measure_id=index+1))
                for step in ('S2','S4','S6','S9'):window._on_result_ready(step)
                self.assertEqual(window.center_tab_bar.currentIndex(),index)
                self.assertEqual(window.comparison_stack.currentIndex(),index)
                self.assertEqual((window.camera_workspace.device,window.camera_workspace.mech.phase),state)
                self.assertTrue(window._latest_auto_result['success'])

    def test_new_place_capture_computes_and_displays_in_background_while_user_views_pick(self):
        import cv2
        with TemporaryDirectory() as folder:
            photo=Path(folder)/'place.png';cv2.imencode('.png',np.zeros((30,20,3),np.uint8))[1].tofile(photo)
            self.case.db.tables['pallet_task']=[dict(pallet_id=1,run_id=42,round_no=1)]
            window=self.case.window();window.center_tab_bar.setCurrentIndex(3)
            view=window.camera_workspace.mech;view.select_round(1)
            row=dict(pallet_id=2,run_id=42,round_no=2,place_photo_path=str(photo),place_capture_x=1,
                place_capture_y=2,place_capture_z=3,place_capture_r=4)
            self.case.db.tables['pallet_task'].append(row)
            with patch.object(window.mech_store,'register',return_value=row):
                window.receive_mech_capture(str(photo),'place',run_id=42,row_no=1,side='left')
            jobs=window.camera_workspace.processor.jobs
            job=next(j for j in jobs if j['phase']=='place' and j['round_no']==2)
            self.assertTrue(job['run_algorithm'])
            self.assertEqual((window.center_tab_bar.currentIndex(),view.phase,view._selected_round),(3,'pick',1))
            payload=dict(job=job,rgb=np.zeros((30,20,3),np.uint8),prediction=dict(task='offset',status='success'),
                world_result=dict(world_ready=False,status='not_ready',message='test background result'),elapsed_s=.1)
            with patch.object(window.mech_store,'save_prediction',return_value=True) as save:
                window.camera_workspace._on_processed(payload);save.assert_called_once_with(payload)
            self.assertIn(('place',2),view._results)
            self.assertFalse(view.pages['place'].cards[2].image.image.isNull())
            self.assertEqual((window.center_tab_bar.currentIndex(),view.phase,view._selected_round),(3,'pick',1))
            window.center_tab_bar.setCurrentIndex(4);view.select_round(2)
            self.assertEqual(window.tb_monitor_compare.item(2,1).text(),'place.png')
            self.assertEqual(window.tb_monitor_compare.cellWidget(1,1).display_values,('1','2','3','4'))


if __name__=='__main__':unittest.main()
