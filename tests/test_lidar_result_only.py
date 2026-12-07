"""Input PCDs go to inference only; the UI renders labeled final results."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import unittest
import numpy as np
from PySide6.QtWidgets import QApplication
from test_native_ui_layout import FakeCloudView


class FinalResultOnlyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def test_choosing_pcd_submits_once_without_reading_or_rendering_input(self):
        import lidar_workspace as module
        with patch.object(module,'LidarCloudView',FakeCloudView), TemporaryDirectory() as folder:
            source=Path(folder)/'input.pcd';source.write_bytes(b'not a preview')
            workspace=module.LidarWorkspace();submitted=[];workspace.submit_processing=submitted.append
            try:
                with patch.object(module.QFileDialog,'getOpenFileName',return_value=(str(source),'')), \
                     patch.object(module.np,'loadtxt',side_effect=AssertionError('Source must not be read by UI')):
                    workspace.choose_file()
                    self.assertEqual(submitted,[str(source)])
                    self.assertIsNone(workspace.view.cloud)
                    self.assertFalse(workspace._loading)
                    self.assertIs(workspace._page.preview_stack.currentWidget(),workspace._page.waiting)
                    self.assertFalse(hasattr(workspace,'raw_button'))
                    final=(np.array([[1.,2.,3.],[4.,5.,6.]]),np.array([2,1]))
                    workspace._processing_result(dict(success=True,pcd_path=str(source),_demo_cloud=final))
                    self.assertIs(workspace.view.cloud[0],final[0])
                    self.assertIs(workspace._page.preview_stack.currentWidget(),workspace.view)
            finally:workspace.close()

    def test_result_loader_rejects_pcd_before_file_io(self):
        import lidar_workspace as module
        worker=module.CloudLoader('raw.pcd');failures=[];loaded=[]
        worker.failed.connect(lambda *args:failures.append(args));worker.loaded.connect(lambda *args:loaded.append(args))
        with patch.object(module.np,'loadtxt',side_effect=AssertionError('No input PCD loading')):
            worker.run()
        self.assertTrue(failures);self.assertFalse(loaded)

    def test_unlabeled_clouds_cannot_reach_the_renderer(self):
        import lidar_workspace as module
        from lidar_cloud_view import LidarCloudView
        with patch.object(module,'LidarCloudView',FakeCloudView):
            workspace=module.LidarWorkspace()
            try:
                workspace.set_input_path('input.pcd')
                workspace._cloud_loaded('automatic','input.pcd',np.zeros((2,3)),None)
                self.assertIsNone(workspace.view.cloud)
            finally:workspace.close()
        cloud=LidarCloudView()
        try:
            with self.assertRaises(ValueError):cloud.set_cloud(np.zeros((2,3)),None)
            self.assertEqual(cloud.point_count,0)
        finally:cloud.shutdown()


if __name__=='__main__':unittest.main()
