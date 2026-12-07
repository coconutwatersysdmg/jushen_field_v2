import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch,Mock
import threading
import unittest
from PySide6.QtWidgets import QApplication,QWidget


class FakeDB:
    def __init__(self):self.rows={};self.next=0;self.lock=threading.RLock()
    def insert(self,table,values):
        assert table=='radar_measure'
        with self.lock:
            self.next+=1;self.rows[self.next]=dict(values);return self.next
    def update(self,table,column,key,values):
        with self.lock:self.rows[key].update(values)


class CoordinatorTests(unittest.TestCase):
    def test_new_local_pcd_automatically_processes_and_is_not_repeated(self):
        import lidar_monitor as module
        from lidar.file_intake import StablePcdIntake
        from services import lidar_runtime
        db=FakeDB();monitor=module.LidarMonitor(db)
        monitor._intake=StablePcdIntake(stable_seconds=0)
        runtime=SimpleNamespace(process_file=lambda path,**kw:dict(success=True,pcd_path=str(Path(path).resolve()),boards=[]))
        try:
            with TemporaryDirectory() as folder,patch.object(module,'MONITOR_PCD_DIRS',(Path(folder),)),patch.object(module,'RADAR_AUTO_ALGORITHM',True),patch.object(lidar_runtime,'get_lidar_runtime',return_value=runtime):
                path=Path(folder)/'arrived.pcd';path.write_bytes(b'cloud')
                monitor._poll_pcd();monitor._pool.shutdown(wait=True)
                monitor._poll_pcd()
                self.assertEqual(len(db.rows),1)
                self.assertEqual(db.rows[1]['source_mode'],'automatic')
                self.assertEqual(db.rows[1]['processing_status'],'completed')
        finally:monitor.stop()

    def test_auto_and_manual_share_runtime_and_keep_submission_workflow(self):
        from lidar_monitor import LidarMonitor
        from services import lidar_runtime
        db=FakeDB();monitor=LidarMonitor(db);active=[11]
        monitor.workflow_id_provider=lambda:active[0]
        entered=threading.Event();release=threading.Event();calls=[]
        def process(path,**kwargs):
            calls.append(Path(path).name)
            if len(calls)==1:entered.set();self.assertTrue(release.wait(3))
            return dict(success=True,pcd_path=str(Path(path).resolve()),boards=[],corner_points_xyz_mm=[])
        runtime=SimpleNamespace(process_file=process,process_demo_file=process)
        try:
            with TemporaryDirectory() as folder,patch.object(lidar_runtime,'get_lidar_runtime',return_value=runtime):
                a=Path(folder)/'one.pcd';b=Path(folder)/'two.pcd';a.write_bytes(b'a');b.write_bytes(b'b')
                first=monitor._submit(a,source_mode='automatic');self.assertTrue(entered.wait(3))
                active[0]=12
                manual=monitor.submit_manual(b)
                self.assertEqual(calls,['one.pcd'])
                release.set();monitor._pool.shutdown(wait=True)
                self.assertEqual(calls,['one.pcd','two.pcd'])
                self.assertEqual(db.rows[first['measure_id']]['run_id'],11)
                self.assertIsNone(manual['measure_id']);self.assertIsNone(manual['run_id'])
                self.assertEqual(len(db.rows),1)
                self.assertEqual({r['processing_status'] for r in db.rows.values()},{'completed'})
        finally:release.set();monitor.stop()

    def test_automatic_result_updates_background_without_taking_focus_from_demo(self):
        from ui import MainWindow
        messages=[];show=Mock()
        switch=Mock();update=Mock();refresh=Mock()
        window=SimpleNamespace(radar_preview=SimpleNamespace(auto_mode=False,set_auto_mode=switch,set_input_path=Mock(),set_result=update),
            _display_lidar_result={'input_source':'manual'},_log=messages.append,_show_lidar_result=show,
            refresh=refresh,_latest_auto_result={})
        result={'input_source':'automatic','success':True}
        MainWindow._on_radar_ready(window,'new.pcd',result)
        switch.assert_not_called();show.assert_not_called()
        update.assert_called_once_with(result,mode='automatic');refresh.assert_called_once()
        self.assertEqual(window._latest_auto_result,result)

    def test_auto_preempts_demo_at_checkpoint_without_demo_database_rows(self):
        from lidar_monitor import LidarMonitor
        from services import lidar_runtime
        db=FakeDB();monitor=LidarMonitor(db);entered=threading.Event();release=threading.Event();calls=[]
        def demo(path,*,progress):
            calls.append('demo-start');entered.set();self.assertTrue(release.wait(3))
            progress(30,'安全节点');calls.append('demo-should-not-finish')
            return {'success':True}
        def auto(path,**kwargs):
            calls.append('automatic');return dict(success=True,pcd_path=str(path),boards=[])
        runtime=SimpleNamespace(process_file=auto,process_demo_file=demo)
        try:
            with TemporaryDirectory() as folder,patch.object(lidar_runtime,'get_lidar_runtime',return_value=runtime):
                manual=Path(folder)/'demo.pcd';live=Path(folder)/'live.pcd'
                manual.write_bytes(b'm');live.write_bytes(b'a')
                monitor.submit_manual(manual);self.assertTrue(entered.wait(3))
                job=monitor._submit(live,source_mode='automatic')
                release.set();monitor._pool.shutdown(wait=True)
                self.assertEqual(calls,['demo-start','automatic'])
                self.assertEqual(len(db.rows),1)
                self.assertEqual(db.rows[job['measure_id']]['processing_status'],'completed')
        finally:release.set();monitor.stop()

    def test_manual_submission_error_displays_the_selected_file_not_old_results(self):
        from ui import MainWindow
        show=Mock();window=SimpleNamespace(radar_preview=SimpleNamespace(auto_mode=False,_input_path='new.pcd'),
            _show_lidar_result=show)
        MainWindow._on_workspace_manual_result(window,{'success':False,'message':'Database unavailable'})
        self.assertEqual(window._latest_manual_path,'new.pcd')
        self.assertEqual(window._latest_manual_result['input_source'],'manual')
        self.assertEqual(show.call_args.args[1]['message'],'Database unavailable')


class FakeView(QWidget):
    def shutdown(self):pass
    def clear_cloud(self):pass
    def set_view(self,*args):pass
    def set_point_size(self,*args):pass
    def set_label_visible(self,*args):pass
    def set_corners_visible(self,*args):pass


class SourceControlsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def test_default_auto_still_exposes_manual_selection_and_queues_chosen_file(self):
        import lidar_workspace as workspace
        with patch.object(workspace,'LidarCloudView',FakeView),TemporaryDirectory() as folder:
            view=workspace.LidarWorkspace();path=Path(folder)/'history.pcd';path.write_bytes(b'pcd')
            submitted=[];view.submit_processing=submitted.append
            self.assertTrue(view.auto_mode);self.assertFalse(view.choose_button.isHidden())
            with patch.object(workspace.QFileDialog,'getOpenFileName',return_value=(str(path),'')):
                view.choose_file()
            self.assertFalse(view.auto_mode);self.assertEqual(submitted,[str(path)])
            self.assertTrue(view.processing)
            view._processing_result({'success':False,'pcd_path':str(path),'message':'test result'})
            self.assertFalse(view.processing);self.assertTrue(view.choose_button.isEnabled())
            view.close()


if __name__=='__main__':unittest.main()
