"""Native UI contract checks; no database, monitor, PLC or inference side effects."""
import json
from pathlib import Path
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import threading
import unittest
from types import SimpleNamespace
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from PySide6.QtCore import QObject, QThread, Signal
from PySide6.QtTest import QTest
from PySide6.QtGui import QColor, QPixmap
from PySide6.QtWidgets import QApplication, QHeaderView, QWidget


class FakeCloudView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.cloud = None
    def set_cloud(self, xyz, labels):
        self.cloud = (xyz, labels)
        self.cloud_thread = QThread.currentThread()
    def clear_cloud(self): self.cloud = None
    def show_corners(self, *args): pass
    def set_view(self, *args): pass
    def set_point_size(self, *args): pass
    def set_label_visible(self, *args): pass
    def set_corners_visible(self, *args): pass
    def shutdown(self): pass


class FakeQuick(QWidget):
    statusChanged = Signal(object)
    Status = SimpleNamespace(Error='error')
    ResizeMode = SimpleNamespace(SizeRootObjectToView=0)
    def setResizeMode(self, *args): pass
    def setClearColor(self, *args): pass
    def rootContext(self): return SimpleNamespace(setContextProperty=lambda *args: None)
    def setSource(self, *args): pass


class FakeEngine(QObject):
    stepChanged = Signal(str, str, str)
    resultReady = Signal(str)
    logMessage = Signal(str)
    finished = Signal()
    def __init__(self, *args):
        super().__init__()
        self.running = False
        self.current_run_id = self.current_pallet = self.current_corner = None
        self.pause_event = threading.Event()


class FakeMonitor(QObject):
    radarPcdReady = Signal(str, dict)
    manualPcdReady = Signal(str, dict)
    jobQueued = Signal(str, dict)
    processingProgress = Signal(str, str, int, str)
    algorithmProgress = Signal(str, int, str)
    cameraImageReady = Signal(str, str)
    monitorLog = Signal(str)
    def __init__(self, *args):
        super().__init__()
        self.submitted = []
    def start(self): pass
    def stop(self): pass
    def submit_manual(self, path): self.submitted.append(path)


class FakeDB:
    def __init__(self):
        self.tables = {}
        self.corner_rows = []

    def fetch(self, table, **kwargs):
        rows = self.tables.get(table, [])
        where = kwargs.get('where', '')
        params = kwargs.get('params', ())
        if table == 'plc_db200_corner_send':
            rows = self.corner_rows
        if where in ('sample_key=%s', 'vehicle_cycle_id=%s'):
            return [r for r in rows if r.get(where.split('=')[0]) == params[0]]
        if params:
            if table == 'hik_db200_compare' and where == 'sample_key=%s':
                rows = [r for r in rows if str(r.get('sample_key')) == str(params[0])]
            elif table == 'hik_photo' and where == 'photo_id=%s':
                rows = [r for r in rows if r.get('photo_id') == params[0]]
        return rows

    def insert(self, table, values):
        rows = self.tables.setdefault(table, [])
        row = dict(values)
        primary = ('photo_id' if table == 'hik_photo' else
                   'pallet_id' if table == 'pallet_task' else 'id')
        row[primary] = len(rows) + 1
        rows.append(row)
        return row[primary]

    def update(self, table, key, value, fields):
        for row in self.tables.get(table, []):
            if row.get(key) == value:
                row.update(fields)
                return 1
        return 0

    def _run_sql(self, sql, params=None, fetch=False):
        if 'plc_db200_corner_send' in sql and fetch:
            key = str((params or ())[0])
            return [dict(row) for row in self.corner_rows if str(row.get('sample_key')) == key]
        return []



class FakeCameraProcessor(QObject):
    completed = Signal(dict)
    model_signature = 'test-model'
    def __init__(self, *args):super().__init__();self.jobs=[]
    def submit(self, job):self.jobs.append(job)
    def cancel_waiting(self):pass
    def shutdown(self):pass

class NativeLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        import lidar_workspace
        import ui
        import camera_workspace
        self.db = FakeDB()
        gateway = SimpleNamespace(snapshot=lambda: ([], []), set_mode=lambda **kw: None)
        self.patches = [
            patch.object(camera_workspace, 'CameraImageProcessor', FakeCameraProcessor),
            patch.object(lidar_workspace, 'LidarCloudView', FakeCloudView),
            patch.object(ui, 'QQuickWidget', FakeQuick),
            patch.object(ui, 'Database', return_value=self.db),
            patch.object(ui, 'create_gateway', return_value=gateway),
            patch.object(ui, 'FlowEngine', FakeEngine),
            patch.object(ui, 'LidarMonitor', FakeMonitor),
            patch.object(ui, 'build_state', return_value={}),
        ]
        for item in self.patches: item.start()
        self.windows = []

    def tearDown(self):
        for window in self.windows:
            if hasattr(window, 'timer'): window.timer.stop()
            window.close()
        for item in reversed(self.patches): item.stop()

    def window(self):
        from ui import MainWindow
        window = MainWindow()
        window.timer.stop()
        self.windows.append(window)
        return window

    def test_field_receiver_waits_for_start_and_stops_at_operator_request(self):
        import ui
        receiver = ui.FieldDB200(self.db, endpoint="127.0.0.1", protocol="s7")
        picks = self.enterContext(patch('services.mech_pick_service.MechPickService')).return_value
        picks.busy.return_value = False
        picks.display_rows.side_effect = lambda run, rows: rows
        picks.queue.placements.return_value = []
        with patch.object(ui, "create_gateway", return_value=receiver), patch.object(receiver, "start") as start:
            window = self.window()
            start.assert_not_called()
            picks.start.assert_not_called()
            self.assertEqual(window.plc_status.text(), "未监听")
            self.assertEqual(window.lb_field_serial.text(), "")
            self.assertTrue(window.btn_pause.isHidden())
            with patch.object(window, '_restore_camera_receipts'), patch.object(window, '_resume_interrupted_captures'), patch.object(receiver, 'stop', return_value=True):
                window.btn_start.click()
                start.assert_called_once()
                picks.start.assert_called_once_with(window._field_generation)
                old_callback = receiver.on_signal
                self.assertTrue(window._field_listening)
                window.btn_stop.click()
                picks.stop.assert_called_once()
                self.assertFalse(window._field_listening)
                old_callback('雷达数据send', 'old', 'yesterday')
                self.assertIsNone(window.field_session_run_id)
        self.assertEqual(window.tb_db200.rowCount(), 4)
        self.assertEqual(window.plc_status.text(), "未监听")
        self.assertEqual(window.db200_group.title(), "DB200 · S7 接收")
        self.assertIn("127.0.0.1", window.plc_status.toolTip())
        self.assertIn(f"Rack {receiver.rack} / Slot {receiver.slot}", window.plc_status.toolTip())
        self.assertEqual(receiver.endpoint, f"s7://127.0.0.1:{receiver.port}/rack/{receiver.rack}/slot/{receiver.slot}/db/200")
        self.assertTrue(window.btn_ack.isHidden())
        self.assertTrue(window.rb_auto.isHidden())
        self.assertEqual(window.tb_db200.item(0, 1).text(), "---")

        self.assertTrue(window.btn_axis_monitor.isEnabled())
        with patch.object(ui, "AxisMonitor"), patch.object(ui, "AxisMonitorDialog") as dialog:
            window.btn_axis_monitor.click()
            window.btn_axis_monitor.click()
            dialog.assert_called_once()
            self.assertEqual(dialog.return_value.showNormal.call_count, 2)

    def test_hik_signals_batch_register_corners_with_db200_pose(self):
        """四个平板信号到齐后，按现场顺序登记照片及各自拍照时的 DB200 坐标。"""
        import ui as ui_module
        from datetime import datetime, timedelta

        window = self.window()
        self.db.tables['plc_db200_radar_send'] = [dict(vehicle_cycle_id=7, 高低板车标志=0)]
        window.cb_corner.setCurrentText('4')
        window.engine.running = True          # 现场流程在跑，才有当前车次
        window.engine.current_run_id = 7
        keys = [f'hik-{i}' for i in range(1, 5)]
        for index, key in enumerate(keys, 1):
            self.db.corner_rows.append({
                'sample_key': key, 'vehicle_cycle_id': 7,
                'received_at': datetime(2026, 12, 9, 11, 15, 6) + timedelta(seconds=index * 20),
                '拍照位坐标X': 1000.0 + index, '拍照位坐标Y': 2000.0,
                '拍照位坐标Z': 3000.0, '拍照位坐标R': 90.0,
                '拍照结果坐标X': 4000.0 + index, '拍照结果坐标Y': 5000.0,
                '拍照结果坐标Z': 6000.0, '拍照结果坐标R': 0.0,
            })
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            root = Path(folder)
            (root / '20261209' / 'intensity').mkdir(parents=True)
            for i in range(1, 5):
                (root / '20261209' / 'intensity' / f'P{i}.png').write_bytes(b'fakepng')
            with patch.object(ui_module, 'MONITOR_IMAGE_DIRS', (root, root)):
                for key in keys:
                    window._queue_hik_signal(key, '2026-12-09 11:15:06')
                self.assertEqual(len(window._hik_signals), 4)
                # 模拟"工控机拉回 4 组"的脚本输出：stamp|相对路径,... 用 ; 分隔
                body = ';'.join(
                    f'20261209_11150{i}|20261209/intensity/P{i}.png,20261209/Depth/P{i}.png,'
                    f'20261209/PLY/P{i}.ply,20261209/XYZ/P{i}.png'
                    for i in range(1, 5))
                with patch.object(window,'_start_hik_group_fetch'), patch(
                        'services.vehicle_archive.archive_camera_capture',
                        side_effect=lambda db, **k: {str(Path(p).resolve()):Path(p) for p in k['files']}):
                    window._on_hik_quiet()
                    window._on_hik_group_ready('4|' + body)
        rows = self.db.tables['hik_photo']
        self.assertEqual(len(rows), 4)
        self.assertEqual([row['corner_no'] for row in rows], [3, 4, 1, 2])
        self.assertEqual([row['sample_key'] for row in rows], keys)
        self.assertAlmostEqual(rows[0]['capture_x'], 1001.0)
        self.assertAlmostEqual(rows[0]['site_result_x'], 4001.0)
        self.assertEqual(window._hik_signals, [])
        self.assertFalse(window._hik_batch_busy)
        meta = json.loads(rows[0]['capture_meta_json'])
        self.assertTrue(meta['pointcloud_path'].endswith('P1.ply'))
        self.assertTrue(meta['xyz_map_path'].endswith('P1.png'))

    def test_hik_run_id_never_falls_back_to_latest_vehicle_run(self):
        """没有当前车次时不猜车次号：不登记任何角点。"""
        from datetime import datetime
        window = self.window()
        window.cb_corner.setCurrentText('4')
        window.engine.running = False          # 流程没在跑
        self.db.tables['vehicle_run'] = [{'run_id': 99}]   # 库里有历史车次，但不能拿它顶
        self.assertIsNone(window._current_run_id())
        window._queue_hik_signal('unowned-sample', '2026-12-09 11:15:06')
        self.assertEqual(window._hik_signals, [])
        self.assertEqual(self.db.tables.get('hik_photo', []), [])

    def test_hik_expected_count_reads_db200_board_flag(self):
        window = self.window()
        self.db.tables['plc_db200_radar_send'] = [
            dict(vehicle_cycle_id=7, 高低板车标志=1), dict(vehicle_cycle_id=8, 高低板车标志=0)]
        self.assertEqual(window._hik_plan(7), (7,8,4,3,1,2))
        self.assertEqual(window._hik_plan(8), (3,4,1,2))
        self.assertEqual(window._hik_plan(9), ())

    def test_automatic_and_demo_have_separate_pages_and_ram_clouds(self):
        from lidar_workspace import LidarWorkspace
        view = LidarWorkspace()
        self.windows.append(view)
        self.assertTrue(hasattr(view, 'source_stack'), 'sources need distinct stacked preview pages')
        self.assertEqual(view.source_stack.count(), 2)
        self.assertTrue(view.auto_mode)
        auto_page = view.source_stack.currentWidget()
        cloud = (np.zeros((3, 3), dtype=np.float32), np.array([0, 1, 2], dtype=np.int32))
        view.set_input_path('demo.pcd', mode='manual')
        view.set_result(dict(success=True, pcd_path='demo.pcd', input_source='manual', _demo_cloud=cloud), mode='manual')
        self.assertIs(view.source_stack.currentWidget(), auto_page)
        view.set_auto_mode(False)
        demo_page = view.source_stack.currentWidget()
        self.assertIsNot(auto_page, demo_page)
        self.assertIs(view.view.cloud[0], cloud[0])
        view.set_auto_mode(True)
        view.set_auto_mode(False)
        self.assertIs(view.source_stack.currentWidget(), demo_page)
        self.assertIs(view.view.cloud[0], cloud[0])

    def test_one_demo_action_and_ephemeral_standalone_worker(self):
        import lidar_workspace as module
        view = module.LidarWorkspace()
        self.windows.append(view)
        self.assertEqual(view.choose_button.text(), '选择PCD并演示')
        self.assertFalse(hasattr(view, 'folder_button'))
        self.assertFalse(hasattr(view, 'run_button'))
        calls = []
        runtime = SimpleNamespace(process_demo_file=lambda path, **kw: calls.append(path) or {'success': True})
        with patch('services.lidar_runtime.get_lidar_runtime', return_value=runtime):
            worker = module.RadarProcessingWorker('example.pcd')
            worker.run()
        self.assertEqual(calls, ['example.pcd'])

    def test_background_cloud_loading_renders_only_on_the_qt_gui_thread(self):
        from pathlib import Path
        from lidar_workspace import LidarWorkspace
        view = LidarWorkspace()
        self.windows.append(view)
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'segmented.txt'
            np.savetxt(path, np.array([[1, 2, 3, 0], [4, 5, 6, 1]]))
            view.set_result(dict(success=True, pcd_path='auto.pcd', input_source='automatic',
                                 segmented_cloud_path=str(path)))
            for _ in range(100):
                self.app.processEvents()
                if not view.has_running_threads(): break
                QTest.qWait(5)
            self.app.processEvents()
            self.assertIsNotNone(view.view.cloud)
            self.assertEqual(view.view.cloud_thread, self.app.thread())

    def test_automatic_queue_updates_its_page_without_leaving_manual_demonstration(self):
        window = self.window()
        view = window.radar_preview
        view.set_auto_mode(False)
        window._on_workspace_manual_result({'success': True, 'pcd_path': 'demo.pcd', 'message': 'demo cache'})
        window._on_lidar_queued('new.pcd', dict(source_mode='automatic', run_id=5, measure_id=9, scan_time='now'))
        self.assertFalse(view.auto_mode)
        self.assertEqual(window.latest_pcd, 'demo.pcd')
        self.assertEqual(window._display_lidar_result['message'], 'demo cache')
        self.assertEqual(view._pages['automatic'].result['processing_status'], 'queued')
        self.assertEqual(window._latest_manual_result['message'], 'demo cache')
        self.assertEqual(view._pages['manual'].input_path, 'demo.pcd')
        view.set_auto_mode(True)
        self.assertEqual(window.latest_pcd, 'new.pcd')
        self.assertEqual(window._display_lidar_result['processing_status'], 'queued')

    def test_comparison_moves_right_and_tracks_center_tab(self):
        window = self.window()
        self.assertTrue(hasattr(window, 'comparison_stack'), 'right panel must follow central context')
        self.assertTrue(window.left_column.isAncestorOf(window.tb_db200))
        self.assertTrue(window.right_column.isAncestorOf(window.tb_radar))
        self.assertFalse(window.center_stage.isAncestorOf(window.tb_radar))
        from ui import CENTER_TABS
        for index in range(len(CENTER_TABS)):
            window.center_tab_bar.setCurrentIndex(index)
            self.assertEqual(window.comparison_stack.currentIndex(), index)
            table = window.comparison_stack.currentWidget()
            expected=(['角点','拍摄序号','拍照位 XYZR','现场 XYZ','本机 XYZ','拍照时间'] if index==2
                      else ['字段','数据'] if index==4 else ['字段','本软件','现场'])
            self.assertEqual([table.horizontalHeaderItem(i).text() for i in range(table.columnCount())],expected)
            if index>0:self.assertEqual(window.center_overlay.currentIndex(),index-1)

    def test_old_automatic_completion_keeps_newer_queued_file_on_screen(self):
        window=self.window()
        window._on_lidar_queued('old.pcd',dict(source_mode='automatic',run_id=1,measure_id=10))
        window._on_lidar_queued('new.pcd',dict(source_mode='automatic',run_id=1,measure_id=11))
        window._on_radar_ready('old.pcd',dict(success=True,input_source='automatic',lidar_measure_id=10))
        self.assertEqual(window.latest_pcd,'new.pcd')
        self.assertEqual(window._display_lidar_result['processing_status'],'queued')
        window._on_radar_ready('new.pcd',dict(success=True,input_source='automatic',lidar_measure_id=11))
        self.assertTrue(window._display_lidar_result['success'])

    def test_left_status_and_db200_stay_readable_at_compact_size(self):
        window = self.window()
        window.resize(1480, 900)
        window.show()
        self.app.processEvents()
        self.assertGreaterEqual(window.step_list.columnWidth(1), 70)
        self.assertEqual(window.tb_db200.horizontalScrollBar().maximum(), 0)
        self.assertTrue(window.db200_group.contentsRect().contains(window.tb_db200.geometry()))
        self.assertNotIn('（', window.step_list.item(2, 0).text())
        self.assertIn('（', window.step_list.item(2, 0).toolTip())

    def test_db200_flags_fit_and_keep_operator_width_after_refresh(self):
        window = self.window()
        table = window.tb_db200
        header = table.horizontalHeader()
        row = dict(label="雷达数据", start_flag=False, done_flag=True, step="", payload="", pending=False)
        with patch.object(window.db200, "snapshot", return_value=([row], [])):
            window.refresh()
            for column, value in ((1, "False"), (2, "True")):
                self.assertEqual(table.item(0, column).text(), value)
                self.assertEqual(header.sectionResizeMode(column), QHeaderView.ResizeMode.Interactive)
                self.assertGreaterEqual(table.columnWidth(column), table.sizeHintForColumn(column))
            widths = [table.columnWidth(column) + 25 for column in (1, 2)]
            for column, width in enumerate(widths, start=1):
                header.resizeSection(column, width)
            window.refresh()
            self.assertEqual([table.columnWidth(1), table.columnWidth(2)], widths)

    def test_selected_camera_and_comparison_survive_gallery_refresh(self):
        with TemporaryDirectory() as folder:
            paths=[str(Path(folder)/f'camera_{index}.png') for index in (1,2)]
            for path in paths:
                pixmap=QPixmap(32,24);pixmap.fill(QColor('gray'));pixmap.save(path)
            self.db.tables['hik_photo']=[dict(photo_path=path,corner_no=index,captured_at=f'time-{index}') for index,path in enumerate(paths,1)]
            window=self.window();workspace=window.camera_workspace
            self.assertEqual(window.center_tab_bar.tabText(2),'角点精定位')
            self.assertEqual(window.center_tab_bar.tabText(3),'托盘插孔识别')
            self.assertIs(window.center_overlay.widget(1),workspace.hik_page)
            self.assertIs(window.center_overlay.widget(2),workspace.mech.pages['pick'])
            self.assertIs(window.center_overlay.widget(3),workspace.mech.pages['place'])
            workspace.select_point('P1')
            job=workspace._jobs['P1']
            workspace._on_processed(dict(job=job,rgb=np.zeros((24,32,3),dtype=np.uint8),elapsed_s=.02,
                prediction={'detections':[dict(x=10.,y=11.,pixel_xy=[10.,11.],confidence=.9)]},
                world_result={'world_ready':True,'world_xyz_mm':[100,200,300]}))
            window._refresh_camera_gallery();window.refresh()
            self.assertEqual(window._selected_camera_path,paths[0])
            table=window.tb_hik_camera_compare
            self.assertEqual(table.item(0,0).text(), 'P1')
            self.assertEqual(table.item(0,4).text(), '100 / 200 / 300')
            self.assertEqual(table.columnCount(),6)
            window._select_hik_table_point(1, 3)
            self.assertEqual(workspace._selected_point, 'P2')
            workspace.select_point('P1')
            self.assertEqual(table.currentRow(), 0)
            self.assertFalse(any('像素坐标' in table.item(i,0).text() for i in range(table.rowCount())))
            self.assertEqual(len(workspace.processor.jobs),2)

    def test_hik_guidance_uses_only_explicit_site_reference_and_keeps_rotation(self):
        window = self.window()
        row = dict(measure_id=1, run_id=3, source_mode='automatic', corners_json='[[1,2,3]]',
            hik_guide_json='[[99,98,97,96]]', reference_result_json=None)
        self.db.tables['radar_measure'] = [row]
        window.refresh()
        self.assertFalse(any('海康引导' in window.tb_radar.item(i,0).text() for i in range(window.tb_radar.rowCount())))
        table = window.tb_overview_compare
        guide_row = next(i for i in range(table.rowCount()) if '海康引导' in table.item(i, 0).text())
        self.assertEqual(table.item(guide_row, 1).text(), '---')
        self.assertEqual(table.item(guide_row, 2).text(), '---')
        row['reference_result_json'] = json.dumps({'hik_guide_plc_coordinates': [[10, 20, 30, 42.5]]})
        window.refresh()
        site = table.item(guide_row, 2).text()
        self.assertIn('42.5', site)
        self.assertIn('R', site)
        self.assertNotIn('99', site)

    def test_lidar_two_dimension_rows_keep_both_boards_and_single_low_is_empty(self):
        row=dict(measure_id=1,run_id=42,source_mode='automatic',high_low_board_flag=1,
            length=4571,width=2489,height=1431,front_board_length=4571,front_board_width=2489,front_board_height=1431,
            rear_board_length=8516,rear_board_width=2500,rear_board_height=1242)
        self.db.tables['radar_measure']=[row];window=self.window();table=window.tb_radar
        high=next(i for i in range(table.rowCount()) if table.item(i,0).text().startswith('单／高板'))
        low=next(i for i in range(table.rowCount()) if table.item(i,0).text().startswith('低板'))
        self.assertEqual(table.item(high,1).text(),'4571 / 2489 / 1431')
        self.assertEqual(table.item(low,1).text(),'8516 / 2500 / 1242')
        row['reference_result_json']=json.dumps({'is_high_low_board':True,'boards':[
            {'board_label':'label_3','length_mm':8100,'width_mm':2400,'height_mean_mm':1200},
            {'board_label':'label_2','length_mm':4500,'width_mm':2401,'height_mean_mm':1400}]})
        window.refresh()
        self.assertEqual(table.item(high,2).text(),'4500 / 2401 / 1400')
        self.assertEqual(table.item(low,2).text(),'8100 / 2400 / 1200')
        row['high_low_board_flag']=0;row['front_board_length']=123;window.refresh()
        self.assertEqual(table.item(high,1).text(),'4571 / 2489 / 1431')
        self.assertEqual(table.item(low,1).text(),'---')

    def test_camera_arrivals_preserve_the_manually_selected_page(self):
        window=self.window()
        window.center_tab_bar.setCurrentIndex(2)
        window._on_camera_ready('mech-arrival.png','mech')
        self.assertEqual(window.center_tab_bar.currentIndex(),2)
        self.assertEqual(window.camera_workspace.device,'hik')
        window.center_tab_bar.setCurrentIndex(3)
        self.assertEqual(window.camera_workspace.device,'mech')
        self.assertIs(window.center_overlay.currentWidget(),window.camera_workspace.mech.pages['pick'])
        window._on_camera_ready('hik-arrival.png','hik')
        self.assertEqual(window.center_tab_bar.currentIndex(),3)
        self.assertEqual(window.camera_workspace.device,'mech')
        window.center_tab_bar.setCurrentIndex(2)
        self.assertEqual(window.center_tab_bar.currentIndex(),2)
        self.assertEqual(window.camera_workspace.device,'hik')
        self.assertIs(window.center_overlay.currentWidget(),window.camera_workspace.hik_page)

    def test_hik_table_has_one_world_result_and_per_photo_plc_pose(self):
        self.db.tables['hik_photo']=[dict(photo_id=1,run_id=42,corner_no=1,
            photo_path='capture.png',capture_x=100,capture_y=200,capture_z=300,capture_r=45)]
        window=self.window()
        window.center_tab_bar.setCurrentIndex(2)
        window._refresh_camera_comparison({'camera':{'coordinate_frame':'world',
            'corner_points_xyz_mm':[[999,998,997]],'captured_at':'wrong-source'}})
        table=window.tb_hik_camera_compare
        self.assertEqual(table.columnCount(), 6)
        self.assertEqual(table.item(0, 4).text(), '---')
        self.assertEqual(table.item(0, 2).text(), '100 / 200 / 300 / 45')
        self.assertEqual(table.item(0, 5).text(), '---')
        self.assertEqual(table.item(0, 3).text(), '---')

    def test_mech_phase_table_tracks_row_side_without_site_dynamic_results(self):
        self.db.tables['pallet_task']=[dict(pallet_id=1,run_id=42,round_no=2,
            pick_capture_x=10,pick_capture_y=20,pick_capture_z=30,pick_capture_r=40,
            place_capture_x=110,place_capture_y=120,place_capture_z=130,place_capture_r=140,
            pick_site_xyzr_json='[1,2,3,4]',pick_result_x=999,
            actual_pose_json='{"货物实际位置":[800,900,1000]}')]
        window=self.window();window.center_tab_bar.setCurrentIndex(3)
        workspace=window.camera_workspace.mech;workspace.select_round(2)
        table=window.tb_pick_compare
        self.assertFalse(hasattr(workspace,'tabs'))
        self.assertEqual(table.columnCount(),3)
        self.assertEqual(table.item(0,1).text(),'第 1 排 · 左侧')
        self.assertEqual(table.cellWidget(1,1).display_values,('---',)*4)
        self.assertEqual(table.cellWidget(2,2).display_values,('---',)*3)
        self.assertEqual(table.item(6,2).text(), '待匹配')
        self.assertEqual(table.cellWidget(2,1).display_values[0],'---')  # Unsigned legacy XYZ is not a current algorithm result.
        window.center_tab_bar.setCurrentIndex(4)
        table=window.tb_monitor_compare
        self.assertEqual(window.center_tab_bar.currentIndex(),4)
        self.assertEqual(table.columnCount(),2)
        self.assertEqual(table.cellWidget(1,1).display_values,('110','120','130','140'))
        self.assertEqual(table.item(4,0).text(),'横向估算状态')
        self.assertEqual(table.item(4,1).text(),'---')
        self.assertNotIn('托盘',table.item(0,1).text())
        window.center_tab_bar.setCurrentIndex(3)
        table=window.tb_pick_compare
        self.assertEqual(table.columnCount(),3)
        self.assertEqual(table.cellWidget(2,2).display_values,('---',)*3)

    def test_mech_intake_uses_explicit_phase_even_when_camera_filename_is_reused(self):
        with TemporaryDirectory() as folder:
            path=str(Path(folder)/'latest.png')
            pixmap=QPixmap(32,24);pixmap.fill(QColor('gray'));pixmap.save(path)
            self.db.tables['pallet_task']=[dict(pallet_id=1,run_id=42,round_no=1,
                pick_photo_path=path,place_photo_path=path)]
            window=self.window()
            with patch.object(window.mech_store,'register',return_value=self.db.tables['pallet_task'][0]):
                window.receive_mech_capture(path,'place',run_id=42,row_no=1,side='right')
            self.assertEqual(window.center_tab_bar.currentIndex(),0)
            jobs=window.camera_workspace.processor.jobs
            self.assertEqual({j['phase'] for j in jobs if j['path']==path},{'pick','place'})
            window.center_tab_bar.setCurrentIndex(4)
            self.assertEqual(window.camera_workspace.mech.phase,'place')
            self.assertEqual(window.camera_workspace.current_record['round_no'],1)

    def test_six_top_level_tabs_and_all_workflow_steps_open_visible_matching_pages(self):
        from ui import CENTER_TABS,STEP_TAB_INDEX
        expected=('数字孪生','实时雷达','角点精定位','托盘插孔识别','货物动态监测','下传记录')
        self.assertEqual(CENTER_TABS,expected)
        window=self.window()
        self.assertEqual(window.center_tab_bar.count(),6)
        self.assertEqual(window.center_overlay.count(),5)
        for row,key in enumerate(('S1','S2','S3','S4','S5','S6','S7','S8','S9','S10')):
            window._on_step_clicked(row,0)
            index=STEP_TAB_INDEX[key]
            self.assertEqual(window.center_tab_bar.currentIndex(),index)
            self.assertEqual(window.center_overlay.currentIndex(),index-1 if index else 0)
        window.center_tab_bar.setCurrentIndex(5)
        self.assertIs(window.comparison_stack.currentWidget(),window.tb_transfer_compare)

    @patch('ui.image_signature', return_value='bound-image')
    @patch('services.mech_db200_compare.lookup_photo_signal')
    def test_all_twenty_four_positions_keep_separate_photo_poses_and_xyz_results(self, lookup, _signature):
        def lookup_fixture(db, *, photo_path, pallet_id):
            self.assertEqual(Path(photo_path), Path(f'pick-{pallet_id}.jpg').resolve())
            if pallet_id == 24:
                return None
            capture = dict(zip(('拍照位坐标' + a for a in 'XYZR'),
                               (pallet_id + 70, pallet_id + 71, pallet_id + 72, -pallet_id - 0.5)))
            result = {f'拍照结果坐标{a}': pallet_id + 30 + i for i, a in enumerate('XYZ')}
            if pallet_id == 13:
                result['拍照结果坐标Z'] = None
            return {**capture, **result, 'id': 2371 + pallet_id, 'received_at': '2026-12-09 07:30:00'}
        lookup.side_effect = lookup_fixture
        self.db.tables['pallet_task']=[dict(pallet_id=n,run_id=42,round_no=n,
            pick_photo_path=f'pick-{n}.jpg',place_photo_path=f'place-{n}.jpg',
            pick_capture_x=n,pick_capture_y=n+1,pick_capture_z=n+2,pick_capture_r=n+3,
            place_capture_x=n+100,place_capture_y=n+101,place_capture_z=n+102,place_capture_r=n+103,
            pick_site_xyzr_json=json.dumps([n+10,n+11,n+12]),
            pick_result_x=n+20,pick_result_y=n+21,pick_result_z=n+22) for n in range(1,25)]
        self.db.tables['pallet_task'][0].update(pick_image_signature='bound-image',
                                                pick_algorithm_image_signature='bound-image')
        window=self.window();window.center_tab_bar.setCurrentIndex(3);view=window.camera_workspace.mech
        self.assertEqual(len(view.pages['pick'].row_labels),12)
        self.assertEqual(len(view.pages['place'].row_labels),12)
        for n in range(1,25):
            view.set_phase('pick');view.select_round(n)
            table=window.tb_pick_compare
            expected_capture = ('---',)*4 if n == 24 else tuple(map(str, (n+70,n+71,n+72,-n-.5)))
            self.assertEqual(table.cellWidget(1,1).display_values,expected_capture)
            self.assertEqual(table.cellWidget(2,1).display_values,('21','22','23') if n == 1 else ('---',)*3)
            expected_result = ['---']*3 if n == 24 else [str(n+30+i) for i in range(3)]
            if n == 13:
                expected_result[2] = '---'
            self.assertEqual(table.cellWidget(2,2).display_values,tuple(expected_result))
            if n == 1:
                self.assertEqual(table.item(6,2).text(), 'PLC 叉取 #2372')
                self.assertIn('plc_db200_fork_send', table.item(6,2).toolTip())
            self.assertEqual(table.item(3,1).text(),f'pick-{n}.jpg')
            view.set_phase('place')
            self.assertEqual(window.tb_monitor_compare.cellWidget(1,1).display_values,tuple(str(n+100+i) for i in range(4)))
            self.assertEqual(window.tb_monitor_compare.item(2,1).text(),f'place-{n}.jpg')
        for table in (window.tb_hik_camera_compare,window.tb_pick_compare,window.tb_monitor_compare):
            self.assertFalse(any('（现场）' in table.item(i,0).text() for i in range(table.rowCount())))

    def test_bound_files_arriving_after_vehicle_end_solve_for_old_vehicle_in_background(self):
        import ui
        from services.camera_pose_runtime import image_signature
        receiver = ui.FieldDB200(self.db, endpoint='127.0.0.1', protocol='s7')
        with patch.object(ui, 'create_gateway', return_value=receiver):
            window = self.window()
        # Vehicle 41 has ended; the live screen is now showing vehicle 42.
        window.field_session_run_id = 42
        window.field_session_board = 'flat'
        window.field_session_serial = 129
        window._set_live_display_run(42, 'flat')
        workspace = window.camera_workspace
        with TemporaryDirectory() as folder:
            hik = Path(folder, 'intensity.tiff')
            mech = Path(folder, 'rgb.png')
            hik.write_bytes(b'bound-hik-input')
            mech.write_bytes(b'bound-mech-input')
            self.db.tables['hik_photo'] = [dict(run_id=41, photo_id=8, corner_no=7,
                photo_path=str(hik), capture_image_signature=image_signature(hik))]
            self.db.tables['pallet_task'] = [dict(run_id=41, pallet_id=18, round_no=2,
                pick_photo_path=str(mech), pick_image_signature=image_signature(mech))]
            workspace.processor.mech_model_signature = lambda *_: 'test-model'
            for _ in range(2):
                window._on_camera_ready(str(hik), 'hik', run_id=41)
                window._on_camera_ready(str(mech), 'mech', mech_selection=(41, 'pick', 2))
            window._on_camera_ready(str(mech), 'mech', mech_selection=(41, 'pick', 1))
            window._on_camera_ready(str(hik), 'hik')
            jobs = workspace.processor.jobs
            self.assertEqual([(j['device'], j['record']['run_id']) for j in jobs], [('hik',41),('mech',41)])
            with patch('services.pallet_vision_runtime.PalletVisionRuntime.model_signature', return_value='test-model'):
                for job in jobs:
                    workspace._on_processed(dict(job=job, prediction={'success': True, 'detections': [{'x': 1, 'y': 2}]},
                        world_result={'world_ready': True, 'world_xyz_mm': [101, 202, 303]}))
            self.assertEqual(self.db.tables['hik_photo'][0]['result_x'], 101)
            self.assertEqual(self.db.tables['pallet_task'][0]['pick_result_z'], 303)
            self.assertEqual(window.latest_camera, '')
            self.assertFalse(workspace._bindings)
            self.assertFalse(workspace.mech._records)
            self.assertTrue(all(card.view.image.isNull() for card in workspace.cards.values()))

    def test_late_mech_capture_from_old_workflow_does_not_select_another_workflow_slot(self):
        self.db.tables['pallet_task']=[dict(pallet_id=1,run_id=41,round_no=1,place_photo_path='old.png'),
            dict(pallet_id=2,run_id=42,round_no=1,place_photo_path='new.png'),
            dict(pallet_id=3,run_id=42,round_no=2,pick_photo_path='current.png')]
        window=self.window();window.center_tab_bar.setCurrentIndex(3)
        mech=window.camera_workspace.mech;mech.set_phase('pick');mech.select_round(2)
        with patch.object(window.mech_store,'register',return_value=self.db.tables['pallet_task'][0]):
            window.receive_mech_capture('old.png','place',run_id=41,row_no=1,side='right')
        self.assertEqual(mech._scope,42)
        self.assertEqual((mech.phase,mech._selected_round),('pick',2))
        self.assertEqual(mech.current_path,'current.png')

    def test_first_new_live_workflow_preempts_sample_preview_using_fresh_scope(self):
        with TemporaryDirectory() as folder:
            path=str(Path(folder)/'sample.png');image=QPixmap(40,30);image.fill(QColor('gray'));image.save(path)
            window=self.window();window.center_tab_bar.setCurrentIndex(3);mech=window.camera_workspace.mech
            mech.show_preview([dict(photo_path=path,capture_xyzr_mm_deg=[1,2,3,4])],source=folder)
            self.assertIsNone(mech._live_sync[1])
            self.db.tables['pallet_task']=[dict(pallet_id=1,run_id=42,round_no=1,place_photo_path=path)]
            with patch.object(window.mech_store,'register',return_value=self.db.tables['pallet_task'][0]):
                window.receive_mech_capture(path,'place',run_id=42,row_no=1,side='right')
            self.assertFalse(mech.preview_active)
            self.assertEqual(mech._scope,42)
            self.assertEqual(window.center_tab_bar.currentIndex(),3)

    def test_preempted_demo_updates_its_page_without_overwriting_automatic(self):
        window = self.window()
        view = window.radar_preview
        view.set_auto_mode(False)
        view.set_input_path('demo.pcd')
        view.submit_processing = lambda path: None
        view.start_processing()
        window._on_lidar_queued('live.pcd', dict(source_mode='automatic', run_id=1, measure_id=2, scan_time='now'))
        window._on_manual_lidar_ready('demo.pcd', dict(success=False, cancelled=True,
            processing_status='preempted', pcd_path='demo.pcd', message='自动任务优先，演示已中断；可重新选择演示'))
        self.assertFalse(view.auto_mode)
        self.assertEqual(window.latest_pcd, 'demo.pcd')
        self.assertFalse(view.processing)
        self.assertTrue(view.choose_button.isEnabled())
        self.assertIn('已中断', view.info.text())
        view.set_auto_mode(True)
        self.assertEqual(window.latest_pcd, 'live.pcd')
        self.assertEqual(window._display_lidar_result['processing_status'],'queued')


class RadarCompensationDisplayTests(NativeLayoutTests):
    def _row(self, window, label):
        for i in range(window.tb_radar.rowCount()):
            item = window.tb_radar.item(i, 0)
            if item and item.text() == label:
                return i
        self.fail(f'对比表缺少字段：{label}')

    def _window_with_signal_mode(self):
        window = self.window()
        window.field_receiver = object()
        window._display_radar_signal = {}
        window.field_session_radar_key = None
        return window

    def test_compensation_comes_from_matching_run_id_not_latest(self):
        self.db.tables['radar_measure'] = [dict(
            measure_id=1, run_id=7, source_mode='automatic', processing_status='completed',
            corners_json='[]', algorithm_result_json='{}')]
        self.db.tables['plc_db200_radar_send'] = [
            dict(vehicle_cycle_id=8, sample_key='new', 人工补偿AxE1=999,
                 人工补偿AxE2=999, 人工补偿Ay=999),
            dict(vehicle_cycle_id=7, sample_key='s7', 人工补偿AxE1=60,
                 人工补偿AxE2=45, 人工补偿Ay=-5),
        ]
        window = self._window_with_signal_mode()
        window._refresh_context_comparisons({}, [], {})
        for label, expected in (('补偿 AxE1', '60'), ('补偿 AxE2', '45'), ('补偿 Ay', '-5')):
            row = self._row(window, label)
            self.assertEqual(window.tb_radar.item(row, 1).text(), expected)
            self.assertEqual(window.tb_radar.item(row, 2).text(), expected)

    def test_empty_plc_signal_does_not_wipe_reference_compensation(self):
        self.db.tables['radar_measure'] = [dict(
            measure_id=2, run_id=None, source_mode='automatic', processing_status='completed',
            corners_json='[]', algorithm_result_json='{}',
            reference_result_json=json.dumps({'manual_compensation': {'AxE1': 11, 'AxE2': 22, 'Ay': -3}}))]
        window = self._window_with_signal_mode()
        window._refresh_context_comparisons({}, [], {})
        for label, expected in (('补偿 AxE1', '11'), ('补偿 AxE2', '22'), ('补偿 Ay', '-3')):
            row = self._row(window, label)
            self.assertEqual(window.tb_radar.item(row, 1).text(), expected)
            self.assertEqual(window.tb_radar.item(row, 2).text(), expected)

    def test_ambiguous_run_id_compensation_stays_hidden(self):
        self.db.tables['radar_measure'] = [dict(
            measure_id=3, run_id=7, source_mode='automatic', processing_status='completed',
            corners_json='[]', algorithm_result_json='{}')]
        self.db.tables['plc_db200_radar_send'] = [
            dict(vehicle_cycle_id=7, sample_key='a', 人工补偿AxE1=60,
                 人工补偿AxE2=45, 人工补偿Ay=-5),
            dict(vehicle_cycle_id=7, sample_key='b', 人工补偿AxE1=1,
                 人工补偿AxE2=2, 人工补偿Ay=3),
        ]
        window = self._window_with_signal_mode()
        window._refresh_context_comparisons({}, [], {})
        for label in ('补偿 AxE1', '补偿 AxE2', '补偿 Ay'):
            row = self._row(window, label)
            self.assertEqual(window.tb_radar.item(row, 1).text(), '---')
            self.assertEqual(window.tb_radar.item(row, 2).text(), '---')


if __name__ == '__main__': unittest.main()
