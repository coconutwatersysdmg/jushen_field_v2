"""Drive the field window from decoded S7 samples committed to a disposable MySQL schema."""
import asyncio
import os
from pathlib import Path
from queue import Empty, Queue
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PySide6.QtWidgets import QApplication

from services.db200_receiver import FieldDB200
from services.db200_s7 import decode_block
from storage import Database
from test_db200_storage import create_test_schema
from test_db200_vehicle_pipeline import block
from test_native_ui_layout import FakeCameraProcessor, FakeCloudView, FakeMonitor, FakeQuick


@unittest.skipUnless(os.getenv('DB200_TEST_MYSQL') == '1', 'Requires disposable MySQL schema')
class FieldWindowLifecycleTests(unittest.TestCase):
    def test_committed_radar_and_end_frames_control_live_window(self):
        import ui

        app = QApplication.instance() or QApplication([])
        db = Database(database=create_test_schema(self.addCleanup))
        self.addCleanup(db.close)
        db.insert('vehicle_run', dict(vehicle_type='平板车', vehicle_serial=90, status='已完成',
                                      start_time='2026-12-08 07:00:00', end_time='2026-12-08 08:00:00'))
        reader = FieldDB200(db, protocol='s7', endpoint='127.0.0.1', poll_s=.005)
        frames = Queue()

        async def local_samples():
            while not reader._closing.is_set():
                try:
                    frame = frames.get_nowait()
                except Empty:
                    await asyncio.sleep(.005)
                else:
                    yield decode_block(frame)

        def wait_for(check):
            deadline = time.monotonic() + 6
            while not check() and time.monotonic() < deadline:
                app.processEvents()
                time.sleep(.01)
            self.assertTrue(check(), reader.status())

        root = self.enterContext(TemporaryDirectory())
        reader._s7_samples = local_samples
        monitor = FakeMonitor()
        triggered = []
        monitor.on_plc_radar_signal = lambda key, when: triggered.append(key)
        picks = self.enterContext(patch('services.mech_pick_service.MechPickService')).return_value
        picks.busy.return_value = False
        picks.display_rows.side_effect = lambda run, rows: rows
        picks.queue.placements.return_value = []
        for target, replacement in [('ui.RECEIVE_ROOT', Path(root)), ('ui.Database', lambda: db),
                                    ('ui.create_gateway', lambda _: reader), ('ui.LidarMonitor', lambda *a: monitor),
                                    ('ui.QQuickWidget', FakeQuick), ('lidar_workspace.LidarCloudView', FakeCloudView),
                                    ('camera_workspace.CameraImageProcessor', FakeCameraProcessor)]:
            self.enterContext(patch(target, replacement))
        window = ui.MainWindow()
        self.addCleanup(window.close)
        self.assertIsNone(reader._thread)
        self.assertEqual(window.lb_field_serial.text(), '')
        frames.put(block())
        window.btn_start.click()
        step = block(serial=128, photo=True)
        step[150] |= 2  # DBX150.1 stepped board
        frames.put(step)
        wait_for(lambda: window.lb_field_serial.text() == '128')
        first = window.field_session_run_id
        self.assertEqual(window.lb_field_board.text(), '高低板')
        frames.put(block(serial=128, end=True))
        wait_for(lambda: window.field_session_run_id is None)
        self.assertEqual(window.lb_field_board.text(), '')
        monitor.radarPcdReady.emit('old.pcd', dict(workflow_run_id=first, lidar_measure_id=44, success=True))
        self.assertFalse(window._display_lidar_result)
        frames.put(block(serial=128))
        frames.put(block(serial=129, photo=True))
        wait_for(lambda: window.lb_field_serial.text() == '129')
        self.assertEqual(window.lb_field_board.text(), '平板')
        second = window.field_session_run_id
        self.assertNotEqual(first, second)
        window.btn_stop.click()
        wait_for(lambda: not window._field_stopping)
        self.assertEqual(window.lb_field_serial.text(), '')
        radar = db.fetch('plc_db200_radar_send', order='id')
        self.assertEqual([r['sample_key'] for r in radar], triggered)
        self.assertEqual([r['vehicle_cycle_id'] for r in radar], [first, second])
        self.assertIsNone(db.fetch('vehicle_run', where='run_id=%s', params=(second,))[0]['end_time'])
