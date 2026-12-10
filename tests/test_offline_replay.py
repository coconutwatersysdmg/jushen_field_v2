"""Replay both trucks through the normal Start/Stop buttons, gallery and field event gates."""
import os
from pathlib import Path
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from test_native_ui_layout import FakeCloudView, FakeQuick


class OfflineReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        import ui
        # Render native workbench tables/cards. Skip OpenGL surfaces in the headless test.
        for target, value in [('ui.QQuickWidget', FakeQuick), ('lidar_workspace.LidarCloudView', FakeCloudView)]:
            self.enterContext(patch(target, value))
        for target in ('ui.Database', 'ui.create_gateway', 'ui.LidarMonitor', 'ui.subprocess.Popen',
                       'camera_workspace.CameraImageProcessor', 'services.mech_pick_service.MechPickService'):
            self.enterContext(patch(target, side_effect=AssertionError('离线回放访问了现场服务')))
        self.w = ui.MainWindow(replay_mode=True)
        self.addCleanup(self.w.close)
        self.w.timer.stop()
        self.replay = self.w.replay_controller
        self.replay.auto.setChecked(False)

    def tick(self):
        self.replay.step.click()
        self.app.processEvents()

    def pictured(self):
        return {key for key, card in self.w.camera_workspace.cards.items() if not card.view.image.isNull()}

    def wait_thumbnails(self, expected):
        for _ in range(60):
            if self.pictured() == expected:
                return
            QTest.qWait(20)
        self.assertEqual(self.pictured(), expected)

    def test_two_trucks_end_late_and_stop(self):
        w = self.w
        self.assertFalse(w.field_receiver.listening)
        self.assertIsNone(w.field_session_run_id)
        w.btn_start.click()
        self.assertTrue(w.field_receiver.listening)
        self.assertIsNone(w.field_session_run_id)
        self.tick()
        self.assertEqual((w.field_session_serial, w.field_session_board), (128, 'high_low'))
        self.assertEqual((w.lb_field_serial.text(), w.lb_field_board.text()), ('128', '高低板'))
        first_run = w.field_session_run_id
        for pos, point in enumerate((7, 8, 4, 3, 1, 2), 1):
            self.tick()
            row = w.camera_workspace._bindings[f'P{point}']
            self.assertEqual((row['run_id'], row['shot_no']), (first_run, pos))
            self.assertTrue(Path(row['photo_path']).is_file())
        self.wait_thumbnails({'P7', 'P8', 'P4', 'P3', 'P1', 'P2'})
        self.assertEqual(w.tb_hik_camera_compare.item(4, 1).text(), '计划不拍')
        self.assertIn('128', w.tb_hik_camera_compare.item(6, 3).text())
        self.assertIn('130', w.tb_hik_camera_compare.item(6, 4).text())
        self.tick()
        self.assertIsNone(w.field_session_run_id)
        self.assertEqual((w.lb_field_serial.text(), w.lb_field_board.text()), ('', ''))
        self.assertEqual(w.tb_hik_camera_compare.rowCount(), 0)
        self.assertEqual(self.pictured(), set())
        self.tick()
        self.assertFalse(w._display_lidar_result)
        self.assertFalse(w.camera_workspace._bindings)
        self.tick()
        self.assertEqual((w.field_session_serial, w.field_session_board), (129, 'flat'))
        self.assertNotEqual(w.field_session_run_id, first_run)
        self.assertEqual((w.lb_field_serial.text(), w.lb_field_board.text()), ('129', '平板'))
        for shot, point in enumerate((3, 4, 1, 2), 1):
            self.tick()
            row = w.camera_workspace._bindings[f'P{point}']
            self.assertEqual((row['run_id'], row['shot_no']), (w.field_session_run_id, shot))
        self.wait_thumbnails({'P1', 'P2', 'P3', 'P4'})
        self.assertEqual(w.tb_hik_camera_compare.rowCount(), 4)
        w.btn_stop.click()
        self.app.processEvents()
        self.assertFalse(w.field_receiver.listening)
        self.assertIn('130', self.replay.message.text())
        self.assertIsNone(w.field_session_run_id)
        self.assertFalse(w._display_lidar_result)
        self.assertEqual(self.pictured(), set())
        self.assertEqual([v['vehicle_serial'] for v in w.db.fetch('vehicle_run')], [128, 129])
        self.assertFalse(w.engine.running)

    def test_stop_restart_and_close_with_pending_images(self):
        w = self.w
        root = Path(self.replay.temp.name)
        w.btn_start.click()
        self.tick()
        self.tick()
        previous = w.field_session_run_id
        w.btn_stop.click()
        self.assertFalse(self.replay.timer.isActive())
        w.btn_start.click()
        self.assertEqual(len(w.db.fetch('hik_photo')), 0)
        self.assertFalse(w.camera_workspace._bindings)
        self.tick()
        self.assertNotEqual(w.field_session_run_id, previous)
        self.tick()
        self.replay.auto.setChecked(True)
        self.assertTrue(self.replay.timer.isActive())
        self.assertTrue(w.close())
        self.app.processEvents()
        self.assertFalse(root.exists())
        self.assertFalse(self.replay.timer.isActive())
        self.assertFalse(w.field_receiver.listening)

