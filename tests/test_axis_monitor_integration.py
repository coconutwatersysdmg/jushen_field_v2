"""Exercise the coordinate window against a loopback PLC with the field DB200 layout."""
import ctypes
import os
import socket
import struct
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QPoint, QRect
from PySide6.QtWidgets import QApplication
from snap7.server import Server
from snap7.type import SrvArea

from axis_monitor_dialog import AxisMonitorDialog
from services.axis_monitor import AxisMonitor
from services.axis_settings import AxisSettings, default_axis_settings


class AxisMonitorIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def wait_until(self, predicate, explanation):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            self.app.processEvents()
            if predicate():
                return
            time.sleep(.01)
        self.fail(explanation)

    def test_live_db200_refreshes_and_closing_the_window_releases_the_client(self):
        first = (1518.8, 6275.3, 1355.7, 1090.1)
        first_text = ("1518.8", "6275.3", "1355.7", "1090.1")
        second = (-12.875, 0.0625, 1.2345678, -0.1)
        second_text = ("-12.875", "0.0625", "1.2345678", "-0.1")
        raw_words = (3201, 6299, 950, 1090)
        tiny_text = tuple("0." + "0" * 41 + digits for digits in ("4486", "8827", "1331", "1527"))
        data = bytearray(360)
        frame = struct.Struct(">4f")
        frame.pack_into(data, 320, *first)
        shared = (ctypes.c_uint8 * len(data)).from_buffer(data)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        settings = AxisSettings(host="127.0.0.1", port=port, rack=0, slot=1,
                                interval_ms=100, axes=default_axis_settings().axes)
        monitor = AxisMonitor(settings=settings)
        dialog = AxisMonitorDialog(monitor)

        def displays(text):
            return tuple(label.text() for label in dialog.axis_values) == text

        with Server(log=False) as server:
            server.register_area(SrvArea.DB, 200, shared)
            server.start_to("127.0.0.1", tcp_port=port)
            try:
                dialog.show()
                self.wait_until(lambda: displays(first_text), "First DB200 coordinate frame did not reach the window")
                first_read = monitor.snapshot()
                self.assertEqual(first_read.values, frame.unpack_from(data, 320))
                server.lock_area(SrvArea.DB, 200)
                try:
                    frame.pack_into(data, 320, *second)
                finally:
                    server.unlock_area(SrvArea.DB, 200)
                self.wait_until(lambda: displays(second_text), "Changed DB200 coordinate frame did not reach the window")
                self.assertGreater(monitor.snapshot().sampled_at, first_read.sampled_at)

                # Include subnormal REALs to exercise the full-decimal display.
                server.lock_area(SrvArea.DB, 200)
                try:
                    struct.pack_into(">4i", data, 320, *raw_words)
                finally:
                    server.unlock_area(SrvArea.DB, 200)
                self.wait_until(lambda: displays(tiny_text), "Small REALs did not display in full decimal form")
                self.assertEqual(monitor.snapshot().values, frame.unpack_from(data, 320))
                default_size = dialog.size()
                for width in (default_size.width(), 480, 1200):
                    with self.subTest(width=width):
                        dialog.resize(width, default_size.height())
                        self.app.processEvents()
                        self.assertEqual(dialog.width(), width)
                        self.assertTrue(displays(tiny_text))
                        for label in dialog.axis_values:
                            bounds = QRect(label.mapTo(dialog, QPoint(0, 0)), label.size())
                            self.assertTrue(dialog.rect().contains(bounds))
                            self.assertEqual(label.visibleRegion().boundingRect(), label.rect())
                            layout = label._text_layout(label.width())
                            self.assertGreater(layout.lineCount(), 0)
                            lines = [layout.lineAt(i) for i in range(layout.lineCount())]
                            self.assertEqual(lines[-1].textStart() + lines[-1].textLength(), len(label.text()))
                            for line in lines:
                                self.assertLessEqual(line.naturalTextWidth(), label.width() - 8 + 0.5)
                            self.assertLessEqual(lines[-1].y() + lines[-1].height(), label.height() - 8 + 0.5)

                dialog.close()
                self.assertIsNone(monitor.snapshot().values)
                self.wait_until(lambda: server.get_status()[2] == 0, "S7 client remained connected")
                dialog.show()
                self.wait_until(lambda: displays(tiny_text), "Reopened window did not acquire new values")
                self.assertEqual(monitor.snapshot().values, frame.unpack_from(data, 320))
            finally:
                dialog.close()
                monitor.stop(timeout=5)
                server.stop()
