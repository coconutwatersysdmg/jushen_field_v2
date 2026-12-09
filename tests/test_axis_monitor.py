from contextlib import contextmanager
from dataclasses import replace
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch

from services.axis_monitor import AxisMonitor, _read_blocks, _read_values
from services.axis_settings import AxisAddress, default_axis_settings


class AxisMonitorTests(unittest.TestCase):
    def setUp(self):
        self.settings = replace(default_axis_settings(), interval_ms=100)

    def wait_for(self, condition):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(.005)
        self.fail("Timed out waiting for monitor")

    def test_field_reals_in_one_read_and_mixed_nonadjacent_types(self):
        client = Mock()
        client.db_read.return_value = struct.pack(">4f", 12431.5, -50.25, 1346.125, 1180.75)
        values = _read_values(client, _read_blocks(self.settings.axes), lambda: False)
        self.assertEqual(values, (12431.5, -50.25, 1346.125, 1180.75))
        client.db_read.assert_called_once_with(200, 320, 16)

        axes = (AxisAddress(18, 8, "DINT"), AxisAddress(18, 56, "LREAL"),
                AxisAddress(19, 4, "REAL"), AxisAddress(20, 0, "DINT"))
        client.db_read.reset_mock()
        client.db_read.side_effect = [struct.pack(fmt, val) for fmt, val in
                                      zip((">i", ">d", ">f", ">i"), (-1, 72.25, -.5, 0))]
        self.assertEqual(_read_values(client, _read_blocks(axes), lambda: False), (-1, 72.25, -.5, 0))
        self.assertEqual([c.args for c in client.db_read.call_args_list],
                         [(18, 8, 4), (18, 56, 8), (19, 4, 4), (20, 0, 4)])

    def test_bad_response_never_publishes_partial_values(self):
        axes = tuple(AxisAddress(30, i * 4, "REAL") for i in range(4))
        blocks = _read_blocks(axes)
        client = Mock()
        for data in (b'\x00' * 15, struct.pack(">4f", 0, float('nan'), 12, 4)):
            with self.subTest(data=data), self.assertRaises(ValueError):
                client.db_read.return_value = data
                _read_values(client, blocks, lambda: False)

    def test_loss_clears_values_and_preserves_last_success_then_reconnects(self):
        first = Mock()
        first.db_read.side_effect = [struct.pack(">4f", 1, 2, 3, 4), RuntimeError(b"socket lost")]
        second = Mock()
        second.db_read.return_value = struct.pack(">4f", 10, 20, 30, 40)
        clients = iter((first, second))

        @contextmanager
        def connection(settings):
            yield next(clients)

        monitor = AxisMonitor(self.settings, connection=connection)
        self.addCleanup(monitor.stop, 3)
        with patch("services.axis_monitor._RETRY_SECONDS", .15):
            monitor.start()
            self.wait_for(lambda: monitor.snapshot().values == (1, 2, 3, 4))
            first_at = monitor.snapshot().sampled_at
            self.wait_for(lambda: "socket lost" in monitor.snapshot().status)
            self.assertIsNone(monitor.snapshot().values)
            self.assertEqual(monitor.snapshot().sampled_at, first_at)
            self.wait_for(lambda: monitor.snapshot().values == (10, 20, 30, 40))
            self.assertGreaterEqual(monitor.snapshot().sampled_at, first_at)

    def test_close_reopen_during_read_reuses_worker_and_discards_stale_reply(self):
        first_read, release = threading.Event(), threading.Event()
        second_started, second_release = threading.Event(), threading.Event()
        sessions = []
        finished = []
        new_settings = replace(self.settings, slot=3)

        @contextmanager
        def connection(settings):
            sessions.append(settings)
            client = Mock()
            def read(db, offset, length):
                if settings == self.settings:
                    first_read.set()
                    release.wait(3)
                    return struct.pack(">4f", 1, 1, 1, 1)
                second_started.set()
                second_release.wait(3)
                return struct.pack(">4f", 2, 2, 2, 2)
            client.db_read.side_effect = read
            try:
                yield client
            finally:
                finished.append(settings)

        monitor = AxisMonitor(self.settings, connection=connection)
        self.addCleanup(monitor.stop, 3)
        self.addCleanup(second_release.set)
        self.addCleanup(release.set)
        monitor.start()
        self.assertTrue(first_read.wait(3))
        self.assertFalse(monitor.stop())
        monitor.start()
        monitor.configure(new_settings)
        monitor.start()
        self.assertIsNone(monitor.snapshot().values)
        release.set()
        self.assertTrue(second_started.wait(3))
        self.assertEqual(finished, [self.settings])
        self.assertEqual(sessions, [self.settings, new_settings])
        self.assertIsNone(monitor.snapshot().sampled_at)
        second_release.set()
        self.wait_for(lambda: monitor.snapshot().values == (2, 2, 2, 2))
        self.assertTrue(monitor.stop(3))
        self.assertIsNone(monitor.snapshot().values)
        self.assertEqual(finished, sessions)
