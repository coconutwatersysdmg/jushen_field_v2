import ctypes
import socket
import struct
import unittest
from unittest.mock import MagicMock, patch

from snap7.server import Server
from snap7.type import SrvArea

from services.db200_layout import (AREAS, RADAR_PHOTO_FLAG, RADAR_SEND,
                                   RADAR_SERIAL_WORD, VEHICLE_END_FLAG)
from services.db200_s7 import decode_block, s7_session


def fixture():
    data = bytearray(320)
    data[0] = 0b10000001
    data[1] = 0b10000010
    struct.pack_into(">f", data, 2, -33.125)
    struct.pack_into(">f", data, 56, 42.5)
    data[100] = 1
    data[101] = 0x80
    data[102:104] = b"\x00\x02"
    struct.pack_into(">f", data, 104, -14.25)
    struct.pack_into(">f", data, 120, 60.875)
    data[150] = 2
    struct.pack_into(">h", data, 152, -32768)
    struct.pack_into(">i", data, 156, -2147483648)
    struct.pack_into(">i", data, 288, 2147483647)
    data[310] = 1
    struct.pack_into(">h", data, 318, 32767)
    return data


class Db200S7Tests(unittest.TestCase):
    def test_vehicle_control_bits_and_signed_word_304_are_independent(self):
        for bits, serial in ((0, 0), (1, 1), (2, 30000), (3, -1), (0xfc, 32767)):
            with self.subTest(bits=bits, serial=serial):
                data = fixture()
                data[151] = bits
                struct.pack_into(">hhh", data, 304, serial, -1234, 1234)
                values, errors = decode_block(data)
                self.assertFalse(errors)
                radar = values[RADAR_SEND]
                self.assertIs(radar[RADAR_PHOTO_FLAG], bool(bits & 1))
                self.assertIs(radar[VEHICLE_END_FLAG], bool(bits & 2))
                self.assertEqual(radar[RADAR_SERIAL_WORD], serial)
                self.assertEqual((radar["Int1"], radar["Int2"]), (-1234, 1234))

    def test_layout_and_corrupt_area(self):
        data = fixture()
        values, errors = decode_block(data)
        self.assertEqual(errors, {})
        self.assertEqual(sum(len(row) for row in values.values()), 225)
        fork = values["视觉引导叉取send"]
        self.assertIs(fork["开始处理标志"], True)
        self.assertEqual([fork[f"Bool{i}"] for i in (6, 7, 8, 9, 15)],
                         [False, True, False, True, True])
        self.assertEqual(fork["拍照位坐标X"], -33.125)
        self.assertEqual(values["视觉垂直度send"]["中心点_偏转1"], 42.5)
        self.assertEqual(values["视觉角点send"]["拍照位"], 2)
        radar = values["雷达数据send"]
        self.assertTrue(radar["高低板车标志"])
        self.assertFalse(radar["开始处理标志"])
        self.assertEqual(radar["有无垫木"], -32768)
        self.assertEqual(radar["长度"], -2147483648)
        self.assertEqual(radar["坐标Z8"], 2147483647)
        self.assertTrue(values["雷达数据rev"]["处理完毕标志"])
        self.assertEqual(values["雷达数据rev"]["Int3"], 32767)
        for value in (float("nan"), float("inf"), float("-inf")):
            struct.pack_into(">f", data, 2, value)
            readings, errors = decode_block(data)
            self.assertEqual(set(readings), set(AREAS) - {"视觉引导叉取send"})
            self.assertIn("拍照位坐标X", errors["视觉引导叉取send"])
        with self.assertRaisesRegex(ValueError, "319"):
            decode_block(data[:-1])

    def test_corner_photo_position_is_a_signed_big_endian_word_at_102(self):
        data = fixture()
        for encoded, expected in (
            (b"\x00\x00", 0), (b"\x00\x02", 2), (b"\xff\xfe", -2),
            (b"\x80\x00", -32768), (b"\x7f\xff", 32767),
        ):
            with self.subTest(encoded=encoded):
                data[102:104] = encoded
                readings, errors = decode_block(data)
                self.assertFalse(errors)
                corner = readings["视觉角点send"]
                self.assertIs(type(corner["拍照位"]), int)
                self.assertEqual(corner["拍照位"], expected)
                self.assertIs(corner["开始处理标志"], True)  # DBX100.0
                self.assertIs(corner["Bool15"], True)  # DBX101.7
                self.assertEqual(corner["拍照位坐标X"], -14.25)  # DBD104
                self.assertEqual(corner["拍照结果坐标X"], 60.875)  # DBD120

    def test_single_db_read_and_release_after_failure(self):
        with patch("services.db200_s7.Client") as factory:
            client = MagicMock()
            factory.return_value.__enter__.return_value = client
            client.db_read.side_effect = RuntimeError(b"CPU: Function refused")
            client.get_last_error.return_value = 0x02300000
            with self.assertRaisesRegex(PermissionError, "权限"):
                with s7_session("127.0.0.1", 0, 1, 1099) as read:
                    read()
            client.connect.assert_called_once_with("127.0.0.1", 0, 1, tcp_port=1099)
            client.db_read.assert_called_once_with(200, 0, 320)
            client.disconnect.assert_called_once()
            factory.return_value.__exit__.assert_called_once()

    def test_framed_read_on_local_s7_server(self):
        data = fixture()
        shared = (ctypes.c_uint8 * len(data)).from_buffer(data)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        with Server(log=False) as server:
            server.register_area(SrvArea.DB, 200, shared)
            server.start_to("127.0.0.1", tcp_port=port)
            try:
                with s7_session("127.0.0.1", 0, 1, port) as read:
                    self.assertEqual(read(), decode_block(data))
                server.unregister_area(SrvArea.DB, 200)
                with self.assertRaisesRegex(ValueError, "DB200"):
                    with s7_session("127.0.0.1", 0, 1, port) as read:
                        read()
            finally:
                server.stop()
