"""Exercise the S7 block decoder, receiver and actual MySQL transactions together."""
import asyncio
import os
import struct
import unittest

from services.mech_db200_compare import bind_result, lookup_photo_signal
from services.db200_receiver import FieldDB200
from services.db200_s7 import BLOCK_SIZE, decode_block
from storage import Database
from test_db200_storage import create_test_schema


def block(*, serial=0, photo=False, end=False, fork=False, fork_x=0, corner=False,
          vertical=False, scan=False, length=0, radar_rev_word=0):
    data = bytearray(BLOCK_SIZE)
    data[0], data[100], data[50], data[150] = fork, corner, vertical, scan
    data[151] = int(photo) | (int(end) << 1)
    struct.pack_into(">f", data, 18, fork_x)
    struct.pack_into(">h", data, 304, serial)
    struct.pack_into(">h", data, 312, radar_rev_word)
    struct.pack_into(">i", data, 156, length)
    return data


@unittest.skipUnless(os.getenv("DB200_TEST_MYSQL") == "1", "Opt-in local MySQL test")
class VehiclePipelineTests(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        cls.db = Database(database=create_test_schema(cls.addClassCleanup))
        cls.addClassCleanup(cls.db.close)

    async def poll(self, frames, signals):
        reader = FieldDB200(self.db, endpoint="127.0.0.1", protocol="s7", poll_s=0.001,
                            on_signal=lambda area, key, when: signals.append((area, key)))
        reader.on_vehicle_end = lambda when: signals.append(("结束", None))
        reader.on_vehicle_resume = lambda serial, when: signals.append(("重连确认", serial))

        async def samples():
            for frame in frames:
                yield decode_block(frame)
            reader._closing.set()

        reader._s7_samples = samples
        await asyncio.wait_for(reader._receive(), timeout=8)

    async def test_radar_saved_once_and_later_forks_follow_vehicle_order(self):
        signals = []
        await self.poll([block(), block(fork=True, fork_x=10, scan=True), block(),
                         block(fork=True, fork_x=20),
                         block(photo=True, serial=0, length=8000, radar_rev_word=12)], signals)
        # Reconnect before the PLC supplies the serial. The original scan must survive.
        await self.poll([block(photo=True, serial=30000, length=8100, radar_rev_word=13)], signals)
        first, = self.db.fetch("plc_db200_radar_send")
        self.assertEqual((first["vehicle_serial"], first["长度"]), (30000, 8000))
        self.assertIsNotNone(first["radar_data_at"])
        mirror, = self.db.fetch("plc_db200_radar_rev")
        self.assertEqual((mirror["Int0"], mirror["vehicle_serial"], mirror["sample_key"]),
                         (12, 30000, first["sample_key"]))

        await self.poll([
            block(photo=True, serial=30000, length=9100),
            block(photo=True, serial=30000, length=9100, fork=True, fork_x=30, corner=True, vertical=True),
            block(photo=True, serial=30000, length=9120, fork=True, fork_x=-999),
            block(photo=True, serial=30000), block(photo=True, serial=30000, fork=True, fork_x=40),
            block(photo=True, end=True, serial=30000),
            block(photo=True, end=True, serial=30000, fork=True, fork_x=50),
            block(photo=True, end=True, serial=30000, fork=True, fork_x=-999),
        ], signals)
        after_late_forks, = self.db.fetch("plc_db200_radar_send")
        self.assertEqual(after_late_forks, first)
        forks = self.db.fetch("plc_db200_fork_send", order="id")
        self.assertEqual([(r["vehicle_serial"], r["pallet_seq"], r["拍照结果坐标X"]) for r in forks],
                         [(30000, 1, 10), (30000, 2, 20), (30000, 3, 30), (30000, 4, 40), (None, 1, 50)])
        early = forks[-1]
        photo = r"C:\camera\rgb_next_vehicle.jpg"
        pallet_id = self.db.insert("pallet_task", {
            "run_id": early["vehicle_cycle_id"], "round_no": 1, "pick_photo_path": photo,
        })
        bound = bind_result(self.db, sample_key=early["sample_key"], pallet_id=pallet_id, photo_path=photo)
        self.assertEqual(bound.get("inserted"), 1, bound)
        for table in ("pallet_task", "mech_db200_compare"):
            row, = self.db.fetch(table, where="pallet_id=%s", params=(pallet_id,))
            self.assertIsNone(row["vehicle_serial"])

        await self.poll([block(), block(photo=True, serial=1, length=8000),
                         block(photo=True, serial=1, length=9200, fork=True, fork_x=60),
                         block(photo=True, end=True, serial=1)], signals)
        forks = self.db.fetch("plc_db200_fork_send", order="id")
        self.assertEqual([(r["vehicle_serial"], r["pallet_seq"], r["拍照结果坐标X"]) for r in forks],
                         [(30000, 1, 10), (30000, 2, 20), (30000, 3, 30), (30000, 4, 40), (1, 1, 50), (1, 2, 60)])
        linked = lookup_photo_signal(self.db, photo_path=photo, pallet_id=pallet_id)
        self.assertIsNotNone(linked)
        self.assertEqual((linked["id"], linked["vehicle_serial"], linked["pallet_seq"], linked["拍照结果坐标X"]),
                         (early["id"], 1, 1, 50))
        for table in ("pallet_task", "mech_db200_compare"):
            row, = self.db.fetch(table, where="pallet_id=%s", params=(pallet_id,))
            self.assertEqual((row["vehicle_serial"], row["run_id"]), (1, early["vehicle_cycle_id"]))
        radars = self.db.fetch("plc_db200_radar_send", order="id")
        self.assertEqual([(r["vehicle_serial"], r["长度"]) for r in radars], [(30000, 8000), (1, 8000)])
        self.assertEqual(radars[0], first)
        cycles = {r["vehicle_serial"]: r["vehicle_cycle_id"] for r in radars}
        for r in forks:
            self.assertEqual(r["vehicle_cycle_id"], cycles[r["vehicle_serial"]])
        for name in ("corner", "verticality"):
            for direction in ("send", "rev"):
                row, = self.db.fetch(f"plc_db200_{name}_{direction}")
                self.assertEqual((row["vehicle_serial"], row["vehicle_cycle_id"]), (30000, first["vehicle_cycle_id"]))
        self.assertEqual(sum(area == "雷达数据send" for area, _ in signals), 2)
        lifecycle = [(area, key if area == "重连确认" else None) for area, key in signals
                     if area in ("雷达数据send", "重连确认", "结束")]
        self.assertEqual(lifecycle, [("雷达数据send", None), ("重连确认", 30000), ("结束", None),
                                     ("雷达数据send", None), ("结束", None)])
        self.assertEqual([key for area, key in signals if area == "视觉引导叉取send"],
                         [r["sample_key"] for r in forks])
