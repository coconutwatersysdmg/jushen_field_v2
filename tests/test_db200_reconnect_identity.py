"""Vehicle ownership after a missed end pulse, using real decoded frames and MySQL."""
import asyncio
import os
import unittest

from services.db200_receiver import FieldDB200
from services.db200_s7 import decode_block
from storage import Database
from test_db200_storage import create_test_schema
from test_db200_vehicle_pipeline import block


@unittest.skipUnless(os.getenv('DB200_TEST_MYSQL') == '1', 'Opt-in local MySQL test')
class ReconnectIdentityTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.db = Database(database=create_test_schema(self.addCleanup))
        self.addCleanup(self.db.close)
        self.events = []

    async def read(self, *frames):
        reader = FieldDB200(self.db, endpoint='127.0.0.1', protocol='s7', poll_s=.001,
            on_signal=lambda area, key, when: self.events.append(area))
        reader.on_vehicle_unconfirmed = lambda when: self.events.append('待确认')
        reader.on_vehicle_end = lambda when: self.events.append('结束')
        async def samples():
            for frame in frames:
                yield decode_block(frame)
            reader._closing.set()
        reader._s7_samples = samples
        await asyncio.wait_for(reader._receive(), timeout=8)

    async def test_preceding_truck_is_not_reused_after_idle_reconnect(self):
        await self.read(block(photo=True, serial=128, length=8100))
        self.events.clear()
        await self.read(block(serial=128), block(serial=128, fork=True, corner=True),
                        block(photo=True, serial=128), block(photo=True, serial=128, fork=True),
                        block(photo=True, serial=128), block(photo=True, serial=129, length=9200,
                                                            fork=True, corner=True))
        first, second = self.db.fetch('vehicle_run', order='run_id')
        self.assertEqual((first['vehicle_serial'], first['status']), (128, '已完成'))
        self.assertEqual((second['vehicle_serial'], second['status']), (129, '进行中'))
        forks = self.db.fetch('plc_db200_fork_send', order='id')
        self.assertEqual([(r['vehicle_cycle_id'], r['vehicle_serial'], r['pallet_seq']) for r in forks],
                         [(None, None, None), (None, None, None), (second['run_id'], 129, 1)])
        corners = self.db.fetch('plc_db200_corner_send', order='id')
        self.assertEqual([r['vehicle_cycle_id'] for r in corners], [None, second['run_id']])
        radar = self.db.fetch('plc_db200_radar_send', order='id')
        self.assertEqual([(r['vehicle_serial'], r['长度']) for r in radar], [(128,8100),(129,9200)])
        self.assertEqual(self.events, ['待确认','雷达数据send','视觉引导叉取send','视觉角点send'])

    async def test_observed_end_releases_pending_fork_for_next_truck(self):
        await self.read(block(photo=True, serial=128))
        self.events.clear()
        await self.read(block(serial=128), block(serial=128, end=True), block(serial=128),
                        block(serial=128, fork=True), block(photo=True, serial=129))
        self.assertEqual(self.events, ['待确认','结束','视觉引导叉取send','雷达数据send'])
        fork, = self.db.fetch('plc_db200_fork_send')
        self.assertEqual((fork['vehicle_serial'], fork['pallet_seq']), (129, 1))
