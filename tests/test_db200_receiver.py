"""Exercise DB200 rising-edge archiving through the receiver with offline PLC reads."""
import unittest
from unittest.mock import AsyncMock, Mock, patch

from config import GROUP_LABELS
from services.db200_layout import AREAS
from services.db200_receiver import FieldDB200
from services.db200_s7 import decode_block


RADAR = "雷达数据"
CORNER = "视觉角点"
GROUPS = (RADAR, CORNER, "视觉引导叉取", "视觉垂直度")


def poll(*, starts=(), dones=(), length=0, missing=()):
    values, errors = decode_block(bytes(320))
    for group in starts:
        values[group + "send"]["开始处理标志"] = True
    for group in dones:
        values[group + "rev"]["处理完毕标志"] = True
    values[RADAR + "send"]["长度"] = length
    for area in missing:
        del values[area]
        errors[area] = "数据不可用"
    return values, errors


class RisingEdgeArchiveTests(unittest.IsolatedAsyncioTestCase):
    async def receive(self, receiver, *sessions):
        """Record the live display after each read and disconnect between sessions."""
        remaining = iter(sessions)
        states = []

        async def samples():
            packets = next(remaining, None)
            if packets is None:
                receiver._closing.set()
                return
            for values, errors in packets:
                yield values, errors
                rows, _ = receiver.snapshot()
                states.append(({r["label"]: r for r in rows}, receiver.status()))
            if len(states) < sum(len(s) for s in sessions):
                raise ConnectionError("模拟 PLC 读连接中断")
            receiver._closing.set()

        with patch.object(receiver, "_" + receiver.protocol + "_samples", samples), \
                patch("services.db200_receiver.asyncio.sleep", new_callable=AsyncMock):
            await receiver._receive()
        self.assertEqual(len(states), sum(len(s) for s in sessions))
        return states

    async def test_each_send_rise_saves_once_and_simultaneous_rises_share_one_cycle(self):
        db = Mock()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        packets = [poll(starts=GROUPS), poll(starts=GROUPS), poll(), poll(dones=GROUPS, length=90)]
        expected = []
        for i, group in enumerate(GROUPS, start=1):
            rise = poll(starts=[group], length=i)
            packets.extend([rise, poll(starts=[group], dones=[group], length=100 + i)])
            expected.append(rise[0])
        simultaneous = poll(starts=GROUPS, dones=GROUPS, length=200)
        packets.extend([poll(), simultaneous, poll(starts=GROUPS, length=201), poll()])
        expected.append(simultaneous[0])

        states = await self.receive(receiver, packets)
        calls = [call.args for call in db.save_db200_cycle.call_args_list]
        self.assertEqual([args[0] for args in calls], expected)
        self.assertEqual({args[1] for args in calls}, {receiver.endpoint})
        self.assertEqual(len({args[3] for args in calls}), len(expected))
        self.assertEqual(receiver._saved_at, dict.fromkeys(AREAS, calls[-1][2]))

        label = GROUP_LABELS["RADAR"]
        self.assertIs(states[0][0][label]["start_flag"], True)
        self.assertEqual(states[0][0][label]["payload"], "")
        done_without_rise = states[3][0][label]
        self.assertIs(done_without_rise["start_flag"], False)
        self.assertIs(done_without_rise["done_flag"], True)
        self.assertEqual(done_without_rise["payload"], "")
        last_live = states[-1][0][label]
        self.assertIs(last_live["start_flag"], False)
        self.assertIs(last_live["done_flag"], False)
        self.assertEqual(last_live["payload"], calls[-1][2].strftime("%H:%M:%S"))

    async def test_missing_area_resets_its_own_baseline_while_other_sends_can_trigger(self):
        db = Mock()
        receiver = FieldDB200(db, protocol="opcua", poll_s=0.001)
        radar_send, radar_rev = RADAR + "send", RADAR + "rev"
        corner_rise = poll(starts=[CORNER], missing=[radar_send])
        radar_rise = poll(starts=[RADAR], missing=[radar_rev], length=285)
        packets = [
            poll(), poll(missing=[radar_send]), corner_rise,
            poll(starts=[RADAR, CORNER]),  # Recovered radar first arrives high.
            poll(), radar_rise, poll(starts=[RADAR]), poll(missing=AREAS),
            poll(starts=GROUPS), poll(starts=GROUPS),
        ]
        states = await self.receive(receiver, packets)
        calls = [c.args for c in db.save_db200_cycle.call_args_list]
        self.assertEqual([args[0] for args in calls], [corner_rise[0], radar_rise[0]])
        self.assertNotIn(radar_send, calls[0][0])
        self.assertNotIn(radar_rev, calls[1][0])
        radar = GROUP_LABELS["RADAR"]
        self.assertIsNone(states[2][0][radar]["start_flag"])
        self.assertIs(states[3][0][radar]["start_flag"], True)
        self.assertIsNone(states[5][0][radar]["done_flag"])
        self.assertIn(radar_rev, states[5][1][1])
        self.assertIsNone(states[7][0][radar]["start_flag"])
        self.assertIsNone(states[7][0][radar]["done_flag"])
        self.assertEqual(receiver._saved_at[radar_rev], calls[0][2])
        self.assertEqual(receiver._saved_at[radar_send], calls[1][2])

    async def test_first_read_after_disconnect_cannot_trigger_using_old_low(self):
        db = Mock()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        rise = poll(starts=[RADAR], length=46)
        await self.receive(receiver, [poll()],
                           [poll(starts=[RADAR], length=41), poll(), rise])
        db.save_db200_cycle.assert_called_once()
        self.assertEqual(db.save_db200_cycle.call_args.args[0], rise[0])

    async def test_write_retry_reuses_full_triggering_snapshot_timestamp_and_key(self):
        db = Mock()
        db.save_db200_cycle.side_effect = [OSError("connection lost during commit"), None]
        receiver = FieldDB200(db, protocol="opcua", poll_s=0.001)
        rise = poll(starts=[RADAR, CORNER], dones=[CORNER], length=215)
        held = poll(starts=[RADAR, CORNER], dones=[RADAR], length=216)
        await self.receive(receiver, [poll(), rise, held])
        attempts = db.save_db200_cycle.call_args_list
        self.assertEqual(len(attempts), 2)
        self.assertEqual(attempts[0], attempts[1])
        self.assertEqual(attempts[0].args[0], rise[0])
        self.assertEqual(receiver._saved_at, dict.fromkeys(AREAS, attempts[0].args[2]))
