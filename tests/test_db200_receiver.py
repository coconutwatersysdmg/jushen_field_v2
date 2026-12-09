"""Exercise DB200 rising-edge archiving through the receiver with offline PLC reads."""
import unittest
from datetime import datetime, timedelta
from unittest.mock import AsyncMock, Mock, patch

from config import GROUP_LABELS
from services.db200_layout import AREAS
from services.db200_receiver import FieldDB200
from services.db200_s7 import decode_block


RADAR = "雷达数据"
CORNER = "视觉角点"
FORK = "视觉引导叉取"
GROUPS = (RADAR, CORNER, FORK, "视觉垂直度")
RADAR_AREAS = {RADAR + "send", RADAR + "rev"}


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


def selected(packet, *rising):
    expected = {group + suffix for group in rising for suffix in ("send", "rev")}
    return {area: fields for area, fields in packet[0].items() if area in expected}


def accepting_db():
    db = Mock()
    db.save_db200_cycle.side_effect = lambda values, *args, **kwargs: dict.fromkeys(values, 1)
    return db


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

        # Snapshot timestamps display to the second; give each poll a distinct time.
        ticks = (datetime(2026, 12, 9, 12) + timedelta(seconds=i)
                 for i in range(sum(len(session) for session in sessions)))
        with patch("services.db200_receiver.datetime") as clock, \
                patch.object(receiver, "_" + receiver.protocol + "_samples", samples), \
                patch("services.db200_receiver.asyncio.sleep", new_callable=AsyncMock):
            clock.now.side_effect = ticks
            await receiver._receive()
        self.assertEqual(len(states), sum(len(s) for s in sessions))
        for call in receiver.db.save_db200_cycle.call_args_list:
            self.assertNotIn("first_by_fields", call.kwargs)
        return states

    async def test_each_send_rise_saves_once_and_simultaneous_rises_share_one_cycle(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        packets = [poll(starts=GROUPS), poll(starts=GROUPS), poll(), poll(dones=GROUPS, length=90)]
        expected = []
        for i, group in enumerate(GROUPS, start=1):
            rise = poll(starts=[group], length=i)
            packets.extend([rise, poll(starts=[group], dones=[group], length=100 + i)])
            expected.append(selected(rise, group))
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

    async def test_held_radar_and_fork_are_excluded_from_other_edges_but_remain_live(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        radar_rise = poll(starts=[RADAR], length=5000)
        packets = [poll(), radar_rise]
        expected = [selected(radar_rise, RADAR)]
        for group in (CORNER, FORK, CORNER, FORK):
            trigger = poll(starts=[RADAR, group], dones=[RADAR], length=6800)
            packets.extend([trigger, poll(starts=[RADAR], length=5000)])
            expected.append(selected(trigger, group))
        fork_held = poll(starts=[FORK], length=5000)
        other_trigger = poll(starts=[FORK, CORNER], length=5000)
        packets.extend([fork_held, other_trigger, poll()])
        expected.extend([selected(fork_held, FORK), selected(other_trigger, CORNER)])
        next_radar_rise = poll(starts=[RADAR], length=5500)
        packets.append(next_radar_rise)
        expected.append(selected(next_radar_rise, RADAR))
        states = await self.receive(receiver, packets)
        calls = [c.args for c in db.save_db200_cycle.call_args_list]
        self.assertEqual([args[0] for args in calls], expected)
        self.assertNotEqual(calls[0][3], calls[-1][3])

        labels = {
            RADAR: GROUP_LABELS["RADAR"], CORNER: GROUP_LABELS["VISION_CORNER"],
            FORK: GROUP_LABELS["VISION_FORK"], "视觉垂直度": GROUP_LABELS["VERTICALITY"],
        }
        radar_label = labels[RADAR]
        first_time = calls[0][2].strftime("%H:%M:%S")
        for (readings, _), (rows, _) in zip(packets, states):
            for group, label in labels.items():
                self.assertEqual(rows[label]["start_flag"], readings[group + "send"]["开始处理标志"])
                self.assertEqual(rows[label]["done_flag"], readings[group + "rev"]["处理完毕标志"])
        for rows, _ in states[1:-1]:
            self.assertEqual(rows[radar_label]["payload"], first_time)
        last_time = calls[-1][2].strftime("%H:%M:%S")
        self.assertNotEqual(first_time, last_time)
        self.assertEqual(states[-1][0][radar_label]["payload"], last_time)

    async def test_missing_area_resets_its_own_baseline_while_other_sends_can_trigger(self):
        db = accepting_db()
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
        self.assertEqual([args[0] for args in calls], [selected(corner_rise, CORNER), selected(radar_rise, RADAR)])
        self.assertNotIn(radar_send, calls[0][0])
        self.assertNotIn(radar_rev, calls[1][0])
        radar = GROUP_LABELS["RADAR"]
        self.assertIsNone(states[2][0][radar]["start_flag"])
        self.assertIs(states[3][0][radar]["start_flag"], True)
        self.assertIsNone(states[5][0][radar]["done_flag"])
        self.assertIn(radar_rev, states[5][1][1])
        self.assertIsNone(states[7][0][radar]["start_flag"])
        self.assertIsNone(states[7][0][radar]["done_flag"])
        self.assertNotIn(radar_rev, receiver._saved_at)
        self.assertEqual(receiver._saved_at[radar_send], calls[1][2])

    async def test_radar_rise_notifies_signal_after_successful_save(self):
        db = accepting_db()
        notices = []
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001,
                              on_signal=lambda area, key, when: notices.append((area, key, when)))
        rise = poll(starts=[RADAR], length=46)
        await self.receive(receiver, [poll(), rise, poll()])
        self.assertEqual(len(notices), 1)
        area, key, when = notices[0]
        self.assertEqual(area, RADAR + "send")
        self.assertEqual(key, db.save_db200_cycle.call_args.args[3])
        self.assertEqual(when, db.save_db200_cycle.call_args.args[2])

    async def test_failed_save_does_not_notify_and_vision_area_still_notifies(self):
        db = Mock()
        notices = []
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001,
                              on_signal=lambda area, key, when: notices.append((area, key, when)))
        corner = poll(starts=[CORNER])
        # 第一次写库失败不通知；第二次成功只通知角点 send（UI 侧再按区域过滤）。
        db.save_db200_cycle.side_effect = [OSError("boom"),
                                           dict.fromkeys(selected(corner, CORNER), 1)]
        await self.receive(receiver, [poll(), corner, corner])
        self.assertEqual([n[0] for n in notices], [CORNER + "send"])

    async def test_notification_error_does_not_stop_receiver(self):
        db = accepting_db()
        calls = []
        def explode(area, key, when):
            calls.append(area)
            raise RuntimeError("callback broken")
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001, on_signal=explode)
        await self.receive(receiver, [poll(), poll(starts=[RADAR], length=46), poll()])
        self.assertEqual(calls, [RADAR + "send"])
        self.assertEqual(db.save_db200_cycle.call_count, 1)

    async def test_first_read_after_disconnect_cannot_trigger_using_old_low(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        rise = poll(starts=[RADAR], length=46)
        await self.receive(receiver, [poll()],
                           [poll(starts=[RADAR], length=41), poll(), rise])
        db.save_db200_cycle.assert_called_once()
        self.assertEqual(db.save_db200_cycle.call_args.args[0], selected(rise, RADAR))

    async def test_identical_data_on_separate_rises_saves_each_new_event_for_every_group(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        packets = [poll()]
        expected = []
        for group in GROUPS:
            first = poll(starts=[group], length=4500)
            second = poll(starts=[group], length=4500)
            packets.extend([first, first, poll(), second, poll()])
            expected.extend([selected(first, group), selected(second, group)])
        await self.receive(receiver, packets)
        calls = db.save_db200_cycle.call_args_list
        self.assertEqual([call.args[0] for call in calls], expected)
        self.assertEqual(len({call.args[3] for call in calls}), 2 * len(GROUPS))

    async def test_write_retry_reuses_full_triggering_snapshot_timestamp_and_key(self):
        db = Mock()
        receiver = FieldDB200(db, protocol="opcua", poll_s=0.001)
        rise = poll(starts=[RADAR, CORNER, FORK], dones=[CORNER], length=215)
        held = poll(starts=[RADAR, CORNER, FORK], dones=[RADAR], length=216)
        batch = selected(rise, RADAR, CORNER, FORK)
        db.save_db200_cycle.side_effect = [OSError("connection lost during commit"), dict.fromkeys(batch, 1)]
        await self.receive(receiver, [poll(), rise, held])
        attempts = db.save_db200_cycle.call_args_list
        self.assertEqual(len(attempts), 2)
        self.assertEqual(attempts[0], attempts[1])
        self.assertEqual(attempts[0].args[0], batch)
        self.assertEqual(receiver._saved_at, dict.fromkeys(batch, attempts[0].args[2]))

    async def test_vision_only_write_retry_does_not_advance_radar_timestamp(self):
        db = Mock()
        receiver = FieldDB200(db, protocol="opcua", poll_s=0.001)
        radar = poll(starts=[RADAR])
        corner = poll(starts=[RADAR, CORNER], dones=[RADAR])
        db.save_db200_cycle.side_effect = [dict.fromkeys(selected(radar, RADAR), 1),
                                          OSError("commit status unknown"), dict.fromkeys(selected(corner, CORNER), 1)]
        await self.receive(receiver, [poll(), radar, corner, corner])
        first, retrying, committed = db.save_db200_cycle.call_args_list
        self.assertEqual(retrying, committed)
        self.assertEqual(committed.args[0], selected(corner, CORNER))
        for area in RADAR_AREAS:
            self.assertEqual(receiver._saved_at[area], first.args[2])
