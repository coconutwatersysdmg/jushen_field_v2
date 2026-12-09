"""Exercise DB200 rising-edge archiving through the receiver with offline PLC reads."""
import unittest
from datetime import datetime, timedelta
from unittest.mock import AsyncMock, Mock, patch

from config import GROUP_LABELS
from services.db200_layout import AREAS, RADAR_PHOTO_FLAG, RADAR_SEND, RADAR_SERIAL_WORD, VEHICLE_END_FLAG
from services.db200_receiver import FieldDB200
from services.db200_s7 import decode_block


RADAR = "雷达数据"
CORNER = "视觉角点"
FORK = "视觉引导叉取"
VERT = "视觉垂直度"
GROUPS = (VERT, CORNER, FORK)


def poll(*, starts=(), dones=(), length=0, missing=(), photo=False, end=False, serial=0):
    values, errors = decode_block(bytes(320))
    for group in starts:
        values[group + "send"]["开始处理标志"] = True
    for group in dones:
        values[group + "rev"]["处理完毕标志"] = True
    values[RADAR_SEND].update({"长度": length, RADAR_PHOTO_FLAG: photo,
                               VEHICLE_END_FLAG: end, RADAR_SERIAL_WORD: serial})
    values[VERT + "send"]["中心点_偏转0"] = float(length)
    for area in missing:
        del values[area]
        errors[area] = "数据不可用"
    return values, errors


def selected(packet, *rising):
    expected = {group + suffix for group in rising for suffix in ("send", "rev")}
    return {area: fields for area, fields in packet[0].items() if area in expected}


def accepting_db(*outcomes):
    db = Mock()
    db._run_sql.return_value = []
    replies = iter(outcomes)

    def save(values, endpoint, sampled_at, receipt, *, radar_control, radar_snapshot, resync):
        if not values:
            return {}
        result = next(replies, None)
        if isinstance(result, Exception):
            raise result
        return dict.fromkeys(values if result is None else result, receipt)

    db.save_db200_vehicle_poll.side_effect = save
    return db


def business_calls(db):
    return [call for call in db.save_db200_vehicle_poll.call_args_list if call.args[0]]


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
        for call in business_calls(receiver.db):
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
        expected.append(selected(simultaneous, *GROUPS))

        states = await self.receive(receiver, packets)
        calls = [call.args for call in business_calls(db)]
        self.assertEqual([args[0] for args in calls], expected)
        self.assertEqual({args[1] for args in calls}, {receiver.endpoint})
        self.assertEqual(len({args[3] for args in calls}), len(expected))
        self.assertEqual(receiver._saved_at, dict.fromkeys(selected(simultaneous, *GROUPS), calls[-1][2]))

        label = GROUP_LABELS["VERTICALITY"]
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

    async def test_held_verticality_and_fork_are_excluded_from_other_edges_but_remain_live(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        verticality_rise = poll(starts=[VERT], length=5000)
        packets = [poll(), verticality_rise]
        expected = [selected(verticality_rise, VERT)]
        for group in (CORNER, FORK, CORNER, FORK):
            trigger = poll(starts=[VERT, group], dones=[VERT], length=6800)
            packets.extend([trigger, poll(starts=[VERT], length=5000)])
            expected.append(selected(trigger, group))
        fork_held = poll(starts=[FORK], length=5000)
        other_trigger = poll(starts=[FORK, CORNER], length=5000)
        packets.extend([fork_held, other_trigger, poll()])
        expected.extend([selected(fork_held, FORK), selected(other_trigger, CORNER)])
        next_verticality_rise = poll(starts=[VERT], length=5500)
        packets.append(next_verticality_rise)
        expected.append(selected(next_verticality_rise, VERT))
        states = await self.receive(receiver, packets)
        calls = [c.args for c in business_calls(db)]
        self.assertEqual([args[0] for args in calls], expected)
        self.assertNotEqual(calls[0][3], calls[-1][3])

        labels = {
            CORNER: GROUP_LABELS["VISION_CORNER"],
            FORK: GROUP_LABELS["VISION_FORK"], "视觉垂直度": GROUP_LABELS["VERTICALITY"],
        }
        verticality_label = labels[VERT]
        first_time = calls[0][2].strftime("%H:%M:%S")
        for (readings, _), (rows, _) in zip(packets, states):
            for group, label in labels.items():
                self.assertEqual(rows[label]["start_flag"], readings[group + "send"]["开始处理标志"])
                self.assertEqual(rows[label]["done_flag"], readings[group + "rev"]["处理完毕标志"])
        for rows, _ in states[1:-1]:
            self.assertEqual(rows[verticality_label]["payload"], first_time)
        last_time = calls[-1][2].strftime("%H:%M:%S")
        self.assertNotEqual(first_time, last_time)
        self.assertEqual(states[-1][0][verticality_label]["payload"], last_time)

    async def test_missing_area_resets_its_own_baseline_while_other_sends_can_trigger(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="opcua", poll_s=0.001)
        verticality_send, verticality_rev = VERT + "send", VERT + "rev"
        corner_rise = poll(starts=[CORNER], missing=[verticality_send])
        verticality_rise = poll(starts=[VERT], missing=[verticality_rev], length=285)
        packets = [
            poll(), poll(missing=[verticality_send]), corner_rise,
            poll(starts=[VERT, CORNER]),  # Recovered verticality first arrives high.
            poll(), verticality_rise, poll(starts=[VERT]), poll(missing=AREAS),
            poll(starts=GROUPS), poll(starts=GROUPS),
        ]
        states = await self.receive(receiver, packets)
        calls = [c.args for c in business_calls(db)]
        self.assertEqual([args[0] for args in calls], [selected(corner_rise, CORNER), selected(verticality_rise, VERT)])
        self.assertNotIn(verticality_send, calls[0][0])
        self.assertNotIn(verticality_rev, calls[1][0])
        verticality = GROUP_LABELS["VERTICALITY"]
        self.assertIsNone(states[2][0][verticality]["start_flag"])
        self.assertIs(states[3][0][verticality]["start_flag"], True)
        self.assertIsNone(states[5][0][verticality]["done_flag"])
        self.assertIn(verticality_rev, states[5][1][1])
        self.assertIsNone(states[7][0][verticality]["start_flag"])
        self.assertIsNone(states[7][0][verticality]["done_flag"])
        self.assertNotIn(verticality_rev, receiver._saved_at)
        self.assertEqual(receiver._saved_at[verticality_send], calls[1][2])

    async def test_verticality_rise_notifies_signal_after_successful_save(self):
        db = accepting_db()
        notices = []
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001,
                              on_signal=lambda area, key, when: notices.append((area, key, when)))
        rise = poll(starts=[VERT], length=46)
        await self.receive(receiver, [poll(), rise, poll()])
        self.assertEqual(len(notices), 1)
        area, key, when = notices[0]
        self.assertEqual(area, VERT + "send")
        self.assertEqual(key, business_calls(db)[-1].args[3])
        self.assertEqual(when, business_calls(db)[-1].args[2])

    async def test_failed_save_does_not_notify_and_vision_area_still_notifies(self):
        db = accepting_db(OSError('boom'))
        notices = []
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001,
                              on_signal=lambda area, key, when: notices.append((area, key, when)))
        corner = poll(starts=[CORNER])
        # 第一次写库失败不通知；第二次成功只通知角点 send（UI 侧再按区域过滤）。
        await self.receive(receiver, [poll(), corner, corner])
        self.assertEqual([n[0] for n in notices], [CORNER + "send"])

    async def test_notification_error_does_not_stop_receiver(self):
        db = accepting_db()
        calls = []
        def explode(area, key, when):
            calls.append(area)
            raise RuntimeError("callback broken")
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001, on_signal=explode)
        await self.receive(receiver, [poll(), poll(starts=[VERT], length=46), poll()])
        self.assertEqual(calls, [VERT + "send"])
        self.assertEqual(len(business_calls(db)), 1)

    async def test_first_read_after_disconnect_cannot_trigger_using_old_low(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        rise = poll(starts=[VERT], length=46)
        await self.receive(receiver, [poll()],
                           [poll(starts=[VERT], length=41), poll(), rise])
        self.assertEqual(len(business_calls(db)), 1)
        self.assertEqual(business_calls(db)[-1].args[0], selected(rise, VERT))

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
        calls = business_calls(db)
        self.assertEqual([call.args[0] for call in calls], expected)
        self.assertEqual(len({call.args[3] for call in calls}), 2 * len(GROUPS))

    async def test_write_retry_reuses_full_triggering_snapshot_timestamp_and_key(self):
        db = accepting_db(OSError("connection lost during commit"))
        receiver = FieldDB200(db, protocol="opcua", poll_s=0.001)
        rise = poll(starts=[VERT, CORNER, FORK], dones=[CORNER], length=215)
        held = poll(starts=[VERT, CORNER, FORK], dones=[VERT], length=216)
        batch = selected(rise, VERT, CORNER, FORK)
        await self.receive(receiver, [poll(), rise, held])
        attempts = business_calls(db)
        self.assertEqual(len(attempts), 2)
        self.assertEqual(attempts[0], attempts[1])
        self.assertEqual(attempts[0].args[0], batch)
        self.assertEqual(receiver._saved_at, dict.fromkeys(batch, attempts[0].args[2]))

    async def test_vision_only_write_retry_does_not_advance_verticality_timestamp(self):
        db = accepting_db(None, OSError("commit status unknown"))
        receiver = FieldDB200(db, protocol="opcua", poll_s=0.001)
        verticality = poll(starts=[VERT])
        corner = poll(starts=[VERT, CORNER], dones=[VERT])
        await self.receive(receiver, [poll(), verticality, corner, corner])
        first, retrying, committed = business_calls(db)
        self.assertEqual(retrying, committed)
        self.assertEqual(committed.args[0], selected(corner, CORNER))
        for area in {VERT + "send", VERT + "rev"}:
            self.assertEqual(receiver._saved_at[area], first.args[2])

    async def test_two_vehicles_holding_boundary_flags_and_early_forks(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        header = dict(photo=True, serial=30000)
        end = dict(photo=True, end=True, serial=30000)
        second = dict(photo=True, serial=1)
        packets = [
            poll(), poll(starts=[FORK]), poll(), poll(starts=[FORK]),
            poll(**header), poll(**header), poll(starts=[CORNER], **header),
            poll(**end), poll(**end), poll(**end),
            poll(serial=30000), poll(starts=[FORK], serial=30000),
            poll(**second), poll(**second),
        ]
        await self.receive(receiver, packets)
        snapshots = [(call.kwargs["radar_control"], set(call.args[0]))
                     for call in db.save_db200_vehicle_poll.call_args_list]
        fork, corner = ({group + suffix for suffix in ("send", "rev")} for group in (FORK, CORNER))
        self.assertEqual(snapshots, [
            ((False, False, 0), set()), ((False, False, 0), fork), ((False, False, 0), fork),
            ((True, False, 30000), set()), ((True, False, 30000), corner),
            ((True, True, 30000), set()), ((False, False, 30000), set()),
            ((False, False, 30000), fork), ((True, False, 1), set()),
        ])

    async def test_late_serial_and_notification_uses_the_committed_signal_key(self):
        db = Mock()
        db._run_sql.return_value = []
        db.save_db200_vehicle_poll.side_effect = [{}, {RADAR_SEND: "persisted-radar-row"}]
        notices = []
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001,
                              on_signal=lambda *args: notices.append(args))
        first = poll(photo=True)
        await self.receive(receiver, [first] + [poll(photo=True, serial=99, length=8888)] * 8)
        attempts = db.save_db200_vehicle_poll.call_args_list
        self.assertEqual([c.kwargs["radar_control"] for c in attempts],
                         [(True, False, 0), (True, False, 99)])
        self.assertEqual(attempts[0].kwargs["radar_snapshot"], selected(first, RADAR))
        self.assertEqual(notices, [(RADAR_SEND, "persisted-radar-row", attempts[1].args[2])])

    async def test_existing_high_resumes_only_matching_serial_and_held_end_notifies_once(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        resume, end = [], []
        receiver.on_vehicle_resume = lambda serial, when: resume.append((serial, when))
        receiver.on_vehicle_end = lambda when: end.append((when, db.save_db200_vehicle_poll.call_count))
        await self.receive(receiver, [
            poll(photo=True, serial=31), poll(photo=True, serial=31),
            poll(photo=True, serial=31, end=True), poll(photo=True, serial=31, end=True),
        ])
        first, last = db.save_db200_vehicle_poll.call_args_list
        self.assertEqual(resume, [(31, first.args[2])])
        self.assertEqual(end, [(last.args[2], 2)])

    async def test_geometry_changes_never_replace_first_radar_and_late_fork_has_own_frame(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        vehicle = dict(photo=True, serial=18)
        start = poll(length=8000, **vehicle)
        scan = poll(starts=[RADAR], length=8000, **vehicle)
        reserved = poll(starts=[RADAR], length=8000, **vehicle)
        reserved[0][RADAR_SEND]["Bool11"] = True
        reserved[0][RADAR_SEND]["Int2"] = 7
        changed = poll(starts=[RADAR], length=8100, **vehicle)
        corrected = poll(starts=[RADAR], length=8100, **vehicle)
        corrected[0][RADAR_SEND]["坐标Z3"] = -123
        end = poll(starts=[RADAR], end=True, length=0, **vehicle)
        fork = poll(starts=[FORK], length=8200, **vehicle)
        fork[0][FORK + "send"]["拍照结果坐标X"] = 135.5
        await self.receive(receiver, [start, scan, reserved, changed, changed, corrected, fork, fork, end, end])
        calls = db.save_db200_vehicle_poll.call_args_list
        self.assertEqual([call.args[0] for call in calls], [{}, selected(fork, FORK), {}])
        self.assertEqual([call.kwargs["radar_snapshot"] for call in calls],
                         [selected(start, RADAR), {}, {}])

    async def test_photo_frame_is_passed_before_serial_arrives_even_if_rev_missing(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        baseline = poll(photo=False, serial=23, length=9000)
        final = poll(photo=False, serial=23, length=9150)
        end = poll(photo=False, end=True, serial=23)
        first = poll(photo=True, length=7500, missing=[RADAR + "rev"])
        await self.receive(receiver, [first, poll(photo=False), baseline,
                                      baseline, baseline, final, final, end, end])
        calls = db.save_db200_vehicle_poll.call_args_list
        self.assertEqual([call.kwargs["radar_control"] for call in calls], [
            (True, False, 0), (False, False, 0), (False, False, 23),
            (False, True, 23),
        ])
        self.assertEqual([c.kwargs["radar_snapshot"] for c in calls],
                         [selected(first, RADAR), {}, {}, {}])

    async def test_reconnected_high_vehicle_resubmits_boundary_for_durable_vehicle_lookup(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        baseline = poll(photo=True, serial=19, length=8200)
        lost = poll(missing=[RADAR_SEND])
        fork = poll(starts=[FORK], missing=[RADAR_SEND])
        await self.receive(receiver, [baseline, lost, fork], [baseline, baseline])
        calls = db.save_db200_vehicle_poll.call_args_list
        self.assertEqual([c.kwargs["radar_control"] for c in calls],
                         [(True, False, 19), None, (True, False, 19)])
        self.assertEqual(calls[1].args[0], selected(fork, FORK))
        self.assertEqual(calls[1].kwargs["radar_snapshot"], {})
        self.assertEqual(calls[0].kwargs, calls[2].kwargs)
        self.assertEqual([c.kwargs["resync"] for c in calls], [True, False, True])

    async def test_serial_change_only_resynchronizes_after_missing_control_or_a_disconnect(self):
        db = accepting_db()
        receiver = FieldDB200(db, protocol="s7", poll_s=0.001)
        cases = [poll(photo=True, serial=1), poll(photo=True, serial=2),
                 poll(missing=[RADAR_SEND]), poll(photo=True, serial=3), poll(photo=True, serial=3)]
        await self.receive(receiver, cases, [poll(photo=True, serial=4)])
        calls = db.save_db200_vehicle_poll.call_args_list
        self.assertEqual([(c.kwargs["radar_control"][2], c.kwargs["resync"]) for c in calls],
                         [(1, True), (2, False), (3, True), (4, True)])
