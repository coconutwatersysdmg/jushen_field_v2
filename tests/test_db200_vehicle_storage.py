"""Integration checks for transactional PLC vehicle assignment in a disposable MySQL schema."""

import os
import unittest
from concurrent.futures import ThreadPoolExecutor
from datetime import timedelta
from threading import Barrier
from uuid import uuid4

from services.db200_layout import RADAR_GEOMETRY_FIELDS, TABLE_BY_AREA
from storage import Database
from test_db200_storage import FORK, RADAR, RECEIVED, create_test_schema, sample


@unittest.skipUnless(os.getenv("DB200_TEST_MYSQL") == "1", "Opt-in local MySQL test")
class VehicleStorageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.db = Database(database=create_test_schema(cls.addClassCleanup))
        cls.addClassCleanup(cls.db.close)

    def setUp(self):
        self.endpoint = "s7://test/" + str(uuid4())

    def save(self, control, *areas, key=None, seconds=0, db=None, length=0, resync=False):
        values = {a: sample(a) for a in areas if not a.startswith("雷达")}
        snapshot = {}
        if control is not None:
            raw = sample(RADAR)
            raw.update(dict.fromkeys(RADAR_GEOMETRY_FIELDS, 0))
            raw.update({"Int0": control[2], "Bool8": control[0], "Bool9": control[1], "长度": length})
            snapshot[RADAR] = raw
            if "雷达数据rev" in areas:
                snapshot["雷达数据rev"] = sample("雷达数据rev")
        return (db or self.db).save_db200_vehicle_poll(
            values,
            self.endpoint,
            RECEIVED + timedelta(seconds=seconds),
            key or str(uuid4()),
            radar_control=control,
            radar_snapshot=snapshot,
            resync=resync,
        )

    def rows(self, area):
        return self.db.fetch(TABLE_BY_AREA[area], where="endpoint=%s", params=(self.endpoint,), order="id")

    def test_preforks_late_fork_end_pulse_and_rollover(self):
        rev = FORK.removesuffix("send") + "rev"
        radar_rev = RADAR.removesuffix("send") + "rev"
        corner = "视觉角点send"
        for _ in range(2):
            self.save((False, False, 0), FORK, rev)
        waiting = self.rows(FORK)
        self.assertEqual([r["pallet_seq"] for r in waiting], [1, 2])
        self.assertTrue(all(r["vehicle_serial"] is None for r in waiting))
        self.assertEqual(waiting[0]["vehicle_cycle_id"], waiting[1]["vehicle_cycle_id"])

        signals = self.save((True, False, 30000), radar_rev, seconds=2)
        (radar,) = self.rows(RADAR)
        self.assertEqual(signals[RADAR], radar["sample_key"])
        self.assertEqual(radar["vehicle_cycle_id"], waiting[0]["vehicle_cycle_id"])
        self.assertEqual(radar["vehicle_serial"], 30000)
        self.assertEqual(radar["radar_data_at"], radar["received_at"])
        self.assertEqual(radar["长度"], 0)
        self.assertEqual([r["vehicle_serial"] for r in self.rows(rev)], [30000, 30000])
        self.assertEqual(self.save((True, False, 30000)), {})
        self.save((True, False, 30000), FORK, rev, corner)
        self.assertEqual([r["pallet_seq"] for r in self.rows(FORK)], [1, 2, 3])
        self.assertEqual(self.rows(corner)[0]["vehicle_serial"], 30000)

        self.assertEqual(self.save((True, False, 30000), radar_rev, seconds=5, length=7000), {})
        self.assertEqual(self.rows(RADAR), [radar])
        self.assertEqual(len(self.rows(radar_rev)), 1)

        self.save((True, True, 30000), FORK, rev, seconds=8)
        self.save((True, True, 30000), FORK, rev, seconds=9)
        self.save((True, False, 30000), seconds=15)
        self.assertEqual(len(self.rows(RADAR)), 1)
        self.assertEqual([r["pallet_seq"] for r in self.rows(FORK)], [1, 2, 3, 1, 2])
        self.save((True, False, 1), seconds=21)
        new = self.rows(RADAR)[-1]
        self.assertNotEqual(new["vehicle_cycle_id"], radar["vehicle_cycle_id"])
        self.assertEqual([r["vehicle_serial"] for r in self.rows(FORK)], [30000] * 3 + [1, 1])
        self.assertEqual(new["vehicle_serial"], 1)
        self.assertEqual(
            [
                r["status"]
                for r in self.db.fetch(
                    "vehicle_run", where="plc_endpoint=%s", params=(self.endpoint,), order="run_id"
                )
            ],
            ["已完成", "进行中"],
        )

    def test_first_radar_frame_survives_restart_and_later_field_changes(self):
        self.save((True, False, 77), length=1234)
        initial, = self.rows(RADAR)
        self.assertEqual(initial["radar_data_at"], initial["received_at"])
        again = Database(database=self.db.database)
        self.addCleanup(again.close)
        self.save((True, False, 77), "雷达数据rev", seconds=2, length=1234, db=again)
        self.assertEqual(self.rows("雷达数据rev"), [])
        self.save((True, False, 77), seconds=3, length=1234)
        self.assertEqual(self.rows(RADAR)[0]["radar_data_at"], initial["radar_data_at"])
        self.save((True, False, 77), seconds=4, length=1278)
        self.save((True, True, 77), seconds=5, length=1400)
        (final,) = self.rows(RADAR)
        self.assertEqual(final, initial)
        self.assertEqual(final["长度"], 1234)

    def test_missing_radar_control_stays_unassigned_restart_and_delayed_serial(self):
        scan_key = str(uuid4())
        self.save((True, False, 0), FORK, "视觉垂直度send", "雷达数据rev", length=1200, key=scan_key)
        self.save((True, False, 0), length=1300)
        initial, = self.rows(RADAR)
        self.assertEqual(initial["长度"], 1200)
        self.assertIsNone(initial["vehicle_serial"])
        self.save(None, FORK)
        again = Database(database=self.db.database)
        self.addCleanup(again.close)
        self.assertEqual(self.save((False, False, 73), db=again, length=1300), {RADAR: scan_key})
        first, unknown = self.rows(FORK)
        self.assertEqual(first["vehicle_serial"], 73)
        self.assertIsNone(unknown["vehicle_cycle_id"])
        self.assertIsNone(unknown["vehicle_serial"])
        self.assertEqual(self.rows("视觉垂直度send")[0]["vehicle_serial"], 73)
        self.assertEqual(self.save((False, False, 73), db=again, length=1300), {})
        self.save((False, False, 73), db=again, length=1500)
        self.assertEqual(self.rows(RADAR), [dict(initial, vehicle_serial=73)])
        radar_rev, = self.rows("雷达数据rev")
        self.assertEqual((radar_rev["vehicle_serial"], radar_rev["sample_key"]), (73, scan_key))

    def test_incomplete_or_inconsistent_first_scan_cannot_create_a_radar_record(self):
        raw = sample(RADAR) | {"Bool8": True, "Bool9": False, "Int0": 73}
        for snapshot in ({}, {RADAR: raw | {"Int0": 74}}):
            with self.subTest(snapshot=bool(snapshot)), self.assertRaises(ValueError):
                self.db.save_db200_vehicle_poll(
                    {}, self.endpoint, RECEIVED, str(uuid4()), radar_control=(True, False, 73),
                    radar_snapshot=snapshot)
        self.assertEqual(self.rows(RADAR), [])

    def test_two_connections_retry_one_poll_and_repeated_key_never_advances_state(self):
        second = Database(database=self.db.database)
        self.addCleanup(second.close)
        barrier = Barrier(2, timeout=5)
        key = str(uuid4())

        def begin(db):
            barrier.wait()
            return self.save((True, False, 298), FORK, key=key, db=db)

        with ThreadPoolExecutor(max_workers=2) as workers:
            left, right = workers.map(begin, (self.db, second))
        self.assertEqual(left, right)
        self.save((False, True, 298))
        self.save((True, False, 299))
        self.assertEqual(self.save((True, False, 298), FORK, key=key), left)
        self.assertEqual(len(self.rows(RADAR)), 2)
        self.assertEqual(len(self.rows(FORK)), 1)
        self.save((True, False, 299), FORK)
        self.assertEqual([r["vehicle_serial"] for r in self.rows(FORK)], [298, 299])

    def test_changed_serial_inside_window_does_not_end_car_until_reconnect_or_end(self):
        self.save((True, False, 101), FORK, length=7000)
        self.save((True, False, 102), FORK, length=8000)
        self.assertEqual([r["vehicle_serial"] for r in self.rows(FORK)], [101, 101])
        self.assertEqual(self.rows(RADAR)[0]["长度"], 7000)
        self.save((True, False, 102), FORK, length=8000, resync=True)
        self.assertEqual([r["vehicle_serial"] for r in self.rows(FORK)], [101, 101, 102])
        self.assertEqual([r["pallet_seq"] for r in self.rows(FORK)], [1, 2, 1])
