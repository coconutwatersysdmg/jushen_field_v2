"""DB200 sample validation and opt-in round trips in a disposable local MySQL schema."""
import os
import unittest
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from threading import Barrier
from unittest.mock import Mock, patch
from uuid import uuid4

from services.db200_layout import AREAS, POSE_FIELDS, RADAR_GEOMETRY_FIELDS, TABLE_BY_AREA
from storage import Database


ENDPOINT = "opc.tcp://127.0.0.1:4840"
RECEIVED = datetime(2026, 12, 8, 12, 11, 10, 987654)
RADAR = "雷达数据send"
FORK = "视觉引导叉取send"
FIRST_BY_FIELDS = {RADAR: RADAR_GEOMETRY_FIELDS, FORK: POSE_FIELDS}


def sample(area):
    examples = {
        "Bool": [False, True],
        "Real": [0.0, -12.375, float.fromhex("0x1.fffffep127")],
        "Int": [0, -32768, 32767],
        "DInt": [0, -2147483648, 2147483647],
    }
    return {field.name: examples[field.plc_type][i % len(examples[field.plc_type])]
            for i, field in enumerate(AREAS[area])}


class SampleValidationTests(unittest.TestCase):
    def setUp(self):
        self.db = Database.__new__(Database)
        self.db._run_sql = Mock(return_value=42)

    def save(self, area, values, **overrides):
        args = dict(endpoint=ENDPOINT, received_at=RECEIVED, sample_key=str(uuid4()))
        return self.db.save_db200_sample(area, values, **(args | overrides))

    def test_complete_samples_accept_false_zero_and_signed_limits(self):
        for area in AREAS:
            with self.subTest(area=area):
                self.assertEqual(self.save(area, sample(area)), 42)
        self.assertEqual(self.db._run_sql.call_count, 8)

    def test_missing_extra_unknown_and_invalid_metadata_never_execute_sql(self):
        area = next(iter(AREAS))
        values = sample(area)
        with self.assertRaises(ValueError):
            self.save("未知区", values)
        missing = dict(values)
        missing.pop(next(iter(values)))
        for bad in (missing, values | {"额外字段": 0}):
            with self.assertRaises(ValueError):
                self.save(area, bad)
        for bad in ({"endpoint": ""}, {"sample_key": "wrong"}, {"received_at": None}):
            with self.assertRaises(ValueError):
                self.save(area, values, **bad)
        self.db._run_sql.assert_not_called()

    def test_bad_values_are_rejected_before_insert(self):
        invalid = {
            "Bool": [0, 1, None],
            "Int": [True, 0.5, -32769, 32768],
            "DInt": [False, "0", -2147483649, 2147483648],
            "Real": [None, True, "1", float("nan"), float("inf"), 1e39],
        }
        for plc_type, cases in invalid.items():
            area, name = next((area, f.name) for area, fields in AREAS.items()
                              for f in fields if f.plc_type == plc_type)
            for bad in cases:
                with self.subTest(plc_type=plc_type, value=bad), self.assertRaises(ValueError):
                    self.save(area, sample(area) | {name: bad})
        self.db._run_sql.assert_not_called()

    def test_cycle_validates_all_areas_before_accessing_connection(self):
        first, second = list(AREAS)[:2]
        for bad in ({}, {first: sample(first), second: {}}, {"other": {}}):
            with self.subTest(areas=list(bad)), self.assertRaises(ValueError):
                self.db.save_db200_cycle(bad, ENDPOINT, RECEIVED, str(uuid4()))
        self.db._run_sql.assert_not_called()

    def test_result_comparison_accepts_only_known_send_fields(self):
        for rule in ({RADAR: ("缺失字段",)}, {"雷达数据rev": ("处理完毕标志",)}, {FORK: ()}):
            with self.subTest(rule=rule), self.assertRaises(ValueError):
                self.db.save_db200_cycle({RADAR: sample(RADAR)}, ENDPOINT, RECEIVED,
                                         str(uuid4()), first_by_fields=rule)


def create_test_schema(add_cleanup):
    import pymysql
    from config import MYSQL_HOST, MYSQL_PASSWORD, MYSQL_PORT, MYSQL_USER

    if MYSQL_HOST not in ("localhost", "127.0.0.1", "::1"):
        raise RuntimeError("仅在本机 MySQL 的独立测试库中运行")
    schema = "test_db200_" + uuid4().hex
    admin = pymysql.connect(host=MYSQL_HOST, port=MYSQL_PORT, user=MYSQL_USER,
                            password=MYSQL_PASSWORD, autocommit=True)
    add_cleanup(admin.close)
    with admin.cursor() as cursor:
        cursor.execute(f"CREATE DATABASE `{schema}` CHARACTER SET utf8mb4")

    def remove_test_schema():
        with admin.cursor() as cursor:
            cursor.execute(f"DROP DATABASE `{schema}`")

    add_cleanup(remove_test_schema)
    return schema


@unittest.skipUnless(os.getenv("DB200_TEST_MYSQL") == "1", "Opt-in local MySQL test")
class SampleMySQLTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.db = Database(database=create_test_schema(cls.addClassCleanup))
        cls.addClassCleanup(cls.db.close)

    def rows_for(self, area, key):
        return self.db.fetch(TABLE_BY_AREA[area], where="`sample_key`=%s", params=(key,))

    def test_first_result_per_source_and_group_survives_restart_and_stale_retries(self):
        endpoint = ENDPOINT + "/first-per-result"
        db = self.db
        radar_rev, fork_rev, corner = "雷达数据rev", "视觉引导叉取rev", "视觉角点send"
        regions = (FORK, fork_rev, corner, RADAR, radar_rev)
        baseline = {area: sample(area) for area in regions}
        # An old full-block archive wasn't necessarily triggered by either of these groups.
        legacy = {a: (v | {"开始处理标志": False} if a in FIRST_BY_FIELDS else v)
                  for a, v in baseline.items()}
        old = db.save_db200_cycle(legacy, endpoint, RECEIVED, str(uuid4()))
        self.assertEqual(set(old), set(regions))
        baseline = {a: (v | {"开始处理标志": True} if a in FIRST_BY_FIELDS else v)
                    for a, v in baseline.items()}

        def save(values, key=None, source=endpoint):
            return db.save_db200_cycle(values, source, RECEIVED, key or str(uuid4()),
                                       first_by_fields=FIRST_BY_FIELDS)

        first_key, skipped_key = str(uuid4()), str(uuid4())
        first_ids = save(baseline, first_key)
        self.assertEqual(set(first_ids), set(regions))
        db = Database(database=self.db.database)
        self.addCleanup(db.close)
        changed_compensation = baseline | {
            RADAR: baseline[RADAR] | {"人工补偿AxE1": 444, "Bool2": False},
            FORK: baseline[FORK] | {"Int0": 205},
            radar_rev: baseline[radar_rev] | {"处理完毕标志": True},
        }
        skipped_ids = save(changed_compensation, skipped_key)
        self.assertEqual(set(skipped_ids), {corner})
        for area in (RADAR, radar_rev, FORK, fork_rev):
            self.assertEqual(self.rows_for(area, skipped_key), [])

        different_fork = baseline | {FORK: baseline[FORK] | {"拍照位坐标X": 3.25}}
        self.assertEqual(set(save(different_fork)), {FORK, fork_rev, corner})
        changed_both = different_fork | {RADAR: baseline[RADAR] | {"长度": 1234}}
        self.assertEqual(set(save(changed_both)), {RADAR, radar_rev, corner})
        self.assertEqual(save(baseline, first_key), first_ids)
        self.assertEqual(save(changed_compensation, skipped_key), skipped_ids)
        self.assertEqual(set(save(changed_both)), {corner})  # The late retries did not rewind B.
        self.assertEqual(set(save(baseline)), set(regions))  # A → B → A
        self.assertEqual(set(save(baseline, source=endpoint + "/second")), set(regions))

    def test_two_connections_keep_one_result_for_the_same_source_and_group(self):
        other = Database(database=self.db.database)
        self.addCleanup(other.close)
        connections = (self.db, other)
        keys = (str(uuid4()), str(uuid4()))
        values = {a: sample(a) for a in (FORK, "视觉引导叉取rev")}
        values[FORK]["开始处理标志"] = True
        barrier = Barrier(2, timeout=5)

        def save(index):
            barrier.wait()
            return connections[index].save_db200_cycle(
                values, ENDPOINT + "/concurrent", RECEIVED, keys[index],
                first_by_fields=FIRST_BY_FIELDS)

        with ThreadPoolExecutor(max_workers=2) as workers:
            results = list(workers.map(save, range(2)))
        self.assertEqual(sorted(len(r) for r in results), [0, 2])
        for key, result in zip(keys, results):
            for area in values:
                rows = self.rows_for(area, key)
                self.assertEqual([r["id"] for r in rows], [result[area]] if area in result else [])

    def test_corner_photo_position_widens_once_and_preserves_old_rows(self):
        schema = create_test_schema(self.addCleanup)
        area = "视觉角点send"
        table = TABLE_BY_AREA[area]
        db = Database(database=schema)
        try:
            db._run_sql(f"ALTER TABLE `{table}` MODIFY COLUMN `拍照位` "
                        "BOOLEAN NOT NULL COMMENT 'DB200 Bool 102.0'")
            for number in (0, 1):
                db.save_db200_sample(area, sample(area) | {"拍照位": number},
                                     ENDPOINT, RECEIVED, str(uuid4()))
            old_rows = db.fetch(table, order="id ASC")
        finally:
            db.close()

        db = Database(database=schema)  # Normal startup over the legacy table.
        self.addCleanup(db.close)
        self.assertEqual(db.fetch(table, order="id ASC"), old_rows)
        column = db._run_sql(
            "SELECT COLUMN_TYPE, IS_NULLABLE, COLUMN_COMMENT FROM information_schema.COLUMNS "
            "WHERE TABLE_SCHEMA=DATABASE() AND TABLE_NAME=%s AND COLUMN_NAME=%s",
            (table, "拍照位"), fetch=True)[0]
        self.assertRegex(column["COLUMN_TYPE"], r"^smallint(?:\(\d+\))?$")
        self.assertEqual(column["IS_NULLABLE"], "NO")
        self.assertEqual(column["COLUMN_COMMENT"], "DB200 Int 102.0")
        for number in (-32768, 32767):
            db.save_db200_cycle({area: sample(area) | {"拍照位": number}},
                                ENDPOINT, RECEIVED, str(uuid4()))
        with patch.object(db, "_run_sql", wraps=db._run_sql) as queries:
            db._ensure_schema()
        self.assertFalse(any(call.args[0].lstrip().upper().startswith("ALTER TABLE")
                             for call in queries.call_args_list))
        rows = db.fetch(table, order="id ASC")
        self.assertEqual([r["拍照位"] for r in rows], [0, 1, -32768, 32767])
        self.assertEqual(rows[:2], old_rows)

    def test_partial_cycles_share_metadata_and_identical_values_keep_distinct_cycles(self):
        requested = list(AREAS)[::2]
        values = {area: sample(area) for area in reversed(requested)}
        keys = [str(uuid4()), str(uuid4())]
        for key in keys:
            ids = self.db.save_db200_cycle(values, ENDPOINT, RECEIVED, key)
            self.assertEqual(list(ids), requested)
            self.assertEqual(self.db.save_db200_cycle(values, ENDPOINT, RECEIVED, key), ids)
            for area in AREAS:
                rows = self.rows_for(area, key)
                if area in values:
                    self.assertEqual(len(rows), 1)
                    row = rows[0]
                    self.assertEqual(row["id"], ids[area])
                    self.assertEqual(row["endpoint"], ENDPOINT)
                    self.assertEqual(row["received_at"], RECEIVED.replace(microsecond=987000))
                    self.assertEqual({name: row[name] for name in values[area]}, values[area])
                else:
                    self.assertEqual(rows, [])
        for area in requested:
            rows = self.db.fetch(TABLE_BY_AREA[area], where="`sample_key` IN (%s,%s)",
                                 params=tuple(keys))
            self.assertEqual({row["sample_key"] for row in rows}, set(keys))

    def test_midcycle_sql_failure_rolls_back_then_same_key_can_retry(self):
        import pymysql
        first, second = list(AREAS)[:2]
        values = {area: sample(area) for area in (first, second)}
        key = str(uuid4())
        # Inject a server-side failure on the second INSERT after the first has executed.
        self.db._run_sql(
            f"CREATE TRIGGER fail_cycle BEFORE INSERT ON `{TABLE_BY_AREA[second]}` "
            "FOR EACH ROW SIGNAL SQLSTATE '45000' SET MYSQL_ERRNO=1048, MESSAGE_TEXT='fail cycle'")
        try:
            with self.assertRaisesRegex(pymysql.MySQLError, "fail cycle"):
                self.db.save_db200_cycle(values, ENDPOINT + "/rollback", RECEIVED, key,
                                         first_by_fields=FIRST_BY_FIELDS)
        finally:
            self.db._run_sql("DROP TRIGGER fail_cycle")
        self.assertTrue(self.db._conn.get_autocommit())
        for area in values:
            self.assertEqual(self.rows_for(area, key), [])
        self.db.save_db200_cycle(values, ENDPOINT + "/rollback", RECEIVED, key,
                                 first_by_fields=FIRST_BY_FIELDS)
        for area in values:
            self.assertEqual(len(self.rows_for(area, key)), 1)

    def test_lost_commit_response_retries_complete_cycle_without_duplicates(self):
        import pymysql
        values = {area: sample(area) for area in AREAS}
        key = str(uuid4())
        original = self.db._conn
        commit = original.commit

        def disconnect_after_commit():
            commit()
            original.close()
            raise pymysql.OperationalError(2013, "Simulated lost commit response")

        with patch.object(original, "commit", side_effect=disconnect_after_commit) as interrupted:
            ids = self.db.save_db200_cycle(values, ENDPOINT + "/lost-commit", RECEIVED, key,
                                           first_by_fields=FIRST_BY_FIELDS)
        interrupted.assert_called_once()
        self.assertIsNot(self.db._conn, original)
        for area in AREAS:
            self.assertEqual([row["id"] for row in self.rows_for(area, key)], [ids[area]])

    def test_every_pdf_column_round_trips_and_retries_keep_one_row(self):
        mysql_types = {"Bool": "tinyint", "Real": "double", "Int": "smallint", "DInt": "int"}
        # Exercise the same schema initialization on an existing database as at app restart.
        self.db._ensure_schema()
        for area, fields in AREAS.items():
            with self.subTest(area=area):
                table = TABLE_BY_AREA[area]
                schema_columns = self.db._run_sql(
                    "SELECT COLUMN_NAME, DATA_TYPE, COLUMN_COMMENT FROM information_schema.COLUMNS "
                    "WHERE TABLE_SCHEMA=DATABASE() AND TABLE_NAME=%s", (table,), fetch=True)
                by_name = {col["COLUMN_NAME"]: col for col in schema_columns}
                metadata = {"id", "sample_key", "endpoint", "received_at", "vehicle_serial", "vehicle_cycle_id"}
                if area.startswith("视觉引导叉取"):
                    metadata.add("pallet_seq")
                if area == RADAR:
                    metadata.add("radar_data_at")
                self.assertEqual(set(by_name), {f.name for f in fields} | metadata)
                for field in fields:
                    column = by_name[field.name]
                    self.assertEqual(column["DATA_TYPE"], mysql_types[field.plc_type])
                    self.assertEqual(column["COLUMN_COMMENT"], f"DB200 {field.plc_type} {field.offset}")
                values, key = sample(area), str(uuid4())
                first_id = self.db.save_db200_sample(area, values, ENDPOINT, RECEIVED, key)
                retry_id = self.db.save_db200_sample(area, values, ENDPOINT, RECEIVED, key)
                self.assertEqual(first_id, retry_id)
                rows = self.db.fetch(table, where="`sample_key`=%s", params=(key,))
                self.assertEqual(len(rows), 1)
                row = rows[0]
                self.assertEqual(row["endpoint"], ENDPOINT)
                self.assertEqual(row["received_at"], RECEIVED.replace(microsecond=987000))
                self.assertEqual(row["id"], first_id)
                for name, value in values.items():
                    self.assertEqual(row[name], value, f"{area}.{name}")


if __name__ == "__main__":
    unittest.main()
