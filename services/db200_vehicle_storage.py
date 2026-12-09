"""Assign DB200 samples to a PLC vehicle within the caller's MySQL transaction."""

from __future__ import annotations

import json
from hashlib import sha256

from services.db200_layout import AREAS, TABLE_BY_AREA
from services.vehicle_serial import fill_vehicle_serial


RADAR = "雷达数据send"
FORK = "视觉引导叉取send"
RADAR_TABLE = TABLE_BY_AREA[RADAR]

STATE_DDL = """
CREATE TABLE IF NOT EXISTS plc_db200_vehicle_state (
    source_hash BINARY(32) NOT NULL PRIMARY KEY,
    active_run_id INT NULL, pending_run_id INT NULL, last_run_id INT NULL,
    active_serial SMALLINT NULL, last_serial SMALLINT NULL,
    photo_high BOOLEAN NOT NULL DEFAULT 0, end_high BOOLEAN NOT NULL DEFAULT 0
) ENGINE=InnoDB COMMENT='每个PLC来源的在途车、待开始车及最近结束车'
"""
RECEIPT_DDL = """
CREATE TABLE IF NOT EXISTS plc_db200_vehicle_receipt (
    source_hash BINARY(32) NOT NULL, poll_key CHAR(36) CHARACTER SET ascii NOT NULL,
    signals_json TEXT NOT NULL, PRIMARY KEY(source_hash,poll_key)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COMMENT='采集事务重试时复用已提交结果'
"""


def _new_vehicle(cur, endpoint, when):
    cur.execute(
        "INSERT INTO vehicle_run (plc_endpoint,status,start_time) VALUES (%s,%s,%s)",
        (endpoint, "待流水号", when),
    )
    return int(cur.lastrowid)


def _close_vehicle(cur, state, when):
    run = state["active_run_id"]
    if run is None:
        return
    cur.execute("UPDATE vehicle_run SET status='已完成',end_time=%s WHERE run_id=%s", (when, run))
    state.update(
        last_run_id=run,
        last_serial=state["active_serial"],
        active_run_id=None,
        active_serial=None,
    )


def _open_vehicle(cur, state, endpoint, when, snapshot):
    if RADAR not in snapshot:
        raise ValueError("151.0 首次采样缺少完整雷达发送区")
    run = state["pending_run_id"] or _new_vehicle(cur, endpoint, when)
    cur.execute("UPDATE vehicle_run SET start_time=%s WHERE run_id=%s", (when, run))
    for area, params in snapshot.items():
        _store_area(cur, area, params, run, None, None)
    state.update(active_run_id=run, pending_run_id=None)


def _number_vehicle(cur, state, serial):
    run = state["active_run_id"]
    cur.execute("UPDATE vehicle_run SET vehicle_serial=%s,status='进行中' WHERE run_id=%s", (serial, run))
    fill_vehicle_serial(cur, run, serial)
    for table in TABLE_BY_AREA.values():
        cur.execute(
            f"UPDATE `{table}` SET vehicle_serial=%s WHERE vehicle_cycle_id=%s AND vehicle_serial IS NULL",
            (serial, run),
        )
    state["active_serial"] = serial
    cur.execute(f"SELECT sample_key FROM `{RADAR_TABLE}` WHERE vehicle_cycle_id=%s", (run,))
    radar = cur.fetchone()
    # Old versions could open a cycle without archiving its scan frame.
    return radar["sample_key"] if radar else None


def _observe_vehicle(cur, state, control, endpoint, when, snapshot, resync):
    photo, ended, serial = control
    valid = 1 <= serial <= 30000
    ending = ended and not state["end_high"]
    if ending:
        _close_vehicle(cur, state, when)
    # A changed, valid serial with photo complete also identifies a new vehicle
    # after reconnecting across a missed end pulse.
    if (
        resync
        and photo
        and not ended
        and valid
        and state["active_serial"] is not None
        and serial != state["active_serial"]
    ):
        _close_vehicle(cur, state, when)
    fresh_serial = valid and serial != state["last_serial"]
    if photo and not ended and state["active_run_id"] is None and (fresh_serial or not state["photo_high"]):
        _open_vehicle(cur, state, endpoint, when, snapshot)
    notify = None
    if (
        state["active_run_id"] is not None
        and state["active_serial"] is None
        and fresh_serial
        and not ending
    ):
        notify = _number_vehicle(cur, state, serial)
    state.update(photo_high=photo, end_high=ended)
    return notify


def _store_area(cur, area, params, run, serial, pallet_seq):
    table = TABLE_BY_AREA[area]
    cols = [
        "sample_key",
        "endpoint",
        "received_at",
        *(field.name for field in AREAS[area]),
        "vehicle_cycle_id",
        "vehicle_serial",
    ]
    vals = [*params, run, serial]
    if area == RADAR:
        cols.append("radar_data_at")
        vals.append(params[2])
    if area.startswith("视觉引导叉取"):
        cols.append("pallet_seq")
        vals.append(pallet_seq)
    names = ",".join(f"`{name}`" for name in cols)
    marks = ",".join(["%s"] * len(cols))
    cur.execute(f"INSERT INTO `{table}` ({names}) VALUES ({marks})", vals)


def save_poll(cur, rows, endpoint, when, key, control, radar_snapshot, resync):
    source = sha256(endpoint.encode("utf-8")).digest()
    cur.execute(
        "INSERT INTO plc_db200_vehicle_state (source_hash) VALUES (%s) "
        "ON DUPLICATE KEY UPDATE source_hash=source_hash",
        (source,),
    )
    cur.execute("SELECT * FROM plc_db200_vehicle_state WHERE source_hash=%s FOR UPDATE", (source,))
    state = cur.fetchone()
    cur.execute(
        "SELECT signals_json FROM plc_db200_vehicle_receipt WHERE source_hash=%s AND poll_key=%s",
        (source, key),
    )
    prior = cur.fetchone()
    if prior:
        return json.loads(prior["signals_json"])

    signals = {}
    if control is not None:
        radar_key = _observe_vehicle(cur, state, control, endpoint, when, radar_snapshot, resync)
        if radar_key:
            signals[RADAR] = radar_key
    run = state["active_run_id"] if control is not None else None
    serial = state["active_serial"] if run is not None else None
    fork_run, seq = run, None
    if FORK in rows and control is not None:
        if fork_run is None:
            if state["pending_run_id"] is None:
                state["pending_run_id"] = _new_vehicle(cur, endpoint, when)
            fork_run = state["pending_run_id"]
        cur.execute(
            "SELECT COALESCE(MAX(pallet_seq),0)+1 AS seq FROM plc_db200_fork_send WHERE vehicle_cycle_id=%s",
            (fork_run,),
        )
        seq = int(cur.fetchone()["seq"])
    for area, params in rows.items():
        target = fork_run if area.startswith("视觉引导叉取") else run
        _store_area(cur, area, params, target, serial, seq)
        signals[area] = key

    cur.execute(
        "UPDATE plc_db200_vehicle_state SET active_run_id=%s,pending_run_id=%s,last_run_id=%s,"
        "active_serial=%s,last_serial=%s,photo_high=%s,end_high=%s WHERE source_hash=%s",
        (
            state["active_run_id"],
            state["pending_run_id"],
            state["last_run_id"],
            state["active_serial"],
            state["last_serial"],
            state["photo_high"],
            state["end_high"],
            source,
        ),
    )
    cur.execute(
        "INSERT INTO plc_db200_vehicle_receipt (source_hash,poll_key,signals_json) VALUES (%s,%s,%s)",
        (source, key, json.dumps(signals, ensure_ascii=False)),
    )
    return signals
