# -*- coding: utf-8 -*-
"""雷达本机扫描与 DB200 现场雷达数据的对应关系（只存对应关系，不存测量结果）。

两路各自独立落库到 radar_db200_link，互不等待：
  - 本机侧：radar_measure 的 source_file_name 按命名规则取扫描时间，
            match_time = 文件名时间 + 偏差，补 measure_id / run_id / scan_time
  - DB 侧：plc_db200_radar_send 的 received_at 就是本机时间，
            match_time = received_at，补 sample_key / db_received_at

先到先存、后到按时间窗口补更新；窗口里自己这半边已填就跳过。
偏差来自现场实测（环境变量 JUSHEN_RADAR_CLOCK_OFFSET_S），默认 **1500 秒**
（2026-12-08 现场看表：雷达工控机 15:46、本机 16:11，即 本机 − 雷达工控机 = +25 分钟）。
窗口 JUSHEN_RADAR_MATCH_WINDOW_S 默认 30 秒，是围绕偏差的容差，不是偏差本身；
配不上就各建半条，不硬配。
"""
from __future__ import annotations

import os
import re
from datetime import datetime, timedelta
from typing import Any

DB200_TABLE = "plc_db200_radar_send"
MEASURE_TABLE = "radar_measure"
LINK_TABLE = "radar_db200_link"

OFFSET_S = float(os.getenv("JUSHEN_RADAR_CLOCK_OFFSET_S", "1500") or 1500)
MATCH_WINDOW_S = float(os.getenv("JUSHEN_RADAR_MATCH_WINDOW_S", "30") or 30)
SCAN_GROUP_GAP_S = float(os.getenv("JUSHEN_RADAR_SCAN_GROUP_GAP_S", "60") or 60)

_TIME_FMT = "%Y-%m-%d %H:%M:%S.%f"
_FILE_RE = re.compile(r"radar_(\d{8})_(\d{6})_(\d{3})", re.I)
_FILE_RE_SHORT = re.compile(r"(\d{8})_(\d{6})", re.I)
_FILE_RE_DASH = re.compile(r"\d{4}-\d{2}-\d{2}-\d{2}-\d{2}-\d{2}")


def _dt(value: Any) -> datetime | None:
    if isinstance(value, datetime):
        return value
    if value is None:
        return None
    text = str(value).strip()
    for fmt in (_TIME_FMT, "%Y-%m-%d %H:%M:%S"):
        try:
            return datetime.strptime(text, fmt)
        except ValueError:
            continue
    try:
        return datetime.fromisoformat(text).replace(tzinfo=None)
    except ValueError:
        return None


def _fmt(value: datetime) -> str:
    return value.strftime(_TIME_FMT)


def file_scan_time(row: dict) -> datetime | None:
    """优先按 radar_YYYYMMDD_HHMMSS_mmm 命名规则解析，回退到 scan_time 列。"""
    name = str(row.get("source_file_name") or "")
    match = _FILE_RE.search(name) or _FILE_RE_SHORT.search(name)
    if match:
        digits = "".join(match.groups())
        try:
            return datetime.strptime(digits[:14], "%Y%m%d%H%M%S")
        except ValueError:
            pass
    match = _FILE_RE_DASH.search(name)
    if match:
        try:
            return datetime.strptime(match.group(), "%Y-%m-%d-%H-%M-%S")
        except ValueError:
            pass
    return _dt(row.get("scan_time"))


def group_measures(rows: list[dict], gap_s: float | None = None) -> list[dict]:
    """按扫描时间分组：相邻 < 60 秒算同一车，>= 60 秒换车，每车取最后一条。"""
    gap = SCAN_GROUP_GAP_S if gap_s is None else float(gap_s)
    items = []
    for row in rows:
        stamp = file_scan_time(row)
        if stamp is not None:
            items.append((stamp, row))
    items.sort(key=lambda item: item[0])
    groups: list[list[tuple[datetime, dict]]] = []
    for item in items:
        if not groups or (item[0] - groups[-1][-1][0]).total_seconds() >= gap:
            groups.append([])
        groups[-1].append(item)
    return [{"scan_time": group[-1][0], "last": group[-1][1], "scans": group}
            for group in groups]


def fetch_db200(db) -> tuple[list[dict], str]:
    """只读 plc_db200_radar_send；表不存在或无权限时返回空列表和原因。"""
    try:
        rows = db._run_sql(f"SELECT * FROM `{DB200_TABLE}` ORDER BY `received_at`", fetch=True)
        return list(rows or []), ""
    except Exception as exc:
        return [], f"读取 {DB200_TABLE} 失败：{type(exc).__name__}: {exc}"


def fetch_measures(db, run_id: int | None = None) -> list[dict]:
    where = "source_file_name IS NOT NULL AND scan_time IS NOT NULL"
    params: tuple = ()
    if run_id is not None:
        where += " AND run_id=%s"
        params = (run_id,)
    return db.fetch(MEASURE_TABLE, where=where, params=params, limit=500)


def _window(db, match_time: datetime, window_s: float | None = None) -> list[dict]:
    window = MATCH_WINDOW_S if window_s is None else float(window_s)
    lo = _fmt(match_time - timedelta(seconds=window))
    hi = _fmt(match_time + timedelta(seconds=window))
    return db.fetch(LINK_TABLE, where="match_time BETWEEN %s AND %s", params=(lo, hi))


def _gap_s(row: dict, values: dict, offset_s: float) -> float | None:
    """DB 接收时间 −（文件名时间 + 偏差）的绝对值，扣掉偏差后的残差。"""
    scan = _dt(values.get("scan_time") if "scan_time" in values else row.get("scan_time"))
    received = _dt(values.get("db_received_at") if "db_received_at" in values
                   else row.get("db_received_at"))
    if scan is None or received is None:
        return None
    return round(abs((received - (scan + timedelta(seconds=offset_s))).total_seconds()), 3)


def _upsert_half(db, *, match_time: datetime, measure: dict | None = None,
                 db200: dict | None = None, offset_s: float | None = None,
                 window_s: float | None = None, verbose: bool = False) -> str:
    """把一路对应关系补进表。返回 inserted / updated / skipped / no-data。"""
    offset = OFFSET_S if offset_s is None else float(offset_s)
    side, values = ("our", measure) if measure is not None else ("db200", db200)
    if not values or all(v is None for v in values.values()):
        return "no-data"

    key_col = "measure_id" if side == "our" else "sample_key"
    nearby = _window(db, match_time, window_s)
    empty = [row for row in nearby if row.get(key_col) is None]
    if empty:
        target = min(empty,
                     key=lambda row: abs((_dt(row.get("match_time")) - match_time).total_seconds()))
        values = dict(values)
        gap = _gap_s(target, values, offset)
        if gap is not None:
            values["time_gap_s"] = gap
        db.update(LINK_TABLE, "link_id", target["link_id"], values)
        if verbose:
            print(f"[雷达对应] {side} 补入已有记录 #{target['link_id']}")
        return "updated"
    if nearby:
        return "skipped"

    payload = dict(match_time=_fmt(match_time))
    payload.update(values)
    gap = _gap_s({}, values, offset)
    if gap is not None:
        payload["time_gap_s"] = gap
    db.insert(LINK_TABLE, payload)
    if verbose:
        print(f"[雷达对应] {side} 先到，新建半条 @ {match_time.strftime('%H:%M:%S')}")
    return "inserted"


def upsert_measure(db, *, run_id: int | None = None, offset_s: float | None = None,
                   window_s: float | None = None, gap_s: float | None = None,
                   verbose: bool = False) -> dict:
    """雷达本机结果落库后调用：按文件时间分组取最后一条，补本机那半。"""
    offset = OFFSET_S if offset_s is None else float(offset_s)
    stats = dict(groups=0, inserted=0, updated=0, skipped=0, no_data=0, error="")
    try:
        groups = group_measures(fetch_measures(db, run_id), gap_s)
        stats["groups"] = len(groups)
        for group in groups:
            last = group["last"]
            measure_id = last.get("measure_id")
            if measure_id is None:
                stats["no_data"] += 1
                continue
            values = dict(measure_id=int(measure_id), scan_time=_fmt(group["scan_time"]))
            if last.get("run_id") is not None:
                values["run_id"] = last["run_id"]
            match_time = group["scan_time"] + timedelta(seconds=offset)
            result = _upsert_half(db, match_time=match_time, measure=values,
                                  offset_s=offset, window_s=window_s, verbose=verbose)
            stats[result] = stats.get(result, 0) + 1
    except Exception as exc:
        stats["error"] = f"雷达本机侧对应失败：{type(exc).__name__}: {exc}"
    return stats


def upsert_db200(db, *, offset_s: float | None = None, window_s: float | None = None,
                 verbose: bool = False) -> dict:
    """DB200 写库成功后调用：补现场那半。"""
    offset = OFFSET_S if offset_s is None else float(offset_s)
    stats = dict(rows=0, inserted=0, updated=0, skipped=0, no_data=0, error="")
    rows, err = fetch_db200(db)
    if err:
        stats["error"] = err
        return stats
    stats["rows"] = len(rows)
    try:
        for row in rows:
            received = _dt(row.get("received_at"))
            if received is None or not row.get("sample_key"):
                stats["skipped"] += 1
                continue
            values = dict(sample_key=str(row["sample_key"]), db_received_at=_fmt(received))
            result = _upsert_half(db, match_time=received, db200=values,
                                  offset_s=offset, window_s=window_s, verbose=verbose)
            stats[result] = stats.get(result, 0) + 1
    except Exception as exc:
        stats["error"] = f"DB200雷达侧对应失败：{type(exc).__name__}: {exc}"
    return stats


def link_all(db, *, run_id: int | None = None, offset_s: float | None = None,
             window_s: float | None = None, verbose: bool = False) -> dict:
    """手动重新对应：两路各跑一次，顺序无关。"""
    a = upsert_db200(db, offset_s=offset_s, window_s=window_s, verbose=verbose)
    b = upsert_measure(db, run_id=run_id, offset_s=offset_s, window_s=window_s, verbose=verbose)
    return dict(inserted=a["inserted"] + b["inserted"],
                updated=a["updated"] + b["updated"],
                skipped=a["skipped"] + b["skipped"],
                rows=a["rows"], groups=b["groups"],
                error=a["error"] or b["error"])
