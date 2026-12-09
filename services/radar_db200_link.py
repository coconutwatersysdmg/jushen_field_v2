# -*- coding: utf-8 -*-
"""雷达本机 ITL 扫描与 DB200 现场雷达数据的对应关系（只存对应关系，不存测量结果）。

配对规则（2026-12-09 改版，PLC 工程师确认）：
  PLC 给的数据保证是最新的——信号来的时候，下一个 ITL 一定是下一辆车。
  因此一条 plc_db200_radar_send 记录（一个上升沿信号，received_at 是本机钟）
  对应"该信号收到之前的最后一个 ITL 文件"。

  做法：把 received_at 减去实测时钟偏差（本机−雷达工控机=1500秒），
  得到雷达工控机时间轴上的信号时刻；在按文件名时间排序的扫描序列里，
  取 <= 该时刻的最后一个文件，配成一条。

  这条规则不需要"现场算法耗时"这个未知数：只要信号在文件落盘之后才发，
  前驱就是本次扫描。偏差的精度要求也降低到"误差小于相邻两车的间隔"。

实现要点：
  - 信号必须等文件到齐后才配对：DB 写入后延迟 SETTLE_S 秒再配（延后一轮），
    拷贝慢几秒也不会错配到上一车。
  - 一条 DB 信号只配一个文件、一个文件只被一个信号用（顺序锁定，配过就占用）。
  - 每次配对记 time_gap_s = 信号工控机时刻 − 文件时间，反映现场计算耗时；
    相邻两条残差跳变超过阈值就写 warning（不阻断，只提示人工核对）。
  - 偏差 JUSHEN_RADAR_CLOCK_OFFSET_S 默认 1500 秒（现场实测 15:46 vs 16:11）。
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
SETTLE_S = float(os.getenv("JUSHEN_RADAR_LINK_SETTLE_S", "10") or 10)
GAP_JUMP_WARN_S = float(os.getenv("JUSHEN_RADAR_GAP_JUMP_WARN_S", "60") or 60)
MAX_LAG_S = float(os.getenv("JUSHEN_RADAR_MAX_LAG_S", "600") or 600)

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


def file_scan_time(name_or_row) -> datetime | None:
    """按文件名取扫描时间（工控机钟）：radar_YYYYMMDD_HHMMSS_mmm / LaserData-... / 任意带时间戳名。"""
    name = name_or_row.get("source_file_name") if isinstance(name_or_row, dict) else name_or_row
    name = str(name or "")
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
    return None


def fetch_db200(db) -> tuple[list[dict], str]:
    """只读 plc_db200_radar_send；表不存在或无权限时返回空列表和原因。"""
    try:
        rows = db._run_sql(f"SELECT * FROM `{DB200_TABLE}` ORDER BY `received_at`", fetch=True)
        return list(rows or []), ""
    except Exception as exc:
        return [], f"读取 {DB200_TABLE} 失败：{type(exc).__name__}: {exc}"


def fetch_measures(db, run_id: int | None = None) -> list[dict]:
    where = "source_file_name IS NOT NULL"
    params: tuple = ()
    if run_id is not None:
        where += " AND run_id=%s"
        params = (run_id,)
    return db.fetch(MEASURE_TABLE, where=where, params=params, limit=2000)


def _timeline(db, run_id: int | None = None) -> list[tuple[datetime, dict]]:
    """本机扫描按文件名时间升序排列，供前驱查找。"""
    items = []
    for row in fetch_measures(db, run_id):
        stamp = file_scan_time(row)
        if stamp is not None:
            items.append((stamp, row))
    items.sort(key=lambda item: item[0])
    return items


def link_all(db, *, run_id: int | None = None, offset_s: float | None = None,
             settle_s: float | None = None, now: datetime | None = None,
             verbose: bool = False) -> dict:
    """PLC 驱动的前驱配对：每个 DB 信号配对信号前最后一个 ITL 文件。

    run_id 用于把本机测量限定到当前车次；DB 侧历史信号仍会逐个尝试，
    配不上的信号不建半条、也不硬配，等下一轮文件到齐再试。
    """
    offset = OFFSET_S if offset_s is None else float(offset_s)
    settle = SETTLE_S if settle_s is None else float(settle_s)
    now = now or datetime.now()
    stats = dict(signals=0, inserted=0, skipped=0, pending=0,
                 warnings=[], error="")

    rows, err = fetch_db200(db)
    if err:
        stats["error"] = err
        return stats
    stats["signals"] = len(rows)

    timeline = _timeline(db, run_id)
    linked = db.fetch(LINK_TABLE, limit=2000)
    used_samples = {str(r.get("sample_key")) for r in linked if r.get("sample_key")}
    used_measures = {r.get("measure_id") for r in linked if r.get("measure_id") is not None}

    new_gaps: list[tuple[datetime, float, str]] = []
    try:
        for row in rows:
            received = _dt(row.get("received_at"))
            key = str(row.get("sample_key") or "")
            if received is None or not key:
                stats["skipped"] += 1
                continue
            if key in used_samples:
                stats["skipped"] += 1
                continue
            # 信号刚到就先不配，等文件拷贝落地（延后一轮再回溯）
            if (now - received).total_seconds() < settle:
                stats["pending"] += 1
                continue
            signal_stamp = received - timedelta(seconds=offset)
            candidates = [(stamp, m) for stamp, m in timeline
                          if stamp <= signal_stamp
                          and m.get("measure_id") not in used_measures
                          and (signal_stamp - stamp).total_seconds() <= MAX_LAG_S]
            if not candidates:
                stats["pending"] += 1
                continue
            stamp, measure = max(candidates, key=lambda item: item[0])
            measure_id = measure.get("measure_id")
            gap = round((signal_stamp - stamp).total_seconds(), 3)
            values = dict(
                sample_key=key,
                db_received_at=_fmt(received),
                match_time=_fmt(received),
                measure_id=int(measure_id),
                scan_time=_fmt(stamp),
                time_gap_s=gap,
            )
            if measure.get("run_id") is not None:
                values["run_id"] = measure["run_id"]
            db.insert(LINK_TABLE, values)
            used_samples.add(key)
            used_measures.add(measure_id)
            new_gaps.append((received, gap, key))
            stats["inserted"] += 1
            if verbose:
                print(f"[雷达对应] 信号 {key[:8]} ← 扫描 {stamp:%H:%M:%S}，残差 {gap}s")

        # 残差跳变：相邻两次配对的现场耗时突然差很多，提示核对是否串车
        new_gaps.sort(key=lambda item: item[0])
        for prev, cur in zip(new_gaps, new_gaps[1:]):
            delta = abs(cur[1] - prev[1])
            if delta > GAP_JUMP_WARN_S:
                stats["warnings"].append(
                    f"雷达残差跳变 {round(delta)}s（{prev[2][:8]} {prev[1]}s → "
                    f"{cur[2][:8]} {cur[1]}s），请核对是否配错车")
    except Exception as exc:
        stats["error"] = f"雷达对应失败：{type(exc).__name__}: {exc}"
    return stats


def upsert_measure(db, **kwargs) -> dict:
    """兼容旧入口：结果落库后跑一遍配对。"""
    return link_all(db, **kwargs)


def upsert_db200(db, **kwargs) -> dict:
    """兼容旧入口：DB200 写库后跑一遍配对（内部按 SETTLE_S 延后）。"""
    return link_all(db, **kwargs)


__all__ = ["link_all", "upsert_measure", "upsert_db200", "file_scan_time",
           "fetch_db200", "fetch_measures", "OFFSET_S", "SETTLE_S",
           "GAP_JUMP_WARN_S", "MAX_LAG_S"]
