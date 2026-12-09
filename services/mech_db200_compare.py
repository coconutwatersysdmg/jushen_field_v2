# -*- coding: utf-8 -*-
"""梅卡本机插取点与 DB200 现场插取点的对应关系（只存对应关系与坐标，不存残差字段）。

配对规则（2026-12-09 改版，PLC 工程师确认）：
  PLC 给的数据保证是最新的——信号来的时候，下一张梅卡照片一定是下一个托盘。
  因此一条 plc_db200_fork_send 记录（一个上升沿信号，received_at 是本机钟）
  对应"该信号收到之前的最后一张照片所代表的托盘"。

  做法：把 received_at 减去实测时钟偏差（本机−梅卡工控机=420秒），
  得到梅卡工控机时间轴上的信号时刻；在本机已算出插取点的托盘序列里，
  取照片时间（只认 color 文件名 YYYYMMDD_HHMMSS_mmm）<= 该时刻的最后一个，配成一条。

  site_x/y/z 取 DB200 的"拍照结果坐标XYZ"——现场工程师确认这就是插取点，
  不是拍照位坐标；偏差在界面现算，不入库。

实现要点：
  - 信号必须等照片与本机结果到齐后才配：DB 写入后延迟 SETTLE_S 秒再配。
  - 一条 DB 信号只配一个托盘、一个托盘只被一个信号用（配过就占用）。
  - time_gap_s（信号工控机时刻 − 照片时间）只用于相邻跳变告警，不写库，
    保持比对表字段极简。
  - 偏差 JUSHEN_DB200_CLOCK_OFFSET_S 默认 420 秒（现场实测 15:15 vs 15:22）。
"""
from __future__ import annotations

import os
from datetime import datetime, timedelta
from math import isfinite
from typing import Any

from services.mech_photo_groups import photo_time

DB200_TABLE = "plc_db200_fork_send"
COMPARE_TABLE = "mech_db200_compare"
OFFSET_S = float(os.getenv("JUSHEN_DB200_CLOCK_OFFSET_S", "420") or 420)
SETTLE_S = float(os.getenv("JUSHEN_MECH_LINK_SETTLE_S", "10") or 10)
GAP_JUMP_WARN_S = float(os.getenv("JUSHEN_MECH_GAP_JUMP_WARN_S", "60") or 60)
MAX_LAG_S = float(os.getenv("JUSHEN_MECH_MAX_LAG_S", "600") or 600)

_TIME_FMT = "%Y-%m-%d %H:%M:%S.%f"


def _num(value: Any) -> float | None:
    try:
        result = float(value)
        return result if isfinite(result) else None
    except (TypeError, ValueError, OverflowError):
        return None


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


def fetch_db200(db) -> tuple[list[dict], str]:
    """读 plc_db200_fork_send；表不存在/无权限时返回空列表和原因。"""
    try:
        rows = db._run_sql(f"SELECT * FROM `{DB200_TABLE}` ORDER BY `received_at`", fetch=True)
        return list(rows or []), ""
    except Exception as exc:
        return [], f"读取 {DB200_TABLE} 失败：{type(exc).__name__}: {exc}"


def fetch_our_results(db, run_id: int | None = None) -> list[dict]:
    """取本机已算出插取点的托盘记录。"""
    where = "pick_result_x IS NOT NULL AND pick_result_y IS NOT NULL AND pick_result_z IS NOT NULL"
    params: tuple = ()
    if run_id is not None:
        where += " AND run_id=%s"
        params = (run_id,)
    return db.fetch("pallet_task", where=where, params=params, limit=500)


def _site_pose(row: dict) -> list[float | None]:
    """DB200 的插取点：现场已确认"拍照结果坐标"就是插取点坐标。"""
    return [_num(row.get(f"拍照结果坐标{axis}")) for axis in "XYZ"]


def _timeline(db, run_id: int | None = None) -> list[tuple[datetime, dict]]:
    """本机托盘按 color 照片文件名时间升序排列，供前驱查找。

    只认照片文件名里的时间戳，不依赖本机写入时间，也不受时钟偏差影响。
    一次拍照的 rgb/depth/flange_pose/property 共用时间戳，pick_photo_path
    指向 color 图，正好作为这一组的代表。
    """
    items = []
    for row in fetch_our_results(db, run_id):
        moment = photo_time(str(row.get("pick_photo_path") or ""))
        if moment is not None:
            items.append((moment, row))
    items.sort(key=lambda item: item[0])
    return items


def link_all(db, *, run_id: int | None = None, offset_s: float | None = None,
             settle_s: float | None = None, now: datetime | None = None,
             verbose: bool = False) -> dict:
    """PLC 驱动的前驱配对：每个 DB 信号配对信号前最后一张照片代表的托盘。

    run_id 用于把本机结果限定到当前车次；DB 侧历史信号仍会逐个尝试，
    配不上的信号不建半条、也不硬配，等下一轮照片与结果到齐再试。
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
    linked = db.fetch(COMPARE_TABLE, limit=2000)
    used_signals = {str(r.get("match_time")) for r in linked if r.get("match_time")}
    used_pallets = {r.get("pallet_id") for r in linked if r.get("pallet_id") is not None}

    new_gaps: list[tuple[datetime, float, str]] = []
    try:
        for row in rows:
            received = _dt(row.get("received_at"))
            if received is None:
                stats["skipped"] += 1
                continue
            signal_key = _fmt(received)
            if signal_key in used_signals:
                stats["skipped"] += 1
                continue
            if (now - received).total_seconds() < settle:
                stats["pending"] += 1
                continue
            signal_stamp = received - timedelta(seconds=offset)
            candidates = [(moment, our) for moment, our in timeline
                          if moment <= signal_stamp
                          and our.get("pallet_id") not in used_pallets
                          and (signal_stamp - moment).total_seconds() <= MAX_LAG_S]
            if not candidates:
                stats["pending"] += 1
                continue
            moment, our = max(candidates, key=lambda item: item[0])
            xyz = [_num(our.get(f"pick_result_{axis}")) for axis in "xyz"]
            site = _site_pose(row)
            gap = round((signal_stamp - moment).total_seconds(), 3)
            values = dict(
                match_time=signal_key,
                our_x=xyz[0], our_y=xyz[1], our_z=xyz[2],
                site_x=site[0], site_y=site[1], site_z=site[2],
                photo_path=str(our.get("pick_photo_path") or ""),
                pallet_id=our.get("pallet_id"),
                run_id=our.get("run_id") if our.get("run_id") is not None else run_id,
            )
            db.insert(COMPARE_TABLE, values)
            used_signals.add(signal_key)
            if our.get("pallet_id") is not None:
                used_pallets.add(our["pallet_id"])
            new_gaps.append((received, gap, signal_key))
            stats["inserted"] += 1
            if verbose:
                print(f"[比对] 信号 {signal_key[11:19]} ← 照片 {moment:%H:%M:%S}，残差 {gap}s")

        new_gaps.sort(key=lambda item: item[0])
        for prev, cur in zip(new_gaps, new_gaps[1:]):
            delta = abs(cur[1] - prev[1])
            if delta > GAP_JUMP_WARN_S:
                stats["warnings"].append(
                    f"梅卡残差跳变 {round(delta)}s（{prev[2][11:19]} {prev[1]}s → "
                    f"{cur[2][11:19]} {cur[1]}s），请核对是否配错托盘")
    except Exception as exc:
        stats["error"] = f"梅卡对应失败：{type(exc).__name__}: {exc}"
    return stats


def upsert_our(db, **kwargs) -> dict:
    """兼容旧入口：结果落库后跑一遍配对。"""
    return link_all(db, **kwargs)


def upsert_db200(db, **kwargs) -> dict:
    """兼容旧入口：DB200 写库后跑一遍配对（内部按 SETTLE_S 延后）。"""
    return link_all(db, **kwargs)


def compare_and_store(db, **kwargs) -> dict:
    """兼容旧入口。"""
    return link_all(db, **kwargs)


__all__ = ["link_all", "upsert_our", "upsert_db200", "compare_and_store",
           "fetch_db200", "fetch_our_results", "_site_pose", "photo_time",
           "OFFSET_S", "SETTLE_S", "GAP_JUMP_WARN_S", "MAX_LAG_S"]
