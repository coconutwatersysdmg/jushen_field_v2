# -*- coding: utf-8 -*-
"""梅卡本机计算结果与 DB200 现场记录的配对比对。

配对规则（现场两台机器时钟不同步，故不直接按绝对时间硬配）：
  1. time  模式：照片工控机时间 + 可配偏移 与 DB200 received_at 就近匹配，
               超出窗口视为匹配失败。偏移用 JUSHEN_DB200_CLOCK_OFFSET_S 配置，
               现场标定一次即可（本机时间 - 工控机时间，秒）。
  2. order 模式：窗口内找不到时按时间先后一一对应（丢图/丢记录会错位）。

比对表只存 10 个字段：run_id/pallet_id/photo_path + 本机插取点 our_x/y/z
+ 现场 DB200 插取点 site_x/y/z（取"拍照结果坐标"，现场已确认它就是插取点）。
配对时钟、偏差、备注等过程量不入库，偏差在界面按 our-site 现算。
不改现有业务表。DB200 表不存在时容错返回提示。
"""
from __future__ import annotations

import os
from datetime import datetime, timedelta
from math import dist, isfinite
from pathlib import Path
from typing import Any

from services.mech_photo_groups import group_photos, photo_time, stamp_of

DB200_TABLE = "plc_db200_fork_send"
OFFSET_S = float(os.getenv("JUSHEN_DB200_CLOCK_OFFSET_S", "0") or 0)
MATCH_WINDOW_S = float(os.getenv("JUSHEN_DB200_MATCH_WINDOW_S", "300") or 300)
GAP_S = float(os.getenv("JUSHEN_PHOTO_GROUP_GAP_S", "60") or 60)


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
    for fmt in ("%Y-%m-%d %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S"):
        try:
            return datetime.strptime(text, fmt)
        except ValueError:
            continue
    try:
        return datetime.fromisoformat(text).replace(tzinfo=None)
    except ValueError:
        return None


def fetch_db200(db) -> tuple[list[dict], str]:
    """读 plc_db200_fork_send；表不存在/无权限时返回空列表和原因。"""
    try:
        rows = db._run_sql(f"SELECT * FROM `{DB200_TABLE}` ORDER BY `received_at`", fetch=True)
        return list(rows or []), ""
    except Exception as exc:
        return [], f"读取 {DB200_TABLE} 失败：{type(exc).__name__}: {exc}"


def fetch_our_results(db, run_id: int | None = None) -> list[dict]:
    """取本机已算出插取点的托盘记录，按开始时间排序。"""
    where = "pick_result_x IS NOT NULL AND pick_result_y IS NOT NULL AND pick_result_z IS NOT NULL"
    params: tuple = ()
    if run_id is not None:
        where += " AND run_id=%s"
        params = (run_id,)
    return db.fetch("pallet_task", where=where, params=params, order="started_at", limit=200)


def _site_pose(row: dict) -> list[float | None]:
    """DB200 的插取点：现场已确认"拍照结果坐标"就是插取点坐标。"""
    return [_num(row.get(f"拍照结果坐标{axis}")) for axis in "XYZ"]


def pair_records(groups: list[dict], db200_rows: list[dict],
                 offset_s: float = OFFSET_S, window_s: float = MATCH_WINDOW_S) -> list[dict]:
    """把每组最后一张照片与 DB200 记录配对。不碰数据库，可离线自测。

    返回按 group_no 排序的配对列表，每项含 group/db/pair_mode/time_gap_s/note。
    """
    used_db: set[int] = set()
    pairs: list[dict] = []
    ordered_db = list(enumerate(db200_rows))

    for group in groups:
        captured = group.get("captured_at") or photo_time(group["last"])
        adjusted = captured + timedelta(seconds=offset_s) if captured else None
        best_index, best_gap = None, None
        if adjusted is not None:
            for index, row in ordered_db:
                if index in used_db:
                    continue
                received = _dt(row.get("received_at"))
                if received is None:
                    continue
                gap = abs((received - adjusted).total_seconds())
                if gap <= window_s and (best_gap is None or gap < best_gap):
                    best_index, best_gap = index, gap

        note = ""
        chosen_index = best_index
        if best_index is not None:
            used_db.add(best_index)
            mode, gap = "time", best_gap
        else:
            # 顺序兜底：取最早一条还没用过的 DB 记录
            mode, gap = "order", None
            for index, row in ordered_db:
                if index not in used_db:
                    used_db.add(index)
                    chosen_index = index
                    note = "时间窗口内无匹配，按顺序配对，需人工核对"
                    break
            if not note:
                note = "无可用 DB200 记录"
        pairs.append(dict(
            group=group, db=db200_rows[chosen_index] if chosen_index is not None else None,
            pair_mode=mode, time_gap_s=gap, note=note,
        ))
    return pairs


def _already_compared(db, photo_path: str | None) -> bool:
    """按照片路径去重：同一张照片只比对入库一次。"""
    if not photo_path:
        return False
    rows = db.fetch("mech_db200_compare", where="photo_path=%s", params=(photo_path,), limit=1)
    return bool(rows)


def compare_and_store(db, *, run_id: int | None = None, verbose: bool = False) -> dict:
    """主入口：分组 -> 配对 -> 算偏差 -> 入库。返回统计信息，不抛异常到界面。"""
    stats = dict(groups=0, compared=0, skipped=0, inserted=0, error="")
    db200_rows, err = fetch_db200(db)
    if err:
        stats["error"] = err
        return stats

    # 本机组：优先用 pallet_task 里已算出的结果；没有结果时按照片目录分组
    our_rows = fetch_our_results(db, run_id)
    if our_rows:
        items = [dict(r, photo_path=r.get("pick_photo_path"), captured_at=r.get("pick_captured_at")) for r in our_rows]
    else:
        from config import CAMERA_MECH_DIR
        folder = CAMERA_MECH_DIR
        items = []
        if folder.is_dir():
            for path in sorted(folder.rglob("rgb_image_*.jpg")):
                items.append(dict(photo_path=str(path), timestamp=stamp_of(path)))

    groups = group_photos(items, GAP_S)
    stats["groups"] = len(groups)
    if not groups:
        return stats

    pairs = pair_records(groups, db200_rows, offset_s=OFFSET_S, window_s=MATCH_WINDOW_S)
    for pair in pairs:
        group, site_row = pair["group"], pair["db"]
        last = group["last"]
        photo_path = str(last.get("photo_path") or getattr(last, "name", "") or "")
        if site_row is None:
            stats["skipped"] += 1
            continue
        if _already_compared(db, photo_path):
            stats["skipped"] += 1
            continue

        our = last if isinstance(last, dict) else {}
        our_xyz = [_num(our.get(f"pick_result_{axis}")) for axis in "xyz"]
        site = _site_pose(site_row)

        diff_norm = None
        if all(v is not None for v in our_xyz) and all(v is not None for v in site):
            diff_norm = round(dist(our_xyz, site), 3)

        values = dict(
            run_id=run_id, pallet_id=our.get("pallet_id"), photo_path=photo_path,
            our_x=our_xyz[0], our_y=our_xyz[1], our_z=our_xyz[2],
            site_x=site[0], site_y=site[1], site_z=site[2],
        )
        try:
            db.insert("mech_db200_compare", values)
            stats["inserted"] += 1
            if verbose:
                print(f"[比对] 组{group['group_no']:2d} {Path(photo_path).name} 偏差={diff_norm}")
        except Exception as exc:
            stats["skipped"] += 1
            stats["error"] = f"写入比对表失败：{type(exc).__name__}: {exc}"
    stats["compared"] = stats["inserted"]
    return stats
