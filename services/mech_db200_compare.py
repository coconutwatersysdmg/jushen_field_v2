# -*- coding: utf-8 -*-
"""梅卡本机插取点与 DB200 现场插取点的比对（先到先存、后到补更新）。

两路各自独立落库到 mech_db200_compare，互不等待：
  - 本机侧：照片算完 → upsert_our()，按 60 秒分组取最后一张，
            match_time = 照片工控机时间 + 偏移，补 our_x/y/z
  - DB 侧：采集写库后 → upsert_db200()，match_time = received_at，
            补 site_x/y/z（取"拍照结果坐标"，现场确认即插取点）

任一方到达时，都在 match_time ± 窗口内找"自己这半边还空着"的记录：
  找到 → UPDATE 补上（对方先到，这是后到方）
  没找到且窗口里也没有记录 → INSERT 一条半条（自己先到）
  窗口里有记录但半边都填了 → 跳过（已比对过，重复触发不写重）

match_time 是统一到本机时钟的时间轴：工控机钟 + 偏移 = 本机钟，
DB 的 received_at 本来就是本机钟（采集程序跑在本机），所以两路可比。
偏移默认 420 秒（现场看表约 7 分钟，实际在 6~8 分钟之间浮动），
窗口默认 90 秒（覆盖 5.5~8.5 分钟）——容忍 6~8 分钟的浮动和少量上报延迟，
不要求偏差正好等于 420 秒，但也不会宽到把相邻托盘配混。
"""
from __future__ import annotations

import os
from datetime import datetime, timedelta
from math import isfinite
from typing import Any

from services.mech_photo_groups import group_photos, photo_time

DB200_TABLE = "plc_db200_fork_send"
COMPARE_TABLE = "mech_db200_compare"
OFFSET_S = float(os.getenv("JUSHEN_DB200_CLOCK_OFFSET_S", "420") or 420)
MATCH_WINDOW_S = float(os.getenv("JUSHEN_DB200_MATCH_WINDOW_S", "90") or 90)
GAP_S = float(os.getenv("JUSHEN_PHOTO_GROUP_GAP_S", "60") or 60)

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


def _window(db, match_time: datetime) -> list[dict]:
    """取 match_time ± 窗口内的比对记录。"""
    lo = (match_time - timedelta(seconds=MATCH_WINDOW_S)).strftime(_TIME_FMT)
    hi = (match_time + timedelta(seconds=MATCH_WINDOW_S)).strftime(_TIME_FMT)
    return db.fetch(COMPARE_TABLE, where="match_time BETWEEN %s AND %s", params=(lo, hi))


def _upsert_half(db, *, match_time: datetime, our: dict | None = None,
                 site: dict | None = None, verbose: bool = False) -> str:
    """把一路结果补进比对表。返回 inserted / updated / skipped / no-data。"""
    side = "our" if our is not None else "site"
    values = our if our is not None else site
    if not values or all(v is None for v in values.values()):
        return "no-data"

    nearby = _window(db, match_time)
    key_col = "our_x" if side == "our" else "site_x"
    empty = [row for row in nearby if row.get(key_col) is None]
    if empty:
        # 对方先到，找到空着的半条 → 补上（时间最近的一条）
        target = min(empty, key=lambda r: abs((_dt(r.get("match_time")) - match_time).total_seconds()))
        db.update(COMPARE_TABLE, "compare_id", target["compare_id"], values)
        if verbose:
            print(f"[比对] {side} 补入已有记录 #{target['compare_id']}")
        return "updated"
    if nearby:
        # 窗口内这一半都已填 → 已比对过，重复触发不写重
        return "skipped"

    # 窗口内没有记录 → 自己先到，新建半条
    payload = dict(match_time=match_time.strftime(_TIME_FMT))
    payload.update(values)
    db.insert(COMPARE_TABLE, payload)
    if verbose:
        print(f"[比对] {side} 先到，新建半条 @ {match_time.strftime('%H:%M:%S')}")
    return "inserted"


def upsert_our(db, *, run_id: int | None = None, verbose: bool = False) -> dict:
    """本机照片算完后调用：分组取最后一张，补本机插取点。"""
    stats = dict(groups=0, inserted=0, updated=0, skipped=0, no_data=0, error="")
    try:
        our_rows = fetch_our_results(db, run_id)
        items = [dict(r, photo_path=r.get("pick_photo_path"), captured_at=r.get("pick_captured_at"))
                 for r in our_rows]
        groups = group_photos(items, GAP_S)
        stats["groups"] = len(groups)
        for group in groups:
            last = group["last"] if isinstance(group["last"], dict) else {}
            xyz = [_num(last.get(f"pick_result_{axis}")) for axis in "xyz"]
            captured = group.get("captured_at") or photo_time(last)
            if captured is None:
                stats["skipped"] += 1
                continue
            match_time = captured + timedelta(seconds=OFFSET_S)
            our = dict(our_x=xyz[0], our_y=xyz[1], our_z=xyz[2],
                       photo_path=str(last.get("photo_path") or last.get("pick_photo_path") or ""),
                       pallet_id=last.get("pallet_id"), run_id=run_id)
            result = _upsert_half(db, match_time=match_time, our=our, verbose=verbose)
            stats[result] = stats.get(result, 0) + 1
    except Exception as exc:
        stats["error"] = f"本机侧比对失败：{type(exc).__name__}: {exc}"
    return stats


def upsert_db200(db, *, verbose: bool = False) -> dict:
    """DB200 写库成功后调用：补现场插取点。"""
    stats = dict(rows=0, inserted=0, updated=0, skipped=0, no_data=0, error="")
    rows, err = fetch_db200(db)
    if err:
        stats["error"] = err
        return stats
    stats["rows"] = len(rows)
    try:
        for row in rows:
            received = _dt(row.get("received_at"))
            if received is None:
                stats["skipped"] += 1
                continue
            pose = _site_pose(row)
            site = dict(site_x=pose[0], site_y=pose[1], site_z=pose[2])
            result = _upsert_half(db, match_time=received, site=site, verbose=verbose)
            stats[result] = stats.get(result, 0) + 1
    except Exception as exc:
        stats["error"] = f"DB200侧比对失败：{type(exc).__name__}: {exc}"
    return stats


def compare_and_store(db, *, run_id: int | None = None, verbose: bool = False) -> dict:
    """兼容旧入口：两路各跑一次 upsert（顺序无关）。"""
    a = upsert_db200(db, verbose=verbose)
    b = upsert_our(db, run_id=run_id, verbose=verbose)
    return dict(inserted=a["inserted"] + b["inserted"],
                updated=a["updated"] + b["updated"],
                skipped=a["skipped"] + b["skipped"],
                rows=a["rows"], groups=b["groups"],
                error=a["error"] or b["error"])
