# -*- coding: utf-8 -*-
"""梅卡本机插取点与 DB200 现场插取点的对应关系（只存对应关系与坐标）。

2026-12-09 改版：和雷达一样改成 **PLC 信号驱动 + 当场绑定**。
  - 叉取区（视觉引导叉取send）上升沿写库成功后，这条信号的 sample_key 就被记住；
  - 信号到来才去梅卡工控机拉最新一组照片（rgb/depth/flange_pose/property 同时间戳）；
  - 照片登记成一个托盘的插孔（pick）记录，本机算法算出插取点；
  - 算完立刻把这条信号的现场「拍照结果坐标XYZ」和本机结果写进
    mech_db200_compare，不靠 420 秒偏差、前驱匹配或时间窗口猜谁对谁。
  - 同一行附带拍照位对比：本机 pick_capture_XYZ（flange_pose 换算的拍照位姿）
    对 DB200「拍照位坐标XYZ」（PLC 下发的拍照位）；偏差界面现算。

字段 17 个（插取点 6 + 拍照位 6 + 主键/车次/托盘/照片/时间 5）；
match_time 就是这条信号的 received_at，兼作去重键。
"""
from __future__ import annotations

from datetime import datetime
from math import isfinite
from typing import Any

DB200_TABLE = "plc_db200_fork_send"
COMPARE_TABLE = "mech_db200_compare"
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
    except (ValueError, TypeError):
        return None


def _fmt(value: Any) -> str | None:
    """DB200 的 received_at 是 DATETIME(3)，统一成毫秒格式，便于去重比对。"""
    moment = _dt(value)
    if not moment:
        return None
    return moment.strftime('%Y-%m-%d %H:%M:%S.') + f'{moment.microsecond // 1000:03d}'


def fetch_signal(db, sample_key: str) -> dict | None:
    """按 sample_key 取这条叉取信号（含现场拍照结果坐标）。"""
    rows = db._run_sql(
        f"SELECT * FROM `{DB200_TABLE}` WHERE `sample_key`=%s LIMIT 1",
        (str(sample_key),), fetch=True)
    return rows[0] if rows else None


def site_pose(signal: dict | None) -> list[float | None]:
    """现场工程师确认：拍照结果坐标 XYZ 就是插取点，不是拍照位。"""
    signal = signal or {}
    return [_num(signal.get(f"拍照结果坐标{axis}")) for axis in "XYZ"]


def site_capture_pose(signal: dict | None) -> list[float | None]:
    """DB200 的拍照位坐标 XYZ（信号里 PLC 下发的拍照位）。"""
    signal = signal or {}
    return [_num(signal.get(f"拍照位坐标{axis}")) for axis in "XYZ"]


def bind(db, *, sample_key: str, received_at, run_id: int | None = None,
         pallet_id: int | None = None, photo_path: str = "",
         our_xyz=None, site_xyz=None,
         our_capture_xyz=None, site_capture_xyz=None) -> dict:
    """把一条信号和一次本机计算结果绑成一条完整记录。

    match_time 用信号的 received_at；同一 received_at 只写一次，重复触发跳过。
    任一侧坐标为空仍写半条，等下次结果落库再补，绝不拿别的信号硬配。
    """
    stamp = _fmt(received_at)
    if not stamp:
        return dict(inserted=0, skipped=0, error="信号缺少有效的 received_at")
    existing = db.fetch(COMPARE_TABLE, where="match_time=%s", params=(stamp,), limit=1)
    if existing:
        return dict(inserted=0, skipped=1)

    our = list(our_xyz or []) + [None] * 3
    site = list(site_xyz or []) + [None] * 3
    our_cap = list(our_capture_xyz or []) + [None] * 3
    site_cap = list(site_capture_xyz or []) + [None] * 3
    values = dict(
        run_id=int(run_id) if run_id is not None else None,
        pallet_id=int(pallet_id) if pallet_id is not None else None,
        photo_path=str(photo_path or ""),
        match_time=stamp,
        our_x=_num(our[0]), our_y=_num(our[1]), our_z=_num(our[2]),
        site_x=_num(site[0]), site_y=_num(site[1]), site_z=_num(site[2]),
        our_capture_x=_num(our_cap[0]), our_capture_y=_num(our_cap[1]),
        our_capture_z=_num(our_cap[2]),
        site_capture_x=_num(site_cap[0]), site_capture_y=_num(site_cap[1]),
        site_capture_z=_num(site_cap[2]),
    )
    db.insert(COMPARE_TABLE, values)
    return dict(inserted=1, skipped=0, sample_key=str(sample_key))


def bind_result(db, *, sample_key: str, pallet_id: int) -> dict:
    """从 DB200 信号和本机托盘记录取数并绑定，供 UI 在算法完成后调用。"""
    signal = fetch_signal(db, sample_key)
    if signal is None:
        return dict(inserted=0, skipped=0,
                    error=f"DB200 叉取表中找不到信号 {str(sample_key)[:8]}")
    rows = db.fetch("pallet_task", where="pallet_id=%s", params=(int(pallet_id),), limit=1)
    row = rows[0] if rows else {}
    photo = str(row.get("pick_photo_path") or "")
    our = [row.get(f"pick_result_{axis}") for axis in "XYZ"]
    if any(value is None for value in our):
        return dict(inserted=0, skipped=0, error="本机插取点尚未算出，暂不绑定")
    # 本机拍照位在照片登记时由 flange_pose 解析写入，不依赖算法结果，可能为空。
    our_capture = [row.get(f"pick_capture_{axis.lower()}") for axis in "XYZ"]
    return bind(db, sample_key=sample_key, received_at=signal.get("received_at"),
                run_id=row.get("run_id"), pallet_id=pallet_id, photo_path=photo,
                our_xyz=our, site_xyz=site_pose(signal),
                our_capture_xyz=our_capture, site_capture_xyz=site_capture_pose(signal))
