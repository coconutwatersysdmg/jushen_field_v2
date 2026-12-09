# -*- coding: utf-8 -*-
"""海康本机角点与 DB200 现场拍照结果坐标的逐角点留底。

绑定关系完全沿用已确定的照片登记链，不按时间猜、不取“最新一条”：
  - sample_key / run_id / corner_no / photo_id / photo_path / match_time
        ← hik_photo 中由同一次 PLC 角点信号登记的那一行
  - 现场 site_* ← hik_photo.site_result_x/y/z，即 DB200 拍照结果坐标 XYZ
  - 本机 our_*  ← hik_photo.result_x/y/z，即 YOLO + 世界坐标换算结果

整车登记时先写现场结果，算法稍后返回时补本机结果；同一个 sample_key
只有一条记录，一方缺失留 NULL，偏差由界面现算，与梅卡/雷达比对表一致。
"""
from __future__ import annotations

import ntpath
from datetime import datetime
from math import isfinite
from typing import Any

PHOTO_TABLE = "hik_photo"
COMPARE_TABLE = "hik_db200_compare"


def _num(value: Any) -> float | None:
    try:
        result = float(value)
        return result if isfinite(result) else None
    except (TypeError, ValueError, OverflowError):
        return None


def _fmt(value: Any) -> str | None:
    """按 MySQL DATETIME(3) 的精度保存采样时间。"""
    if value is None:
        return None
    try:
        moment = value if isinstance(value, datetime) else datetime.fromisoformat(str(value))
    except (ValueError, TypeError):
        return None
    return moment.replace(tzinfo=None).isoformat(sep=" ", timespec="milliseconds")


def _photo_path(path: Any) -> str:
    return ntpath.normcase(ntpath.abspath(str(path))) if path and str(path).strip() else ""


def _error(message: str) -> dict:
    return dict(inserted=0, updated=0, skipped=0, complete=False, error=message)


def _values(sample_key: str, *, run_id=None, corner_no=None, photo_id=None,
            photo_path="", match_time=None, our_xyz=None, site_xyz=None) -> dict:
    values = dict(
        sample_key=sample_key,
        run_id=int(run_id) if run_id is not None else None,
        corner_no=int(corner_no) if corner_no is not None else None,
        photo_id=int(photo_id) if photo_id is not None else None,
        photo_path=str(photo_path) if photo_path else None,
        match_time=_fmt(match_time),
    )
    for prefix, xyz in (("our", our_xyz), ("site", site_xyz)):
        coords = list(xyz) if xyz is not None else []
        point = [_num(value) for value in coords[:3]] + [None] * 3
        if prefix == "site" and all(value == 0.0 for value in point[:3]):
            point = [None, None, None]
        values.update({f"{prefix}_{axis}": point[index] for index, axis in enumerate("xyz")})
    return values


def _identity_conflict(row: dict, values: dict) -> str:
    """同一信号只能指向同一车次/角点/照片；身份不一致时宁可不写。"""
    if values.get("run_id") is not None and row.get("run_id") not in (None, values["run_id"]):
        return "该信号已关联其他车次"
    if values.get("corner_no") is not None and row.get("corner_no") not in (None, values["corner_no"]):
        return "该信号已关联其他角点"
    if values.get("photo_id") is not None and row.get("photo_id") not in (None, values["photo_id"]):
        return "该信号已关联其他照片"
    if values.get("photo_path") and row.get("photo_path"):
        if _photo_path(row["photo_path"]) != _photo_path(values["photo_path"]):
            return "该照片已关联其他信号"
    return ""


def bind(db, *, sample_key: str, run_id=None, corner_no=None, photo_id=None,
         photo_path="", match_time=None, our_xyz=None, site_xyz=None) -> dict:
    """按已确认的角点信号写入/补齐对比行；只接受显式给定的身份字段。"""
    key = str(sample_key or "").strip()
    if not key:
        return _error("缺少 sample_key，不写海康角点对比")
    values = _values(key, run_id=run_id, corner_no=corner_no, photo_id=photo_id,
                     photo_path=photo_path, match_time=match_time,
                     our_xyz=our_xyz, site_xyz=site_xyz)
    try:
        rows = db.fetch(COMPARE_TABLE, where="sample_key=%s", params=(key,), limit=2)
        if len(rows) > 1:
            return _error("海康角点对比表中该信号存在多行，无法确认配对")
        if not rows:
            db.insert(COMPARE_TABLE, values)
            complete = all(values.get(f"{prefix}_{axis}") is not None
                           for prefix in ("our", "site") for axis in "xyz")
            return dict(inserted=1, updated=0, skipped=0, complete=complete, sample_key=key)

        row = rows[0]
        conflict = _identity_conflict(row, values)
        if conflict:
            return _error(conflict)
        missing = {field: value for field, value in values.items()
                   if field != "sample_key" and value is not None and row.get(field) is None}
        if missing:
            db.update(COMPARE_TABLE, "compare_id", row["compare_id"], missing)
            row = dict(row, **missing)
        complete = all(row.get(f"{prefix}_{axis}") is not None
                       for prefix in ("our", "site") for axis in "xyz")
        return dict(inserted=0, updated=int(bool(missing)), skipped=int(not missing),
                    complete=complete, sample_key=key)
    except Exception as exc:
        return _error(f"海康角点对比写入失败：{type(exc).__name__}: {exc}")


def bind_result(db, *, photo_id: int, our_xyz=None) -> dict:
    """算法结果落库后，按 photo_id 反查同一条照片/信号登记并补本机坐标。"""
    try:
        rows = db.fetch(PHOTO_TABLE, where="photo_id=%s", params=(int(photo_id),), limit=2)
        if len(rows) != 1:
            return _error("找不到对应的海康照片记录")
        photo = rows[0]
        key = photo.get("sample_key")
        if not key:
            return _error("该照片尚未绑定 DB200 角点信号，不写对比")
        return bind(db, sample_key=key, run_id=photo.get("run_id"),
                    corner_no=photo.get("corner_no"), photo_id=photo.get("photo_id"),
                    photo_path=photo.get("photo_path"), match_time=photo.get("captured_at"),
                    our_xyz=our_xyz,
                    site_xyz=[photo.get(f"site_result_{axis}") for axis in "xyz"])
    except Exception as exc:
        return _error(f"海康角点结果补齐失败：{type(exc).__name__}: {exc}")


__all__ = ["bind", "bind_result", "PHOTO_TABLE", "COMPARE_TABLE"]
