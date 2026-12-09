# -*- coding: utf-8 -*-
"""按已确认的叉取 sample_key 和照片完整路径保存现场及本机插取点。"""
from __future__ import annotations

import hashlib
import ntpath
from datetime import datetime
from math import isfinite
from typing import Any

from pymysql.err import IntegrityError
from services.vehicle_serial import SERIAL_FOR_RUN


DB200_TABLE = "plc_db200_fork_send"
COMPARE_TABLE = "mech_db200_compare"


def _num(value: Any) -> float | None:
    try:
        result = float(value)
        return result if isfinite(result) else None
    except (TypeError, ValueError, OverflowError):
        return None


def _fmt(value: Any) -> str | None:
    """按 MySQL DATETIME(3) 的精度比较历史采样时间。"""
    try:
        moment = value if isinstance(value, datetime) else datetime.fromisoformat(str(value))
    except (ValueError, TypeError):
        return None
    return moment.replace(tzinfo=None).isoformat(sep=" ", timespec="milliseconds")


def _photo_path(path) -> str:
    return ntpath.normcase(ntpath.abspath(str(path))) if path and str(path).strip() else ""


def _photo_hash(path: str) -> str:
    return hashlib.sha256(path.encode("utf-8")).hexdigest()


def fetch_signal(db, sample_key: str) -> dict | None:
    rows = db.fetch(DB200_TABLE, where="sample_key=%s", params=(str(sample_key),), limit=2)
    return rows[0] if len(rows) == 1 else None


def _photo_links(db, path: str) -> list[dict]:
    # Historical paths can use either separator. Compare the entire path after narrowing by basename.
    rows = db.fetch(COMPARE_TABLE, where=(
        "plc_photo_hash=%s OR (plc_photo_hash IS NULL AND "
        "LOWER(SUBSTRING_INDEX(REPLACE(photo_path, CHAR(92), '/'), '/', -1))=LOWER(%s))"
    ), params=(_photo_hash(path), ntpath.basename(path)))
    return [row for row in rows if _photo_path(row.get("photo_path")) == path]


def _legacy_signal(db, link: dict) -> dict | None:
    stamp = _fmt(link.get("match_time"))
    if not stamp:
        return None
    links = db.fetch(COMPARE_TABLE, where="match_time=%s", params=(stamp,), limit=2)
    if len(links) != 1 or links[0]["compare_id"] != link["compare_id"]:
        return None
    signals = db.fetch(DB200_TABLE, where="received_at=%s", params=(stamp,), limit=2)
    if len(signals) != 1 or not signals[0].get("sample_key"):
        return None
    owners = db.fetch(COMPARE_TABLE, where="plc_sample_key=%s",
                      params=(signals[0]["sample_key"],), limit=1)
    return None if owners else signals[0]


def lookup_photo_signal(db, *, photo_path: str, pallet_id: int | None = None) -> dict | None:
    """取选中照片的原始 DB200 叉取行；只有双向唯一的旧记录可按毫秒回溯。"""
    path = _photo_path(photo_path)
    if not path:
        return None
    links = _photo_links(db, path)
    if len(links) != 1:
        return None
    link = links[0]
    if pallet_id is not None and link.get("pallet_id") != int(pallet_id):
        return None
    if link.get("plc_sample_key"):
        return fetch_signal(db, link["plc_sample_key"])
    return _legacy_signal(db, link)


def site_pose(signal: dict | None) -> list[float | None]:
    return [_num((signal or {}).get(f"拍照结果坐标{axis}")) for axis in "XYZ"]


def site_capture_pose(signal: dict | None) -> list[float | None]:
    return [_num((signal or {}).get(f"拍照位坐标{axis}")) for axis in "XYZ"]


def _error(message: str) -> dict:
    return dict(inserted=0, updated=0, skipped=0, complete=False, error=message)


def _bind_once(db, path: str, values: dict) -> dict:
    key = values["plc_sample_key"]
    key_links = db.fetch(COMPARE_TABLE, where="plc_sample_key=%s", params=(key,), limit=2)
    path_links = _photo_links(db, path)
    matched = {r["compare_id"]: r for r in key_links + path_links}
    if len(matched) > 1:
        return _error("照片与信号存在多个关联，无法确认配对")
    complete = all(values["our_" + axis] is not None for axis in "xyz")
    if not matched:
        db.insert(COMPARE_TABLE, values)
        return dict(inserted=1, updated=0, skipped=0, complete=complete, sample_key=key)

    link = next(iter(matched.values()))
    if (_photo_path(link.get("photo_path")) != path or link.get("plc_sample_key") not in (None, key)
            or any(link.get(k) is not None and values[k] is not None and link[k] != values[k]
                   for k in ("pallet_id", "run_id"))):
        return _error("该照片或信号已关联其他采集记录")
    if link.get("plc_sample_key") is None:
        historical = _legacy_signal(db, link)
        if historical is None or historical["sample_key"] != key:
            return _error("历史照片与当前信号缺少唯一对应关系")

    # Guard concurrent fill-ins. Another callback may already have supplied some of these values.
    missing = {k: v for k, v in values.items() if v is not None and link.get(k) is None}
    if missing:
        assignments = ", ".join(f"`{k}`=COALESCE(`{k}`, %s)" for k in missing)
        params = list(missing.values())
        if "run_id" in missing:
            assignments += ", vehicle_serial=" + SERIAL_FOR_RUN
            params.append(missing["run_id"])
        owners = {k: values[k] for k in ("run_id", "pallet_id") if values[k] is not None}
        owner_guard = "".join(f" AND (`{k}` IS NULL OR `{k}`=%s)" for k in owners)
        db._run_sql(
            f"UPDATE `{COMPARE_TABLE}` SET {assignments} WHERE compare_id=%s "
            "AND (plc_sample_key IS NULL OR plc_sample_key=%s) "
            "AND (plc_photo_hash IS NULL OR plc_photo_hash=%s)" + owner_guard,
            (*params, link["compare_id"], key, values["plc_photo_hash"], *owners.values()))
        refreshed = db.fetch(COMPARE_TABLE, where="compare_id=%s", params=(link["compare_id"],), limit=1)
        if (not refreshed or refreshed[0].get("plc_sample_key") != key
                or any(refreshed[0].get(k) != v for k, v in owners.items())):
            return _error("照片关联已变更，请重新读取")
        link = refreshed[0]
    complete = all(_num(link.get("our_" + axis)) is not None for axis in "xyz")
    return dict(inserted=0, updated=int(bool(missing)), skipped=int(not missing),
                complete=complete, sample_key=key)


def bind(db, *, sample_key: str, received_at, run_id: int | None = None,
         pallet_id: int | None = None, photo_path: str = "",
         our_xyz=None, site_xyz=None, our_capture_xyz=None, site_capture_xyz=None) -> dict:
    """登记已确认的照片/信号；算法稍后返回时补齐同一行的空坐标。"""
    path = _photo_path(photo_path)
    key, stamp = str(sample_key or "").strip(), _fmt(received_at)
    if not path or not key or not stamp:
        return _error("绑定需要信号标识、有效采样时间和已确认的照片路径")
    values = dict(plc_sample_key=key, plc_photo_hash=_photo_hash(path), match_time=stamp,
                  photo_path=str(photo_path), run_id=int(run_id) if run_id is not None else None,
                  pallet_id=int(pallet_id) if pallet_id is not None else None)
    for prefix, xyz in (("our", our_xyz), ("site", site_xyz),
                        ("our_capture", our_capture_xyz), ("site_capture", site_capture_xyz)):
        coords = list(xyz) if xyz is not None else []
        values.update({f"{prefix}_{axis}": _num(v) for axis, v in zip("xyz", coords + [None] * 3)})

    try:
        return _bind_once(db, path, values)
    except IntegrityError as exc:
        if not exc.args or exc.args[0] != 1062:
            raise
        # Concurrent insert: re-read the winning identities before attempting a fill-in.
        return _bind_once(db, path, values)


def bind_result(db, *, sample_key: str, pallet_id: int, photo_path: str | None = None) -> dict:
    """匹配已确认的现场信号。只从同一张照片的托盘记录取本机结果。"""
    signal = fetch_signal(db, sample_key)
    if signal is None:
        return _error(f"DB200 叉取表中找不到信号 {str(sample_key)[:8]}")
    rows = db.fetch("pallet_task", where="pallet_id=%s", params=(int(pallet_id),), limit=1)
    if not rows:
        return _error("找不到该托盘的采集记录")
    row = rows[0]
    if signal.get("vehicle_cycle_id") is not None and (
            signal["vehicle_cycle_id"] != row.get("run_id") or signal.get("pallet_seq") != row.get("round_no")):
        return _error("叉取记录与照片的车次或托盘序号不一致")
    current = row.get("pick_photo_path")
    photo = current if photo_path is None else photo_path
    same_photo = bool(_photo_path(photo)) and _photo_path(photo) == _photo_path(current)
    if not same_photo:
        previous = lookup_photo_signal(db, photo_path=photo, pallet_id=pallet_id)
        if previous is None or previous.get("sample_key") != signal["sample_key"]:
            return _error("照片与托盘当前登记的照片不符，且未曾绑定到该信号")
    return bind(db, sample_key=sample_key, received_at=signal.get("received_at"),
                run_id=row.get("run_id"), pallet_id=pallet_id, photo_path=photo,
                our_xyz=[row.get(f"pick_result_{a}") for a in "xyz"] if same_photo else None,
                our_capture_xyz=[row.get(f"pick_capture_{a}") for a in "xyz"] if same_photo else None,
                site_xyz=site_pose(signal), site_capture_xyz=site_capture_pose(signal))
