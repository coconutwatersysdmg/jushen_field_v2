# -*- coding: utf-8 -*-
"""雷达本机角点与 DB200 现场角点的逐角点比对留底。

数据来源全部走已确定的绑定关系，不按时间猜、不取"最新一条"：
  - run_id / measure_id / sample_key / match_time / scan_time
        ← radar_db200_link 里按 sample_key 查到的那一条（一车一条，算完当场写）
  - 本机角点 our_* ← radar_measure.corners_json（按顺序 P1..Pn，n=4 平板 / 8 高低板）
  - 现场角点 site_* ← plc_db200_radar_send.坐标Xn/Yn/Zn，按角点号 n 取

一个角点一条记录；平板车只有 4 个角点，就只写 4 条，界面自然不显示 5~8。
同一 (sample_key, corner_no) 只写一次（幂等）。
偏差不在库里算，界面现算——与梅卡比对表一致。
"""
from __future__ import annotations

from math import isfinite
from typing import Any

DB200_TABLE = "plc_db200_radar_send"
LINK_TABLE = "radar_db200_link"
MEASURE_TABLE = "radar_measure"
COMPARE_TABLE = "radar_db200_compare"


def _num(value: Any) -> float | None:
    try:
        result = float(value)
        return result if isfinite(result) else None
    except (TypeError, ValueError, OverflowError):
        return None


def _corners(value: Any) -> list:
    """corners_json 是 [[x,y,z], ...] 的角点数组。"""
    if isinstance(value, str):
        import json
        try:
            value = json.loads(value)
        except (ValueError, TypeError):
            return []
    return value if isinstance(value, list) else []


def site_point(signal: dict | None, corner_no: int) -> list[float | None]:
    """按角点号取 PLC 坐标Xn/Yn/Zn；三轴全为 0 视为现场无数据，存 NULL。"""
    sig = signal or {}
    raw = [_num(sig.get(f"坐标{axis}{corner_no}")) for axis in "XYZ"]
    if all(v == 0.0 for v in raw):
        return [None, None, None]
    return raw


def _error(message: str) -> dict:
    return dict(inserted=0, skipped=0, error=message)


def bind(db, *, sample_key: str) -> dict:
    """按已绑定的雷达信号，把本机与现场角点逐条写入对比表。

    只接受 sample_key：其余字段一律从 radar_db200_link 反查，杜绝猜车次/猜信号。
    算法未落库、绑定关系不存在、现场行缺失时不写，返回带 error 的统计。
    """
    key = str(sample_key or "").strip()
    if not key:
        return _error("缺少 sample_key，不写雷达角点对比")
    try:
        links = db.fetch(LINK_TABLE, where="sample_key=%s", params=(key,), limit=2)
        if len(links) != 1:
            return _error(f"radar_db200_link 中 sample_key 不唯一或不存在（{len(links)} 条）")
        link = links[0]
        measure_id = link.get("measure_id")
        if measure_id is None:
            return _error("绑定关系里没有 measure_id，不写对比")

        rows = db.fetch(MEASURE_TABLE, where="measure_id=%s", params=(int(measure_id),), limit=1)
        if not rows:
            return _error("找不到对应的本机雷达测量记录")
        measure = rows[0]
        corners = _corners(measure.get("corners_json"))
        if not corners:
            return _error("本机测量还没有角点结果，暂不写对比")

        signals = db.fetch(DB200_TABLE, where="sample_key=%s", params=(key,), limit=2)
        signal = signals[0] if len(signals) == 1 else None

        stats = dict(inserted=0, skipped=0, error="")
        for index, point in enumerate(corners, 1):
            xyz = point if isinstance(point, (list, tuple)) else []
            ours = [_num(xyz[i]) if i < len(xyz) else None for i in range(3)]
            if all(v is None for v in ours):
                stats["skipped"] += 1
                continue
            corner_no = index
            exists = db.fetch(COMPARE_TABLE,
                              where="sample_key=%s AND corner_no=%s",
                              params=(key, corner_no), limit=1)
            if exists:
                stats["skipped"] += 1
                continue
            values = dict(
                sample_key=key,
                run_id=link.get("run_id"),
                measure_id=int(measure_id),
                corner_no=corner_no,
                match_time=link.get("match_time"),
                scan_time=link.get("scan_time"),
                point_cloud_path=measure.get("point_cloud_path"),
                our_x=ours[0], our_y=ours[1], our_z=ours[2],
            )
            for axis, value in zip("xyz", site_point(signal, corner_no)):
                values[f"site_{axis}"] = value
            db.insert(COMPARE_TABLE, values)
            stats["inserted"] += 1
        return stats
    except Exception as exc:
        return _error(f"雷达角点对比写入失败：{type(exc).__name__}: {exc}")


__all__ = ["bind", "site_point", "DB200_TABLE", "LINK_TABLE", "MEASURE_TABLE", "COMPARE_TABLE"]
