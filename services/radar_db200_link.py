# -*- coding: utf-8 -*-
"""雷达本机计算结果与 DB200 现场雷达信号的对应关系（只存对应关系，不存测量结果）。

配对规则（2026-12-09 二次改版，用户与 PLC 工程师确认）：
  PLC 发雷达信号之前，现场已经用最新的 ITL 算完；一个信号对应一辆车一份 ITL。
  收到信号（plc_db200_radar_send 的上升沿）后，本机才去雷达工控机共享目录
  取当前最新的 ITL/PCD，拷到本机、转 PCD、算完，然后当场把这条信号的
  sample_key 与本次测量 measure_id 绑定写入 radar_db200_link。

  不再用时钟偏差（原 1500 秒）、前驱匹配、SETTLE 延后、残差跳变告警：
  文件是信号触发后才拉的，天然一一对应，不需要按时间猜。

实现要点：
  - 信号先进队列，一次处理一个；上一车没拉完/算完，下一车排队等待。
  - 一个 sample_key 只绑一次（去重）；绑定发生在算法完成后。
"""
from __future__ import annotations

from datetime import datetime
from typing import Any

DB200_TABLE = "plc_db200_radar_send"
MEASURE_TABLE = "radar_measure"
LINK_TABLE = "radar_db200_link"

_TIME_FMT = "%Y-%m-%d %H:%M:%S.%f"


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


def bind(db, *, sample_key: str, received_at, measure_id: int,
         run_id: int | None = None, scan_time=None) -> dict:
    """算法完成后把本次信号与本次测量绑定写入对应表。

    幂等：同一个 sample_key 已绑定则跳过，不覆盖、不写重。
    """
    stats = dict(inserted=0, skipped=0, error="")
    key = str(sample_key or "")
    if not key or measure_id is None:
        stats["skipped"] = 1
        stats["error"] = "缺少 sample_key 或 measure_id，不写对应关系"
        return stats
    try:
        exists = db.fetch(LINK_TABLE, where="sample_key=?", params=(key,), limit=1)
        if exists:
            stats["skipped"] = 1
            return stats
        received = _dt(received_at)
        scan = _dt(scan_time)
        values = dict(
            sample_key=key,
            db_received_at=_fmt(received) if received else None,
            match_time=_fmt(received) if received else None,
            measure_id=int(measure_id),
            run_id=run_id,
        )
        if scan is not None and received is not None:
            values["scan_time"] = _fmt(scan)
            values["time_gap_s"] = round((received - scan).total_seconds(), 3)
        db.insert(LINK_TABLE, values)
        stats["inserted"] = 1
    except Exception as exc:
        stats["error"] = f"雷达对应写入失败：{type(exc).__name__}: {exc}"
    return stats


__all__ = ["bind", "DB200_TABLE", "MEASURE_TABLE", "LINK_TABLE"]
