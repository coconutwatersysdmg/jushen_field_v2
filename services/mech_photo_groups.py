# -*- coding: utf-8 -*-
"""梅卡照片按时间间隔分组：间隔 < 阈值算同一托盘，>= 阈值换新托盘。

现场一个托盘可能连拍多张，只有最后一张代表该托盘的最终状态。
分组只依赖照片文件名里的时间戳（YYYYMMDD_HHMMSS_mmm），不依赖本机时钟，
因此不受本机与工控机的时间偏差影响。

纯函数，不碰数据库、不碰网络，方便离线自测。
"""
from __future__ import annotations

import re
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable

# 用户现场规则：相邻照片间隔 >= 60s 判为换托盘；< 60s 判为同一托盘。
DEFAULT_GAP_S = 60.0
STAMP = re.compile(r"(\d{8})_(\d{6})_(\d{3})")


def photo_time(item: Any) -> datetime | None:
    """从路径或带 timestamp/captured_at 的字典里取拍摄时间。

    只认梅卡文件名的 YYYYMMDD_HHMMSS_mmm；取不到返回 None。
    """
    if isinstance(item, dict):
        stamp = item.get("timestamp")
        if stamp:
            match = STAMP.search(str(stamp))
            if match:
                try:
                    return datetime.strptime(
                        match.group(1) + match.group(2), "%Y%m%d%H%M%S"
                    ).replace(microsecond=int(match.group(3)) * 1000)
                except ValueError:
                    pass
        captured = item.get("captured_at")
        if captured:
            try:
                return datetime.fromisoformat(str(captured).replace("Z", "+00:00")).replace(tzinfo=None)
            except ValueError:
                pass
        photo = item.get("photo_path")
        if photo:
            return photo_time(str(photo))
        return None
    text = str(getattr(item, "name", item))
    match = STAMP.search(text)
    if not match:
        return None
    try:
        return datetime.strptime(
            match.group(1) + match.group(2), "%Y%m%d%H%M%S"
        ).replace(microsecond=int(match.group(3)) * 1000)
    except ValueError:
        return None


def stamp_of(item: Any) -> str | None:
    """返回 YYYYMMDD_HHMMSS_mmm 原文，用于日志和比对键。"""
    if isinstance(item, dict) and item.get("timestamp"):
        match = STAMP.search(str(item["timestamp"]))
        if match:
            return match.group(0)
    text = str(getattr(item, "name", item))
    match = STAMP.search(text)
    return match.group(0) if match else None


def group_photos(items: Iterable[Any], gap_s: float = DEFAULT_GAP_S) -> list[dict[str, Any]]:
    """按拍摄时间分组，每组只保留最后一张。

    返回按时间升序排列的组列表，每项：
      group_no   从 1 开始的托盘序号
      first      该组第一张（原始对象）
      last       该组最后一张（原始对象，用于计算）
      photos     该组全部照片（原始对象列表）
      gaps       组内相邻间隔秒数
      captured_at 最后一张的拍摄时间
    没有有效时间戳的项会被忽略。
    """
    gap_s = float(gap_s)
    if gap_s <= 0:
        raise ValueError("分组间隔必须为正数")
    timed = []
    for item in items:
        moment = photo_time(item)
        if moment is not None:
            timed.append((moment, item))
    timed.sort(key=lambda pair: pair[0])

    groups: list[dict[str, Any]] = []
    for moment, item in timed:
        if not groups:
            groups.append(dict(first=item, last=item, photos=[item], gaps=[], _times=[moment]))
            continue
        current = groups[-1]
        delta = (moment - current["_times"][-1]).total_seconds()
        if delta < gap_s:
            current["photos"].append(item)
            current["gaps"].append(delta)
            current["last"] = item
            current["_times"].append(moment)
        else:
            groups.append(dict(first=item, last=item, photos=[item], gaps=[], _times=[moment]))

    result = []
    for number, group in enumerate(groups, 1):
        result.append(dict(
            group_no=number,
            first=group["first"],
            last=group["last"],
            photos=list(group["photos"]),
            gaps=list(group["gaps"]),
            captured_at=group["_times"][-1],
            stamp=stamp_of(group["last"]),
        ))
    return result


def last_photos(items: Iterable[Any], gap_s: float = DEFAULT_GAP_S) -> list[Any]:
    """分组后每组最后一张的便捷入口。"""
    return [group["last"] for group in group_photos(items, gap_s)]
