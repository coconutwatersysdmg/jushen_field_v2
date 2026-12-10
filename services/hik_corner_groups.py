# -*- coding: utf-8 -*-
"""海康整车照片配组：按文件名时间戳的间隔切分角点组。

现场导出结构（工控机 D:\\1QSJ\\release20251021\\Image）：
    YYYYMMDD/Depth/xxx_20261209_111506_063.png
    YYYYMMDD/intensity/xxx_20261209_111506_219.png
    YYYYMMDD/PLY/xxx_....ply
    YYYYMMDD/XYZ/xxx_....json

要点（别改回去）：
  * 现场实测：PLY 与 XYZ 差 5 秒（如 111508 / 111513），角点之间约 23 秒；
    2026-12-09 现场截图确认。按秒级 stamp 排序后用间隔阈值切分，
    阈值取 10 秒（>同组 5 秒跨度，<角点 23 秒间隔），不能用「同一时间戳」配对。
  * XYZ 目录现场是图片（有缩略图），不是 JSON；kind_of 按目录名判类，
    所以后缀不影响配组，几何解析侧按实际格式兼容。
  * intensity 是 YOLO 输入；Depth/PLY/XYZ 只作为配套几何，不能当角点图。
  * 纯函数，不碰数据库/UI，方便拿现场文件名直接验证切分。
"""
from __future__ import annotations

import re
from datetime import datetime
from pathlib import Path

STAMP_RE = re.compile(r"(?P<stamp>\d{8}_\d{6})")
KINDS = ("intensity", "depth", "ply", "xyz")
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
DEFAULT_GAP_S = 10.0

# Physical point numbers on the existing board diagram, in camera travel order.
FLAT_SHOTS = (3, 4, 1, 2)
STEPPED_SHOTS = (7, 8, 4, 3, 1, 2)
_OLD_FLAT_SHOTS = (3, 4, 2, 1)


def hik_display_corner(row: dict):
    """Translate only the two identifiable old flat-board batch records."""
    corner = row.get('corner_no')
    shot = row.get('shot_no')
    if (row.get('sample_key') and row.get('match_status') == '按顺序匹配'
            and shot in (3, 4) and corner == _OLD_FLAT_SHOTS[shot - 1]):
        return FLAT_SHOTS[shot - 1]
    return corner


def compatible_capture_plan(saved, current) -> bool:
    """A receipt may resume only for its original board type and point numbering."""
    saved = tuple(saved)
    if current == FLAT_SHOTS:
        return saved in (FLAT_SHOTS, _OLD_FLAT_SHOTS)
    return current == STEPPED_SHOTS and saved == STEPPED_SHOTS


def parse_group_receipt(body: str, stage_root: Path) -> list[dict]:
    """Decode the count-prefixed receipt emitted by camera_sync_core."""
    count, sep, batch = body.strip().partition('|')
    if not sep or count not in ('4', '6'):
        raise ValueError('海康批次回执缺少有效组数')
    root = stage_root.resolve()
    groups = []
    for entry in batch.split(';'):
        stamp, sep, paths = entry.partition('|')
        if not sep:
            raise ValueError('角点组缺少文件路径')
        parse_stamp(stamp)
        members = {kind: [] for kind in KINDS}
        for relative in paths.split(','):
            file = (root / relative).resolve()
            file.relative_to(root)
            kind = kind_of(file)
            if kind:
                members[kind].append(str(file))
        if len(members['intensity']) != 1:
            raise ValueError('角点组必须有唯一强度图')
        groups.append(dict(stamp=stamp, stamps=[stamp], **members))
    stamps = [group['stamp'] for group in groups]
    if len(groups) != int(count) or stamps != sorted(set(stamps)):
        raise ValueError('组数、拍摄顺序或时间戳不唯一')
    return groups


def capture_time(group: dict):
    """Prefer the actual intensity capture timestamp, retaining source precision."""
    match = re.search(r'(\d{8}_\d{6})(?:_(\d{3,6})(?!\d))?', Path(group['intensity'][0]).stem)
    if match:
        when = parse_stamp(match.group(1))
        return when.replace(microsecond=int((match.group(2) or '0').ljust(6, '0')))
    return None


def parse_stamp(stamp: str) -> datetime:
    return datetime.strptime(stamp, "%Y%m%d_%H%M%S")


def stamp_of(path: str | Path) -> str | None:
    match = STAMP_RE.search(Path(path).name)
    return match.group("stamp") if match else None


def kind_of(path: str | Path) -> str | None:
    """先按目录名判类，再按后缀兜底；Depth 的 png 绝不能算角点图。"""
    file = Path(path)
    for part in reversed(file.parent.parts):
        folder = part.casefold()
        if folder in KINDS:
            return folder
    suffix = file.suffix.lower()
    if suffix == ".ply":
        return "ply"
    if suffix == ".json":
        return "xyz"
    return None


def group_captures(files, *, gap_s: float = DEFAULT_GAP_S) -> list[dict]:
    """把文件列表切成角点组，按时间从早到晚返回。

    files 可以是路径列表，也可以是 (stamp, 路径) 列表（测试用）。
    intensity 缺失的组不算候选；PLY/XYZ 缺失时 complete=False，
    仍可保留 intensity+Depth 交给算法做降级处理。
    """
    by_stamp: dict[str, dict[str, list[str]]] = {}
    for item in files:
        if isinstance(item, tuple):
            stamp, raw = item
        else:
            raw = item
            stamp = stamp_of(raw)
        if not stamp:
            continue
        file = Path(raw)
        if file.name.startswith((".", "~$")):
            continue
        kind = kind_of(file)
        if not kind:
            continue
        if kind == "intensity" and file.suffix.lower() not in IMAGE_SUFFIXES:
            continue
        by_stamp.setdefault(stamp, {}).setdefault(kind, []).append(str(file))

    runs: list[list[str]] = []
    current: list[str] = []
    for stamp in sorted(by_stamp):
        if current and (parse_stamp(stamp) - parse_stamp(current[-1])).total_seconds() > gap_s:
            runs.append(current)
            current = []
        current.append(stamp)
    if current:
        runs.append(current)

    groups: list[dict] = []
    for stamps in runs:
        members: dict[str, list[str]] = {kind: [] for kind in KINDS}
        for stamp in stamps:
            for kind, paths in by_stamp[stamp].items():
                members[kind].extend(paths)
        for paths in members.values():
            paths.sort()
        if not members["intensity"]:
            continue
        groups.append(dict(
            stamp=stamps[0], stamps=stamps,
            intensity=members["intensity"], depth=members["depth"],
            ply=members["ply"], xyz=members["xyz"],
            complete=bool(members["ply"] or members["xyz"]),
        ))
    return groups


def collect_groups(root: str | Path, *, gap_s: float = DEFAULT_GAP_S) -> list[dict]:
    """扫本地同步落地目录（保留 YYYYMMDD/类别 相对路径）。"""
    folder = Path(root)
    if not folder.is_dir():
        return []
    files = [p for p in folder.rglob("*") if p.is_file()]
    return group_captures(files, gap_s=gap_s)


def build_capture_meta(group: dict) -> dict:
    """组 → hik_photo.capture_meta_json；只存路径，避免把大 JSON 塞进库。"""
    meta: dict = {
        "source_stamp": group["stamp"],
        "source_stamps": list(group["stamps"]),
        "source_kind": "hik_vehicle_batch",
    }
    if group["intensity"]:
        meta["intensity_path"] = group["intensity"][0]
    if group["depth"]:
        meta["depth_path"] = group["depth"][0]
    if group["ply"]:
        meta["pointcloud_path"] = group["ply"][0]
    if group["xyz"]:
        meta["xyz_map_path"] = group["xyz"][0]
    return meta
