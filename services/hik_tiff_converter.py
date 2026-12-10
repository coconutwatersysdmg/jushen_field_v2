# -*- coding: utf-8 -*-
"""海康 intensity TIFF → JPG 落地转换（仿雷达 ITL→PCD 的独立可测单元）。

现场实测（2026-12-09 本机样本）：
  intensity/*.tiff  uint8  3 通道  1944×3200  —— YOLO 输入，须为 8 位彩色
  Depth/*.tiff      uint16 单通道  1944×3200  —— 真实深度，绝不转换

对应关系（用户强调，别改回去）：
  二维角点的像素坐标 (u,v) 会按像素位置直接查 Depth / 点云网格得到三维坐标，
  相机几何代码明确「不按分辨率比例猜测对应位置」。因此转换只允许换编码：
  不缩放、不裁剪、不翻转、不改通道顺序、不做插值重采样。
  转换后逐图读回，校验尺寸与原 TIFF、与同组 Depth 三者完全一致，
  任一不符就报错回退到原 TIFF，绝不让错位的图进入识别。

只转 intensity；Depth / PLY / XYZ 一律原样落地。
"""
from __future__ import annotations

import os
from pathlib import Path


def intensity_images(group: dict, root: Path, dest: Path) -> list[Path]:
    """一组里已落地的 intensity 源文件（本地收件目录里的绝对路径）。"""
    result = []
    for value in group.get("intensity") or []:
        source = Path(value)
        rel = source.relative_to(root) if source.is_absolute() else source
        result.append(dest / rel)
    return result


def depth_images(group: dict, root: Path, dest: Path) -> list[Path]:
    """一组里已落地的 Depth 源文件；不参与转换，只用于尺寸核对。"""
    result = []
    for value in group.get("depth") or []:
        source = Path(value)
        rel = source.relative_to(root) if source.is_absolute() else source
        result.append(dest / rel)
    return result


def _image_size(path: Path, *, color: bool):
    """读图尺寸，不改动文件；color 决定 imdecode 的读法。"""
    import cv2
    import numpy as np
    data = np.fromfile(path, dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR if color else cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError(f'图片无法解码：{path}')
    return tuple(int(x) for x in image.shape[:2])


def convert_intensity_tiff_to_jpg(source: Path, depth: Path | None = None, *, quality: int = 95) -> Path:
    """把一张 intensity TIFF 就地转成同名 JPG，返回 JPG 路径。

    - 只换编码：cv2 读 BGR uint8 → 写 JPG，尺寸/像素位置/通道顺序不变。
    - 读回校验：JPG 尺寸必须等于源 TIFF；若给定 depth，还必须等于 depth 尺寸。
    - 原子落盘：先写 .part，校验通过再 replace；失败清理临时文件并抛错。
    - 幂等：JPG 已存在且尺寸正确时直接返回，不重复编码。

    抛错由调用方捕获并回退到原 TIFF，不挡主流程（算法本来也能读 TIFF）。
    """
    import cv2
    import numpy as np

    source = Path(source)
    if not source.is_file():
        raise FileNotFoundError(f'intensity 尚不存在：{source}')
    target = source.with_suffix('.jpg')
    source_size = _image_size(source, color=True)

    if depth is not None:
        depth = Path(depth)
        if not depth.is_file():
            raise FileNotFoundError(f'Depth 尚不存在：{depth}')
        depth_size = _image_size(depth, color=False)
        if depth_size != source_size:
            raise ValueError(
                f'intensity 与 Depth 尺寸不一致，无法保证二维三维对应：'
                f'{source.name}={source_size[1]}x{source_size[0]} '
                f'{depth.name}={depth_size[1]}x{depth_size[0]}')

    if target.is_file():
        try:
            if _image_size(target, color=True) == source_size:
                return target
        except ValueError:
            pass  # 坏文件重新生成

    image = cv2.imdecode(np.fromfile(source, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f'intensity 解码失败：{source}')
    ok, encoded = cv2.imencode('.jpg', image, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise ValueError(f'intensity 编码 JPG 失败：{source}')

    temp = target.with_name(f'.{target.name}.{os.getpid()}.part')
    try:
        with temp.open('wb') as stream:
            stream.write(encoded.tobytes())
        if _image_size(temp, color=True) != source_size:
            raise ValueError(f'JPG 回读尺寸与源 TIFF 不一致：{source.name}')
        os.replace(temp, target)
    finally:
        temp.unlink(missing_ok=True)
    return target


def convert_group(group: dict, *, root: Path, dest: Path) -> dict[str, Path]:
    """转换一组的 intensity，返回 {绝对路径: JPG路径}；单个失败不影响其他图。

    失败项不写进返回值，调用方据此保留原 TIFF 路径（回退）。
    """
    root, dest = Path(root), Path(dest)
    sources = intensity_images(group, root, dest)
    depths = depth_images(group, root, dest)
    depth = depths[0] if depths else None
    converted: dict[str, Path] = {}
    for source in sources:
        try:
            converted[str(source.resolve())] = convert_intensity_tiff_to_jpg(source, depth)
        except (OSError, ValueError):
            continue
    return converted
