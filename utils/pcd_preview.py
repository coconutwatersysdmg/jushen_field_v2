# -*- coding: utf-8 -*-
"""Render a simple bird's-eye preview image from a PCD file for the offline UI."""
from __future__ import annotations

import itertools
import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np


def load_xyz(pcd_path: str | Path, max_points: int | None = None) -> np.ndarray:
    """Load Nx3 xyz; ASCII PCD 直接读，其它格式走原项目的 Open3D 链路。

    max_points 用于预览：大点云按行抽样，避免一次解析几百万点卡住界面。
    """
    path = Path(pcd_path)
    if not path.is_file():
        raise FileNotFoundError(f"找不到 PCD：{path}")
    try:
        with path.open("r", encoding="utf-8", errors="ignore") as stream:
            total = 0
            for line in stream:
                if line.startswith("POINTS "):
                    try:
                        total = int(line.split()[1])
                    except (ValueError, IndexError):
                        pass
                if line.strip() == "DATA ascii":
                    break
            if max_points and total > max_points * 2:
                step = max(1, total // (max_points * 2))
                sampled = itertools.islice(stream, 0, None, step)
                values = np.fromstring("\n".join(sampled), dtype=np.float64, sep=" ")
            else:
                values = np.fromstring(stream.read(), dtype=np.float64, sep=" ")
        if values.size >= 3:
            pts = values.reshape(-1, 3)
            if pts.shape[0] and np.isfinite(pts).any():
                return pts
    except Exception:
        pass
    try:
        from algorithm_modules.point_cloud_segment_module.inference import load_pcd

        pts = np.asarray(load_pcd(str(path)), dtype=np.float64)
    except Exception:
        # Match the algorithm's reader: Open3D supports compressed PCD, but
        # needs an ASCII temporary path on some Windows builds.
        from algorithm_modules.point_cloud_segment_module.point_cloud_pipeline import read_point_cloud

        cloud = read_point_cloud(path)
        pts = np.asarray(cloud.points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 3 or pts.size == 0:
        raise RuntimeError(f"PCD 无有效点：{path}")
    return pts[:, :3]


def render_birdseye(
    pcd_path: str | Path,
    *,
    size: int = 720,
    max_points: int = 250_000,
    margin: float = 0.06,
) -> Tuple[Optional[np.ndarray], Dict[str, Any]]:
    """Return (BGR uint8 image or None, meta)."""
    path = Path(pcd_path)
    meta: Dict[str, Any] = {"path": str(path), "point_count": 0, "error": ""}
    try:
        pts = load_xyz(path, max_points=max_points * 2)
    except Exception as exc:  # noqa: BLE001
        meta["error"] = str(exc)
        return None, meta

    n = int(pts.shape[0])
    meta["point_count"] = n
    if n > max_points:
        rng = np.random.default_rng(0)
        idx = rng.choice(n, size=max_points, replace=False)
        pts = pts[idx]

    xy = pts[:, :2]
    finite = np.isfinite(xy).all(axis=1)
    xy = xy[finite]
    if xy.size == 0:
        meta["error"] = "点云坐标无效"
        return None, meta

    lo = np.percentile(xy, 1, axis=0)
    hi = np.percentile(xy, 99, axis=0)
    span = np.maximum(hi - lo, 1e-3)
    pad = span * float(margin)
    lo = lo - pad
    hi = hi + pad
    span = hi - lo

    side = max(240, int(size))
    img = np.zeros((side, side, 3), dtype=np.uint8)
    img[:] = (28, 32, 38)

    u = ((xy[:, 0] - lo[0]) / span[0] * (side - 1)).astype(np.int32)
    v = ((hi[1] - xy[:, 1]) / span[1] * (side - 1)).astype(np.int32)
    u = np.clip(u, 0, side - 1)
    v = np.clip(v, 0, side - 1)
    img[v, u] = (90, 210, 255)

    # densify visually with small circles on a downsampled set
    step = max(1, len(u) // 8000)
    for x, y in zip(u[::step], v[::step]):
        cv2.circle(img, (int(x), int(y)), 1, (120, 230, 255), -1, lineType=cv2.LINE_AA)

    label = f"{path.name}  |  {meta['point_count']:,} pts"
    cv2.putText(img, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 230, 240), 1, cv2.LINE_AA)
    return img, meta


# 旋转/缩放会反复渲染同一份 PCD，缓存抽样后的坐标，避免每次重读 55MB 文件。
_XYZ_CACHE: Dict[Tuple[str, int, int, int], np.ndarray] = {}


def render_cloudcompare_view(
    pcd_path: str | Path,
    *,
    size: int = 720,
    max_points: int = 80_000,
    azimuth_deg: float = 35.0,
    elevation_deg: float = 25.0,
) -> Tuple[Optional[np.ndarray], Dict[str, Any]]:
    """把 PCD 渲染成类似 CloudCompare 的彩色 3D 点云视图（按高度着色）。

    纯 numpy/cv2 实现，不依赖 Open3D 窗口；azimuth/elevation 可调，便于界面旋转。
    """
    path = Path(pcd_path)
    meta: Dict[str, Any] = {
        "path": str(path), "point_count": 0, "error": "",
        "azimuth_deg": azimuth_deg, "elevation_deg": elevation_deg,
    }
    try:
        stat = path.stat()
        cache_key = (str(path.resolve()), int(max_points), stat.st_mtime_ns, stat.st_size)
        pts = _XYZ_CACHE.get(cache_key)
        if pts is None:
            pts = load_xyz(path, max_points=max_points * 2)
            if len(_XYZ_CACHE) >= 8:
                _XYZ_CACHE.clear()
            _XYZ_CACHE[cache_key] = pts
    except Exception as exc:
        meta["error"] = str(exc)
        return None, meta

    pts = pts.copy()
    n = int(pts.shape[0])
    meta["point_count"] = n
    pts = pts[np.isfinite(pts).all(axis=1)]
    if pts.size == 0:
        meta["error"] = "点云坐标无效"
        return None, meta
    if n > max_points:
        rng = np.random.default_rng(0)
        pts = pts[rng.choice(n, size=max_points, replace=False)]

    az = math.radians(float(azimuth_deg))
    el = math.radians(float(elevation_deg))
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    u = x * math.cos(az) - y * math.sin(az)
    v = (x * math.sin(az) + y * math.cos(az)) * math.sin(el) - z * math.cos(el)
    depth = (x * math.sin(az) + y * math.cos(az)) * math.cos(el) + z * math.sin(el)

    side = max(240, int(size))
    lo_u, hi_u = np.percentile(u, 0.5), np.percentile(u, 99.5)
    lo_v, hi_v = np.percentile(v, 0.5), np.percentile(v, 99.5)
    span = max(float(hi_u - lo_u), float(hi_v - lo_v), 1e-3) * 1.08
    cu, cv = (lo_u + hi_u) / 2.0, (lo_v + hi_v) / 2.0
    px = ((u - cu) / span + 0.5) * (side - 1)
    # v = 水平深度*sin(el) - 高度*cos(el)：值越大越靠近镜头、越靠屏幕下方。
    # 所以这里用 “+”，保证 +Z 朝屏幕上方，和 CloudCompare 的视角一致。
    py = (0.5 + (v - cv) / span) * (side - 1)

    img = np.full((side, side, 3), (30, 34, 40), dtype=np.uint8)

    # 地面网格：取点云包围盒，在 z 最低处画 X/Y 网格，模拟 CloudCompare 的地面参考。
    def project(px_mm: np.ndarray, py_mm: np.ndarray, pz_mm: np.ndarray):
        uu = px_mm * math.cos(az) - py_mm * math.sin(az)
        vv = (px_mm * math.sin(az) + py_mm * math.cos(az)) * math.sin(el) - pz_mm * math.cos(el)
        return (((uu - cu) / span + 0.5) * (side - 1)).astype(np.int32), \
               ((0.5 + (vv - cv) / span) * (side - 1)).astype(np.int32)

    x0, x1 = float(np.percentile(x, 0.5)), float(np.percentile(x, 99.5))
    y0, y1 = float(np.percentile(y, 0.5)), float(np.percentile(y, 99.5))
    z0 = float(np.percentile(z, 0.5))

    for frac in np.linspace(0, 1, 9):
        gx = np.array([x0 + (x1 - x0) * frac] * 2)
        gy = np.array([y0, y1])
        gxp, gyp = project(gx, gy, np.array([z0, z0]))
        cv2.line(img, (int(gxp[0]), int(gyp[0])), (int(gxp[1]), int(gyp[1])), (52, 58, 66), 1)
        gx = np.array([x0, x1])
        gy = np.array([y0 + (y1 - y0) * frac] * 2)
        gxp, gyp = project(gx, gy, np.array([z0, z0]))
        cv2.line(img, (int(gxp[0]), int(gyp[0])), (int(gxp[1]), int(gyp[1])), (52, 58, 66), 1)

    axis_len = max(float(x1 - x0), float(y1 - y0)) * 0.18
    origin = np.array([x0, y0, z0])
    for delta, color in (((axis_len, 0, 0), (80, 80, 255)),
                         ((0, axis_len, 0), (80, 255, 80)),
                         ((0, 0, axis_len), (255, 120, 80))):
        end = origin + np.array(delta)
        a, b = project(np.array([origin[0], end[0]]), np.array([origin[1], end[1]]),
                       np.array([origin[2], end[2]]))
        cv2.line(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), color, 2)

    # 高度着色 + 远点先画、近点后画，得到稳定的伪 3D 遮挡效果。
    lo_z, hi_z = np.percentile(z, 1), np.percentile(z, 99)
    t = np.clip((z - lo_z) / max(float(hi_z - lo_z), 1e-3), 0, 1)
    colors = cv2.applyColorMap((t * 255).astype(np.uint8), cv2.COLORMAP_TURBO).reshape(-1, 3)
    order = np.argsort(depth)
    ui = np.clip(px[order], 0, side - 1).astype(np.int32)
    vi = np.clip(py[order], 0, side - 1).astype(np.int32)
    img[vi, ui] = colors[order]

    cv2.putText(img, f"{path.name} | {n:,} pts | height-colored", (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 235, 240), 1, cv2.LINE_AA)
    cv2.putText(img, f"az={azimuth_deg:.0f} el={elevation_deg:.0f}  X-red Y-green Z-blue",
                (12, side - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 190, 200), 1, cv2.LINE_AA)
    return img, meta
