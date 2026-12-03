"""Front-board presence from XYZ (millimetres) and point labels 0..4.

Label 1 is only a candidate semantic region: cab points may share it.
Both a tall panel and narrow attached posts count as present. No input is edited.
"""
from __future__ import annotations
from dataclasses import asdict, dataclass
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class DetectorConfig:
    near_deck_mm: float = 250.
    front_inside_mm: float = 300.
    front_plane_depth_mm: float = 1000.
    height_threshold_mm: float = 350.
    review_margin_mm: float = 50.
    grid_mm: float = 50.
    post_attach_height_mm: float = 250.
    max_vertical_gap_mm: float = 150.
    min_high_points: int = 4
    min_vertical_cells: int = 6
    min_roi_points: int = 20

    def __post_init__(self):
        positive = (self.near_deck_mm, self.front_inside_mm, self.front_plane_depth_mm,
                    self.height_threshold_mm, self.grid_mm, self.post_attach_height_mm,
                    self.max_vertical_gap_mm)
        if not all(np.isfinite(v) and v > 0 for v in positive):
            raise ValueError('几何距离、高度及网格参数必须是有限正数。')
        if not np.isfinite(self.review_margin_mm) or self.review_margin_mm < 0:
            raise ValueError('复核区间必须是有限非负数。')
        if any(not isinstance(v, int) or v < 1 for v in
               (self.min_high_points, self.min_vertical_cells, self.min_roi_points)):
            raise ValueError('点数和连续网格数必须为正整数。')


def load_txt(path):
    data = np.loadtxt(Path(path), dtype=np.float64, ndmin=2, encoding='utf-8-sig')
    if data.shape[1] != 4:
        raise ValueError('需要四列 TXT：x y z label，XYZ 的单位为毫米。')
    return data[:, :3], data[:, 3]


def _validated(xyz, labels):
    xyz, labels = np.asarray(xyz, dtype=np.float64), np.asarray(labels)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or labels.shape != (len(xyz),) or len(xyz) == 0:
        raise ValueError('XYZ/标签维度无效或点云为空。')
    if not np.isfinite(xyz).all() or not np.isfinite(labels).all() or not np.isin(labels, range(5)).all():
        raise ValueError('XYZ 必须有限，标签必须为整数 0～4。')
    return xyz, labels.astype(np.int16)


def build_front_region(xyz, labels, config=None):
    config = config or DetectorConfig()
    xyz, labels = _validated(xyz, labels)
    bed = xyz[np.isin(labels, [2, 3])]
    floor = xyz[labels == 2]
    red = xyz[labels == 1]
    if len(bed) < 100 or len(floor) < 100 or len(red) < 3:
        raise ValueError('标签 2 前缘底板或标签 1 的点不足，需要人工复核。')
    # Center before PCA/dot products to preserve precision for large coordinates.
    rough_center = np.median(floor, axis=0)
    cov = np.cov(bed[:, :2] - rough_center[:2], rowvar=False)
    eigenvalues, eigenvectors = np.linalg.eigh(cov)
    rough_long = eigenvectors[:, -1]
    if np.median((red[:, :2] - rough_center[:2]) @ rough_long) > np.median((bed[:, :2] - rough_center[:2]) @ rough_long):
        rough_long = -rough_long
    along = (floor[:, :2] - rough_center[:2]) @ rough_long
    front_edge = float(np.quantile(along, .005))
    front_patch = floor[along <= front_edge + config.front_plane_depth_mm]
    if len(front_patch) < 100:
        raise ValueError('前缘底板有效点不足，需要人工复核。')
    center = np.median(front_patch, axis=0)
    a = front_patch - center
    keep = np.ones(len(a), dtype=bool)
    for _ in range(5):
        design = np.column_stack([a[keep, :2], np.ones(keep.sum())])
        coefficients, _, rank, _ = np.linalg.lstsq(design, a[keep, 2], rcond=None)
        if rank < 3:
            raise ValueError('前缘底板点退化，不能建立高度基准。')
        residual = a[:, 2] - (a[:, :2] @ coefficients[:2] + coefficients[2])
        keep = np.abs(residual) <= max(20., float(np.quantile(np.abs(residual), .8)))
    center[2] += coefficients[2]
    normal = np.r_[-coefficients[:2], 1.]
    normal /= np.linalg.norm(normal)
    long_axis = np.r_[rough_long, 0.]
    long_axis -= normal * np.dot(long_axis, normal)
    long_axis /= np.linalg.norm(long_axis)
    width_axis = np.cross(normal, long_axis)
    basis = np.column_stack([width_axis, long_axis, normal])
    floor_local = (floor - center) @ basis
    red_local = (red - center) @ basis
    edge = float(np.quantile(floor_local[:, 1], .005))
    front_floor = floor_local[floor_local[:, 1] <= edge + 800.]
    if len(front_floor) < 30:
        front_floor = floor_local
    width_lo, width_hi = np.quantile(front_floor[:, 0], [.01, .99])
    distance, _ = cKDTree(floor_local[:, :2]).query(red_local[:, :2], workers=1)
    mask = ((distance <= config.near_deck_mm)
            & (red_local[:, 1] >= edge - config.near_deck_mm - 100.)
            & (red_local[:, 1] <= edge + config.front_inside_mm)
            & (red_local[:, 0] >= width_lo - 50.)
            & (red_local[:, 0] <= width_hi + 50.))
    return dict(center=center, basis=basis, floor=floor_local, red=red_local,
                local=red_local[mask], roi_mask=mask, edge_mm=edge,
                width_lo_mm=float(width_lo), width_hi_mm=float(width_hi),
                plane_residual95_mm=float(np.quantile(np.abs(residual[keep]), .95)),
                local_normal=normal, front_plane_points=int(keep.sum()))


def _vertical_support(local, config):
    """Search narrow lateral windows for an attached vertical sequence.

    This intentionally imposes no minimum total truck-width coverage. Sparse
    tall posts can be less than 2% of all red points and still be valid evidence.
    """
    points = local[(local[:, 2] >= -150.) & (local[:, 2] <= 5000.)]
    if not len(points):
        return 0., []
    u = np.floor(points[:, 0] / config.grid_mm).astype(np.int64)
    attach_height = min(config.post_attach_height_mm, config.height_threshold_mm * .5)
    required_cells = min(config.min_vertical_cells,
                         max(3, int(np.ceil(config.height_threshold_mm / config.grid_mm))))
    supported = []
    for b in np.unique(u):
        heights = points[np.abs(u - b) <= 1, 2]
        rows, counts = np.unique(np.floor(heights / config.grid_mm).astype(int), return_counts=True)
        starts = np.r_[0, np.flatnonzero(np.diff(rows) * config.grid_mm > config.max_vertical_gap_mm) + 1]
        stops = np.r_[starts[1:], len(rows)]
        for start, stop in zip(starts, stops):
            cells = rows[start:stop]
            if len(cells) < required_cells:
                continue
            if cells[0] * config.grid_mm > attach_height:
                continue
            density = len(cells) / (cells[-1] - cells[0] + 1)
            if density < .4:
                continue
            h = heights[(heights >= cells[0] * config.grid_mm)
                        & (heights < (cells[-1] + 1) * config.grid_mm)]
            high = h[h >= attach_height]
            if len(high) < config.min_high_points:
                continue
            top = float(np.quantile(high, .98))
            supported.append(dict(width_center_mm=float((b + .5) * config.grid_mm),
                                  height_mm=top, high_points=int(len(high)),
                                  occupied_vertical_cells=int(len(cells))))
    return max((p['height_mm'] for p in supported), default=0.), supported


def classify_front_board(xyz, labels, config=None):
    config = config or DetectorConfig()
    # Validate programmer errors explicitly, rather than hiding malformed inputs
    # inside the operational 'review' state.
    xyz, labels = _validated(xyz, labels)
    red_count = int(np.count_nonzero(labels == 1))
    # Field rule confirmed by the operator: absent or insufficient label-1
    # returns mean no front board, rather than an unobserved/review category.
    if red_count < config.min_roi_points:
        return dict(category='none', has_front_board=False, requires_review=False,
                    label1_points=red_count, local_points=red_count,
                    evidence_type='no_label1' if red_count == 0 else 'insufficient_label1_points',
                    reason='没有标签1，判为无前挡板。' if red_count == 0 else
                           '标签1点数不足以形成有效前挡板，判为无前挡板。',
                    config=asdict(config))
    try:
        geometry = build_front_region(xyz, labels, config)
    except ValueError as error:
        return dict(category='review', has_front_board=None, requires_review=True,
                    reason=str(error), config=asdict(config))
    local = geometry['local']
    result = dict(category='review', has_front_board=None, requires_review=True,
                  local_points=int(len(local)), excluded_red_points=int(len(geometry['red']) - len(local)),
                  height_q98_mm=float(np.quantile(local[:, 2], .98)) if len(local) else 0.,
                  plane_residual95_mm=geometry['plane_residual95_mm'],
                  front_plane_points=geometry['front_plane_points'], config=asdict(config))
    if len(local) < config.min_roi_points:
        return dict(result, category='none', has_front_board=False, requires_review=False,
                    evidence_type='insufficient_local_label1_points',
                    reason='底板前缘标签1候选点过少，判为无前挡板。')
    supported_height, supports = _vertical_support(local, config)
    result['supported_height_mm'] = supported_height
    result['vertical_supports'] = supports
    tall_u = local[local[:, 2] >= config.height_threshold_mm, 0]
    width_bins = max(1, int(np.ceil((geometry['width_hi_mm'] - geometry['width_lo_mm']) / config.grid_mm)))
    coverage = min(1., len(np.unique(np.floor(tall_u / config.grid_mm))) / width_bins)
    result['high_width_fraction'] = float(coverage)
    if geometry['plane_residual95_mm'] > 80.:
        return dict(result, reason='前缘底板不够平整，高度基准需人工复核。')
    if supported_height >= config.height_threshold_mm:
        return dict(result, category='has', has_front_board=True, requires_review=False,
                    evidence_type='panel' if coverage >= .5 else 'local_posts',
                    reason='前缘存在连续竖向支撑，板面或局部立柱达到判定高度。')
    if result['height_q98_mm'] < config.height_threshold_mm - config.review_margin_mm:
        return dict(result, category='none', has_front_board=False, requires_review=False,
                    evidence_type='low_lip', reason='前缘仅有低矮结构，未找到足够高的连续板面或立柱。')
    return dict(result, evidence_type='ambiguous', reason='高度接近阈值，或高点缺乏连续支撑，需要人工复核。')
