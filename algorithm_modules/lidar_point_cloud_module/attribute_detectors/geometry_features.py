"""Read-only geometry measurements for high/low deck transition label 4."""
from __future__ import annotations
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


def voxel_points(points, size=20.):
    if not len(points):
        return points.copy()
    cells = np.floor(points / size).astype(np.int64)
    _, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(inverse, weights=points[:, j]) / counts for j in range(3)])


def robust_floor(points):
    if len(points) < 100:
        raise ValueError('高板或低板有效点不足')
    center = np.median(points, axis=0)
    a = points - center
    keep = np.ones(len(a), dtype=bool)
    for _ in range(5):
        coef, _, rank, _ = np.linalg.lstsq(np.c_[a[keep, :2], np.ones(keep.sum())], a[keep, 2], rcond=None)
        if rank < 3:
            raise ValueError('底板几何退化')
        residual = a[:, 2] - a[:, :2] @ coef[:2] - coef[2]
        keep = np.abs(residual) <= max(20., np.quantile(np.abs(residual), .8))
    return center, coef, float(np.quantile(np.abs(residual[keep]), .95))


def joint_geometry(xyz, labels):
    xyz = np.asarray(xyz, dtype=np.float64)
    labels = np.asarray(labels)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or labels.shape != (len(xyz),) or not np.isfinite(xyz).all() or not np.isin(labels, range(5)).all():
        raise ValueError('需要有限 XYZ 和整数标签 0～4')
    high, low, joint = (xyz[labels == label] for label in (2, 3, 4))
    if min(len(high), len(low)) < 100 or len(joint) < 100:
        raise ValueError('缺少标签 2 高板、3 低板或 4 连接处，不能判断')
    origin = np.median(joint, axis=0)
    bed = np.vstack([high, low])
    _, vectors = np.linalg.eigh(np.cov(bed[:, :2] - origin[:2], rowvar=False))
    long_xy = vectors[:, -1]
    if np.dot(np.median(low[:, :2], axis=0) - np.median(high[:, :2], axis=0), long_xy) < 0:
        long_xy = -long_xy
    high_along = (high[:, :2] - origin[:2]) @ long_xy
    low_along = (low[:, :2] - origin[:2]) @ long_xy
    hc, hp, high_error = robust_floor(high[np.abs(high_along) <= 1800] if (np.abs(high_along) <= 1800).sum() >= 100 else high)
    lc, lp, low_error = robust_floor(low[np.abs(low_along) <= 1800] if (np.abs(low_along) <= 1800).sum() >= 100 else low)
    normal = np.r_[-hp[:2], 1.]
    normal /= np.linalg.norm(normal)
    origin[2] = hc[2] + (origin[:2] - hc[:2]) @ hp[:2] + hp[2]
    length = np.r_[long_xy, 0.]
    length -= normal * np.dot(length, normal)
    length /= np.linalg.norm(length)
    width = np.cross(normal, length)
    basis = np.column_stack([length, width, normal])
    hlocal, llocal, jlocal = ((p - origin) @ basis for p in (high, low, joint))
    step_height = float(origin[2] - (lc[2] + (origin[:2] - lc[:2]) @ lp[:2] + lp[2]))
    high_end = float(np.quantile(hlocal[:, 0], .995))
    low_start = float(np.quantile(llocal[:, 0], .005))
    bounds = np.quantile(np.vstack([hlocal[np.abs(hlocal[:, 0] - high_end) < 800],
                                       llocal[np.abs(llocal[:, 0] - low_start) < 800]])[:, 1], [.01, .99])
    # Joint semantic labels are still constrained by the actual deck junction.
    mask = ((jlocal[:, 1] >= bounds[0] - 100) & (jlocal[:, 1] <= bounds[1] + 100)
            & (jlocal[:, 2] >= -step_height - 100) & (jlocal[:, 2] <= 150)
            & (jlocal[:, 0] >= high_end - 300)
            & (jlocal[:, 0] <= max(high_end, low_start) + 1500))
    candidate = jlocal[mask]
    if len(candidate) < 100 or step_height < 80:
        raise ValueError('连接处点不足或高低板高度差不足 80 mm')
    return dict(origin=origin, basis=basis, high=hlocal, low=llocal, joint=candidate,
                high_end_mm=high_end, low_start_mm=low_start, step_height_mm=step_height,
                width_bounds_mm=bounds, high_plane_error_mm=high_error, low_plane_error_mm=low_error)


def normal_features(points, radius=100., neighbors=32):
    probe = points
    if len(probe) > 5000:
        probe = probe[np.linspace(0, len(probe) - 1, 5000, dtype=int)]
    distances, indices = cKDTree(points).query(probe, k=min(neighbors, len(points)), distance_upper_bound=radius)
    valid = np.isfinite(distances)
    padding = np.vstack([points, np.zeros((1, 3))])
    local = padding[indices]
    count = valid.sum(1)
    center = (local * valid[:, :, None]).sum(1) / np.maximum(count[:, None], 1)
    centered = (local - center[:, None]) * valid[:, :, None]
    covariance = np.einsum('nki,nkj->nij', centered, centered) / np.maximum(count[:, None, None], 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    good = ((count >= 8) & (eigenvalues[:, 1] > 1.) & (eigenvalues[:, 1] >= .02 * eigenvalues[:, 2])
            & (eigenvalues[:, 0] / np.maximum(eigenvalues.sum(1), 1e-12) < .08))
    normals = eigenvectors[good, :, 0]
    if len(normals) < 30:
        return dict(valid_normals=len(normals), valid_fraction=float(good.mean()), concentration=None,
                    riser_normal_fraction=None, top_normal_fraction=None)
    candidates = normals[np.linspace(0, len(normals) - 1, min(256, len(normals)), dtype=int)]
    counts = np.count_nonzero(np.abs(normals @ candidates.T) >= np.cos(np.deg2rad(20)), axis=0)
    dominant = candidates[counts.argmax()]
    return dict(valid_normals=len(normals), valid_fraction=float(good.mean()),
                concentration=float(counts.max() / len(normals)), dominant_normal=dominant.tolist(),
                riser_normal_fraction=float((np.abs(normals[:, 0]) >= np.cos(np.deg2rad(25))).mean()),
                top_normal_fraction=float((np.abs(normals[:, 2]) >= np.cos(np.deg2rad(25))).mean()))


def fit_riser(points):
    p = points.copy()
    center = np.median(p, axis=0)
    a = p - center
    keep = np.ones(len(p), dtype=bool)
    for _ in range(6):
        coef, _, rank, _ = np.linalg.lstsq(np.c_[a[keep, 1:], np.ones(keep.sum())], a[keep, 0], rcond=None)
        if rank < 3:
            raise ValueError('连接面有效宽度或高度不足')
        residual = a[:, 0] - a[:, 1:] @ coef[:2] - coef[2]
        keep = np.abs(residual) <= max(15., np.quantile(np.abs(residual), .7))
    normal = np.array([1., -coef[0], -coef[1]])
    normal /= np.linalg.norm(normal)
    signed = residual / np.sqrt(1 + np.sum(coef[:2] ** 2))
    return dict(center=center, coef=coef, normal=normal, residual=signed,
                angle_to_vertical_face_deg=float(np.degrees(np.arccos(abs(normal[0])))))


def outside_patches(points, distances, threshold=50.):
    outside = points[np.abs(distances) > threshold]
    if len(outside) < 10:
        return []
    pairs = cKDTree(outside).query_pairs(80., output_type='ndarray')
    if len(pairs):
        graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(outside), len(outside)))
        _, groups = connected_components(graph, directed=False)
    else:
        groups = np.arange(len(outside))
    result = []
    for label, count in zip(*np.unique(groups, return_counts=True)):
        if count < 10:
            continue
        group = outside[groups == label]
        lo, hi = np.quantile(group, [.05, .95], axis=0)
        span = hi - lo
        result.append(dict(points=int(count), length_mm=float(span[0]), width_mm=float(span[1]),
                           height_mm=float(span[2]), lower=lo.tolist(), upper=hi.tolist()))
    return sorted(result, key=lambda r: r['points'], reverse=True)


def measure_transition(xyz, labels, include_arrays=False):
    geometry = joint_geometry(xyz, labels)
    joint = voxel_points(geometry['joint'])
    middle = joint[(joint[:, 2] < -30) & (joint[:, 2] > -geometry['step_height_mm'] + 30)]
    if len(middle) < 50:
        raise ValueError('台阶中间高度区间可测点不足')
    face = fit_riser(middle)
    center, coef = face['center'], face['coef']
    all_residual = ((joint - center)[:, 0] - (joint - center)[:, 1:] @ coef[:2] - coef[2]) / np.sqrt(1 + np.sum(coef[:2] ** 2))
    patches = outside_patches(middle, face['residual'])
    lo, hi = np.quantile(joint, [.025, .975], axis=0)
    top_after = joint[(np.abs(joint[:, 2]) <= 30) & (joint[:, 0] > geometry['high_end_mm'] + 40)]
    top_span = np.ptp(top_after, axis=0) if len(top_after) else np.zeros(3)
    result = dict(points=int(len(geometry['joint'])), voxel_points=len(joint), middle_points=len(middle),
                  step_height_mm=geometry['step_height_mm'], high_end_mm=geometry['high_end_mm'],
                  low_start_mm=geometry['low_start_mm'], deck_gap_mm=geometry['low_start_mm'] - geometry['high_end_mm'],
                  projected_length_mm=float(hi[0] - lo[0]), projected_width_mm=float(hi[1] - lo[1]),
                  face_angle_deg=face['angle_to_vertical_face_deg'],
                  middle_residual_p90_mm=float(np.quantile(np.abs(face['residual']), .9)),
                  middle_residual_p95_mm=float(np.quantile(np.abs(face['residual']), .95)),
                  middle_residual_p99_mm=float(np.quantile(np.abs(face['residual']), .99)),
                  middle_plane_inlier_fraction=float((np.abs(face['residual']) <= 30).mean()),
                  all_residual_p95_mm=float(np.quantile(np.abs(all_residual), .95)),
                  outside_patch_max_length_mm=max((p['length_mm'] for p in patches), default=0),
                  outside_patch_max_width_mm=max((p['width_mm'] for p in patches), default=0),
                  outside_patches=patches, top_after_points=len(top_after),
                  top_after_length_mm=float(top_span[0]), top_after_width_mm=float(top_span[1]),
                  high_plane_error_mm=geometry['high_plane_error_mm'], low_plane_error_mm=geometry['low_plane_error_mm'],
                  normals=normal_features(joint), middle_normals=normal_features(middle))
    if include_arrays:
        result.update(geometry=geometry, voxel_joint=joint, middle=middle, face=face, all_residual=all_residual)
    return result
