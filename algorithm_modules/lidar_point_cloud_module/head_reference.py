"""Conditional head-line correction, relative to the measured near-side axis.

Retain the existing fit exactly inside the permitted interval. Outside it,
search both orientation and position from the same measured edge candidates.
"""
from __future__ import annotations

import numpy as np


def conditional_head_refit(points, original_line, *, distance_mm=30., angle_limit_deg=3.):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    original = np.asarray(original_line, dtype=float).reshape(3)
    limit, threshold = float(angle_limit_deg), float(distance_mm)
    if not np.isfinite(limit) or not 0 < limit < 90:
        raise ValueError('Head angle limit must be finite and between 0 and 90 degrees')
    if not np.isfinite(threshold) or threshold <= 0:
        raise ValueError('Head line distance must be positive and finite')
    if not np.isfinite(original).all() or np.linalg.norm(original[:2]) == 0:
        raise ValueError('Expected a finite nondegenerate original line')
    if not np.isfinite(points).all():
        raise ValueError('Expected finite head edge candidates')
    canonical = original if original[0] >= 0 else -original
    angle = float(np.degrees(np.arctan2(canonical[1], canonical[0])))
    report = dict(angle_limit_deg=limit, original_angle_deg=angle,
                  angle_reference='normal_relative_to_measured_near_longitudinal_axis',
                  original_line_uv=original.tolist(), refit_applied=False,
                  requires_review=False, candidates=len(points))
    if abs(angle) <= limit + 1e-9:
        report.update(status='original_fit_retained', selected_angle_deg=angle)
        return original.copy(), report

    best, best_score = None, None
    # This is the reviewed 241-angle maximum-consensus search. Do not rotate
    # the old line about its intercept or change the edge candidate selection.
    for trial in np.linspace(-limit, limit, 241):
        a, b = np.cos(np.deg2rad(trial)), np.sin(np.deg2rad(trial))
        values = points @ np.array([a, b])
        ordered = np.sort(values)
        left = 0
        for right in range(len(values)):
            while ordered[right] - ordered[left] > 2 * threshold:
                left += 1
            if right - left + 1 < 2:
                continue
            center = .5 * (ordered[right] + ordered[left])
            line = np.array([a, b, -center])
            distances = np.abs(points @ line[:2] + line[2]) / np.linalg.norm(line[:2])
            inside = distances <= threshold + 1e-9
            count = int(inside.sum())
            if count < 2 or np.ptp(points[inside, 1]) <= 1e-9:
                continue
            score = (count, float(np.ptp(points[inside, 1])),
                     -float(np.mean(distances[inside] ** 2)), -abs(trial))
            if best_score is None or score > best_score:
                best, best_score = line, score
    if best is None:
        report.update(status='no_supported_bounded_head_line', requires_review=True)
        return None, report
    report.update(status='outside_limit_refitted', refit_applied=True,
                  selected_angle_deg=float(np.degrees(np.arctan2(best[1], best[0]))),
                  selected_line_uv=best.tolist(), support_points=best_score[0],
                  method='bounded_max_consensus_orientation_search', angle_samples=241)
    return best, report
