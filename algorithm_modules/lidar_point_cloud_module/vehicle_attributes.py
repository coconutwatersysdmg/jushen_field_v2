"""Read-only truck attributes from the same complete XYZ/labels used for corners."""
from __future__ import annotations
import numpy as np

from .attribute_detectors.front_board_detector import classify_front_board
from .attribute_detectors.support_detector import detect_support


def classify_vehicle_attributes(xyz, labels):
    xyz = np.asarray(xyz, dtype=np.float64)
    labels = np.asarray(labels)
    if (xyz.ndim != 2 or xyz.shape[1] != 3 or not len(xyz)
            or labels.shape != (len(xyz),) or not np.isfinite(xyz).all()
            or not np.isin(labels, range(5)).all()):
        raise ValueError('车辆属性需要匹配的有限XYZ和标签0～4，单位为毫米')
    counts = {str(k): int(np.count_nonzero(labels == k)) for k in range(5)}
    has_high, has_low = counts['2'] > 0, counts['3'] > 0
    board_type = ('high_low_board' if has_high and has_low else
                  'single_board' if has_high and not has_low else 'unknown')
    front = classify_front_board(xyz, labels)
    if has_high and not has_low and counts['4']==0:
        support = dict(category='not_applicable',has_temporary_support=None,requires_review=False,
                       reason='单板不判断高低板连接处临时支撑物')
    else:
        support = detect_support(xyz, labels)
    return dict(board_type=board_type, board_type_source='segmentation_labels_2_3',
                is_high_low_board=True if board_type == 'high_low_board' else
                                  False if board_type == 'single_board' else None,
                segmented_board_count=int(has_high) + int(has_low), label_counts=counts,
                has_front_board=front['has_front_board'],
                has_temporary_support=support['has_temporary_support'],
                front_board=front, temporary_support=support,
                requires_review=bool(board_type == 'unknown' or front['requires_review'] or support['requires_review']),
                source='five_label_pointnet_and_user_geometry_detectors')


def support_geometry_report(detection):
    """Adapt the supplied classifier without inventing absent/present evidence."""
    category = detection['category']
    return dict(method='user_label4_geometry_detector',
                decision=category if category in ('present', 'absent') else 'unknown',
                reason=detection['reason'], requires_review=detection['requires_review'],
                has_temporary_support=detection['has_temporary_support'],
                candidate_labels=[4], detector_result=detection,
                diagnostic_only=True, merge_recommended=category == 'present', merge_applied=False,
                support_end_u_mm=None)
