"""精修原有孔框的两条内侧边。木支撑仅用于内部取证，不新增检测对象或画线。"""
import cv2
import numpy as np


def _review(reason, **details):
    return dict(status='review', reason=reason, **details)


def _support_candidates(patch, pallet_width):
    """候选必须连续呈木质颜色，且两侧孔内都比支撑暗。"""
    rgb = np.median(patch, axis=0)
    brightness = rgb.mean(axis=1)
    brown_fraction = ((patch[:, :, 0] - patch[:, :, 1] > 8)
                      & (patch[:, :, 1] - patch[:, :, 2] > 5)
                      & (patch[:, :, 0] > 35)).mean(axis=0)
    candidates = []
    start = None
    for index, present in enumerate(list(brown_fraction > .75) + [False]):
        if present and start is None:
            start = index
        elif not present and start is not None:
            if .012 * pallet_width <= index - start <= .11 * pallet_width:
                middle = np.median(brightness[start:index])
                left = np.median(brightness[max(0, start - 15):max(1, start - 3)])
                right = np.median(brightness[min(len(brightness) - 1, index + 3):
                                             min(len(brightness), index + 15)])
                if min(middle - left, middle - right) > 8:
                    candidates.append((start, index))
            start = None
    return candidates


def _fit_edges(patch, origin_x, origin_y, candidate):
    """多行独立取边，再验证一致性，避免把单行木纹当成孔边。"""
    start, end = candidate
    gray = cv2.GaussianBlur(patch.mean(axis=2), (3, 1), .7)
    gradient = np.diff(gray, axis=1)
    left_points, right_points, rows = [], [], []
    for index, row in enumerate(gradient):
        low, high = max(0, start - 7), min(len(row), start + 7)
        right_low, right_high = max(0, end - 7), min(len(row), end + 7)
        if low >= high or right_low >= right_high:
            continue
        left_x = low + int(np.argmax(row[low:high]))
        right_x = right_low + int(np.argmin(row[right_low:right_high]))
        if row[left_x] > 2 and row[right_x] < -2:
            left_points.append(origin_x + left_x + .5)
            right_points.append(origin_x + right_x + .5)
            rows.append(origin_y + index)
    if len(rows) < max(2, .7 * patch.shape[0]):
        return None, '孔内侧边界的跨行证据不足'
    rows = np.asarray(rows)
    left_fit = np.polyfit(rows, left_points, 1)
    right_fit = np.polyfit(rows, right_points, 1)
    residual = max(np.percentile(np.abs(np.polyval(left_fit, rows) - left_points), 90),
                   np.percentile(np.abs(np.polyval(right_fit, rows) - right_points), 90))
    if residual > 2.5:
        return None, '孔内侧边界不稳定，不能可靠精修'
    return (left_fit, right_fit, float(residual), len(rows)), None


def refine(image, left, right, pallet):
    """返回原孔框的新内侧X坐标；不修改类别、不填固定偏移、不生成木棍框。"""
    values = np.asarray([*left, *right, *pallet], dtype=float)
    if not np.all(np.isfinite(values)):
        return _review('检测框坐标无效')
    pallet_width = pallet[2] - pallet[0]
    common_top, common_bottom = max(left[1], right[1]), min(left[3], right[3])
    height = common_bottom - common_top
    if pallet_width <= 0 or height < 10:
        return _review('双孔公共高度不足')
    y0, y1 = int(common_top + .2 * height), int(common_bottom - .2 * height)
    center_x = (left[2] + right[0]) / 2
    x0, x1 = max(0, int(center_x - .11 * pallet_width)), min(image.width, int(center_x + .11 * pallet_width))
    pixels = np.asarray(image.convert('RGB'), dtype=np.float32)
    patch = pixels[max(0, y0):min(image.height, y1), x0:x1]
    if patch.shape[0] < 2 or patch.shape[1] < 3:
        return _review('孔内侧测量区域不足')
    candidates = _support_candidates(patch, pallet_width)
    if len(candidates) != 1:
        return _review('没有唯一的孔内侧边界证据', candidates=len(candidates))
    fitted, reason = _fit_edges(patch, x0, max(0, y0), candidates[0])
    if reason:
        return _review(reason)
    left_fit, right_fit, residual, count = fitted
    # 水平矩形的内侧取实际拟合边在孔高度中部的位置，保持原孔框表示方式。
    middle_y = (common_top + common_bottom) / 2
    left_inner = float(np.polyval(left_fit, middle_y))
    right_inner = float(np.polyval(right_fit, middle_y))
    if max(abs(left_inner - left[2]), abs(right_inner - right[0])) > .06 * pallet_width:
        return _review('检测框与图像证据差异过大')
    if not left[0] < left_inner < right_inner < right[2]:
        return _review('精修后的双孔边界关系不合理')
    return dict(status='verified_wood', left_inner_x=left_inner,
                right_inner_x=right_inner, fit_residual_px=residual,
                rows_used=count, reason=None, scope='original_hole_boxes_inner_edges')
