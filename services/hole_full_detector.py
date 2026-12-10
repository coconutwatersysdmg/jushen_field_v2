"""整图双孔检测：交付版 best.pt（类别 0=hole，只接受原始横图朝向）。

旧 holes.pt 是横条局部裁剪、五类别模型；交付的新权重是整图单类别模型，
实测只在原始横图（宽>高）上检出双孔，旋转成竖图后检出为 0。因此这里单独
封装：横图整图推理 -> 两个上下排列的 hole 框 -> 映射成软件约定的竖图坐标
hole_L/hole_R 与中点，输出与 field pipeline 的 measure_holes 同构的 prediction。

坐标约定（已用真实托盘图 + cv2 实测验证）：
  横图框 (x1,y1,x2,y2)，横图高 H  ->  竖图框 (H-1-y2, x1, H-1-y1, x2)
  横图里 y 小的框（上方）-> 竖图 x 大的框 -> hole_R
  横图里 y 大的框（下方）-> 竖图 x 小的框 -> hole_L
"""
from pathlib import Path
from functools import lru_cache
import hashlib
import os
import tempfile
from PIL import Image, ImageOps
from threading import RLock

ROOT = Path(__file__).resolve().parents[1]
WEIGHTS = ROOT / 'algorithm_modules' / 'pallet_vision_module' / 'weights' / 'holes_full_best.pt'
DELIVERY_SHA256 = '7b59a64e2ae9b870a541dd80461cb9cdd7f011d7a56b1063662a6b428b8a39a8'
DELIVERY_NAME = 'best.pt（托盘右侧双孔）'
IMGSZ, CONF, IOU = 1280, 0.25, 0.7

_model = None
_model_version = None
_lock = RLock()


@lru_cache(maxsize=4)
def _weight_digest(path, size, mtime_ns):
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    after = path.stat()
    if (after.st_size, after.st_mtime_ns) != (size, mtime_ns):
        raise OSError('读取期间整图双孔模型已被替换')
    return digest


def configured_model_name():
    try:
        info = WEIGHTS.stat()
        digest = _weight_digest(WEIGHTS, info.st_size, info.st_mtime_ns)
    except FileNotFoundError:
        return f'{WEIGHTS.name}（文件缺失）'
    except OSError:
        return f'{WEIGHTS.name}（暂不可读）'
    return DELIVERY_NAME if digest == DELIVERY_SHA256 else WEIGHTS.name


def result_model_name(prediction):
    if not prediction:
        return '---'
    if not isinstance(prediction, dict):
        return '未记录模型'
    name, digest = prediction.get('model_file'), prediction.get('model_sha256')
    if digest == DELIVERY_SHA256:
        return DELIVERY_NAME
    if name:
        return str(name)
    method = prediction.get('method')
    if method in ('full_image_two_holes', 'full_image_two_holes_horizontal'):
        return WEIGHTS.name
    if method == 'holes_only_overlapping_tiles_lowest_unambiguous_pair':
        return 'holes.pt'
    return '未记录模型'


def _load():
    global _model, _model_version
    with _lock:
        if not WEIGHTS.is_file():
            raise FileNotFoundError(f'整图双孔模型缺失：{WEIGHTS}')
        info = WEIGHTS.stat()
        version = (WEIGHTS, info.st_size, info.st_mtime_ns)
        if _model is None or _model_version != version:
            os.environ.setdefault('YOLO_CONFIG_DIR', str(Path(tempfile.gettempdir()) / 'pallet_holes_config'))
            from ultralytics import YOLO
            digest = _weight_digest(*version)
            candidate = YOLO(str(WEIGHTS))
            if candidate.names != {0: 'hole'}:
                raise ValueError(f'整图双孔模型应只有类别 0 = hole，实际类别为 {candidate.names}')
            loaded = WEIGHTS.stat()
            if (loaded.st_size, loaded.st_mtime_ns) != version[1:]:
                raise OSError('加载期间整图双孔模型已被替换，请重新识别')
            _model = candidate, digest
            _model_version = version
        return _model


def _mid(box):
    return [(box[0] + box[2]) / 2, (box[1] + box[3]) / 2]


def _to_upright(box, horizontal_height):
    """横图框 -> 竖图框（顺时针转正 90 度后的像素坐标）。"""
    x1, y1, x2, y2 = box[:4]
    H = horizontal_height
    return [H - 1 - y2, x1, H - 1 - y1, x2]


def _failure(reason):
    return dict(task='center', success=False, status='failed', unit='px',
                pallet_box=None, center_x=None, center_y=None, hole_L=None, hole_R=None,
                confidence=None, failure_reason=reason, method='full_image_two_holes')


def detect_holes(horizontal_rgb):
    """输入原始横图 RGB（Image 或 ndarray），返回竖图坐标的 center prediction。"""
    image = horizontal_rgb if isinstance(horizontal_rgb, Image.Image) else Image.fromarray(horizontal_rgb)
    image = ImageOps.exif_transpose(image).convert('RGB')
    if image.width <= image.height:
        raise ValueError('整图双孔模型需要原始横图（宽>高）；收到竖图，拒绝猜测旋转')
    model, digest = _load()
    result = model.predict(image, imgsz=IMGSZ, conf=CONF, iou=IOU, verbose=False)[0]
    boxes = [b for b in result.boxes.data.tolist() if int(b[5]) == 0]
    if len(boxes) != 2:
        return dict(_failure(f'整图双孔检测需要恰好 2 个孔框，实际 {len(boxes)} 个'),
                    model_file=WEIGHTS.name, model_sha256=digest)
    # 横图里按 y 排序：上方框 -> 竖图右孔(hole_R)，下方框 -> 竖图左孔(hole_L)
    boxes.sort(key=lambda b: b[1])
    upper, lower = boxes
    H = image.height
    right_box = _to_upright(upper, H)
    left_box = _to_upright(lower, H)
    left_center, right_center = _mid(left_box), _mid(right_box)
    return dict(
        task='center', success=True, status='success', unit='px', failure_reason=None,
        model_file=WEIGHTS.name, model_sha256=digest,
        pallet_box=None,
        hole_L=dict(box=left_box, center=left_center, confidence=float(lower[4])),
        hole_R=dict(box=right_box, center=right_center, confidence=float(upper[4])),
        center_x=(left_center[0] + right_center[0]) / 2,
        center_y=(left_center[1] + right_center[1]) / 2,
        confidence=min(float(lower[4]), float(upper[4])),
        method='full_image_two_holes_horizontal',
    )
