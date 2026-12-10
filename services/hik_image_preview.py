"""Decode a bound camera image independently of inference or calibration."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from PySide6.QtCore import QObject, Qt, Signal
from PySide6.QtGui import QImage, QTransform

from services.camera_pose_runtime import IMAGE_SUFFIXES, image_signature


def _display_bytes(pixels):
    import numpy as np

    if pixels.dtype == np.uint8:
        return pixels
    # Cameras can write 10- or 12-bit intensities into a 16-bit TIFF.
    # Sample for display contrast, retaining every pixel in the returned image.
    sample = pixels[::8, ::8]
    finite = sample[np.isfinite(sample)]
    if not finite.size:
        return np.zeros(pixels.shape, dtype=np.uint8)
    low, high = np.percentile(finite, [0.5, 99.5])
    if low == high:
        low, high = finite.min(), finite.max()
    if low == high:
        if np.issubdtype(pixels.dtype, np.integer):
            limits = np.iinfo(pixels.dtype)
            low, high = limits.min, limits.max
        else:
            low, high = 0, max(1, float(high))
    values = (pixels.astype(np.float32) - float(low)) * (255.0 / (float(high) - float(low)))
    return np.nan_to_num(values, copy=False).clip(0, 255).astype(np.uint8)


def read_intensity_preview(path, signature):
    import cv2
    import numpy as np

    path = Path(path)
    if image_signature(path) != signature:
        return QImage()
    flags = cv2.IMREAD_UNCHANGED if path.suffix.lower() in {'.tif', '.tiff'} else cv2.IMREAD_COLOR
    pixels = cv2.imdecode(np.fromfile(path, dtype=np.uint8), flags)
    if pixels is None or image_signature(path) != signature:
        return QImage()
    pixels = _display_bytes(pixels)
    if pixels.ndim == 2:
        image_format = QImage.Format.Format_Grayscale8
    elif pixels.ndim == 3 and pixels.shape[2] in (3, 4):
        convert = cv2.COLOR_BGRA2RGB if pixels.shape[2] == 4 else cv2.COLOR_BGR2RGB
        pixels = cv2.cvtColor(pixels, convert)
        image_format = QImage.Format.Format_RGB888
    else:
        return QImage()
    h, w = pixels.shape[:2]
    return QImage(pixels.data, w, h, pixels.strides[0], image_format).copy()


def read_mech_preview(path, signature):
    image = read_intensity_preview(path, signature)
    if image.width() > image.height():
        image = image.transformed(QTransform().rotate(90))
    if image.height() > 1000:
        image = image.scaledToHeight(1000, Qt.TransformationMode.SmoothTransformation)
    return image


class CameraImagePreview(QObject):
    ready = Signal(str, object, QImage)
    failed = Signal(str, object, str)

    def __init__(self, parent, reader=read_intensity_preview):
        super().__init__(parent)
        self._reader = reader
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera-preview')
        self._pending = {}

    def submit(self, name, key, path, signature):
        previous = self._pending.pop(name, None)
        if previous is not None:
            previous.cancel()
        if Path(path).suffix.lower() not in IMAGE_SUFFIXES:
            return
        future = self._pool.submit(self._reader, path, signature)
        self._pending[name] = future

        def done(result):
            if result.cancelled():
                return
            try:
                image = result.result()
            except Exception as exc:
                self.failed.emit(name, key, str(exc))
                return
            if not image.isNull():
                self.ready.emit(name, key, image)
            else:
                self.failed.emit(name, key, '照片无法解码')
        future.add_done_callback(done)

    def clear(self):
        for future in self._pending.values():
            future.cancel()
        self._pending.clear()

    def shutdown(self):
        self.clear()
        self._pool.shutdown(wait=True, cancel_futures=True)


HikImagePreview = CameraImagePreview
