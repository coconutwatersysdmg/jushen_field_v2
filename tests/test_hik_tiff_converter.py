"""海康 intensity TIFF→JPG：只换编码、尺寸与 Depth 一致、失败回退。"""
import os
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from services import hik_tiff_converter as conv


def _make_images(folder, rgb_size=(16, 24), depth_size=None, *, depth_kind='tiff'):
    """造一对同 stamp 的 intensity / Depth，尺寸可分别指定。"""
    import cv2
    import numpy as np
    folder = Path(folder)
    ins = folder / 'intensity'
    dep = folder / 'Depth'
    ins.mkdir(parents=True, exist_ok=True)
    dep.mkdir(parents=True, exist_ok=True)
    rgb = np.zeros((rgb_size[0], rgb_size[1], 3), dtype=np.uint8)
    rgb[:, :, 1] = 200
    rgb_path = ins / 'cap_20261210_120000_111.tiff'
    ok, buf = cv2.imencode('.tiff', rgb)
    assert ok
    rgb_path.write_bytes(buf.tobytes())
    h, w = depth_size or rgb_size
    depth = np.full((h, w), 1500, dtype=np.uint16)
    suffix = '.tiff' if depth_kind == 'tiff' else '.png'
    depth_path = dep / ('cap_20261210_120000_099' + suffix)
    ok, buf = cv2.imencode(suffix, depth)
    assert ok
    depth_path.write_bytes(buf.tobytes())
    return rgb_path, depth_path


class HikTiffConverterTests(unittest.TestCase):
    def test_convert_keeps_size_and_matches_depth(self):
        with TemporaryDirectory() as tmp:
            rgb, depth = _make_images(tmp)
            jpg = conv.convert_intensity_tiff_to_jpg(rgb, depth)
            self.assertEqual(jpg, rgb.with_suffix('.jpg'))
            self.assertTrue(jpg.is_file())
            self.assertEqual(conv._image_size(rgb, color=True), (16, 24))
            self.assertEqual(conv._image_size(jpg, color=True), (16, 24))
            self.assertEqual(conv._image_size(depth, color=False), (16, 24))

    def test_pixel_content_survives_conversion(self):
        """像素内容与位置保持：绿通道区域不移位（JPG 有损，留容差）。"""
        import cv2
        import numpy as np
        with TemporaryDirectory() as tmp:
            rgb, _ = _make_images(tmp)
            jpg = conv.convert_intensity_tiff_to_jpg(rgb)
            before = cv2.imdecode(np.fromfile(rgb, dtype=np.uint8), cv2.IMREAD_COLOR)
            after = cv2.imdecode(np.fromfile(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(before.shape, after.shape)
            self.assertLess(np.abs(before.astype(int) - after.astype(int)).mean(), 12)

    def test_size_mismatch_rejects_conversion(self):
        with TemporaryDirectory() as tmp:
            rgb, depth = _make_images(tmp, rgb_size=(16, 24), depth_size=(8, 12))
            with self.assertRaises(ValueError):
                conv.convert_intensity_tiff_to_jpg(rgb, depth)
            self.assertFalse(rgb.with_suffix('.jpg').exists())

    def test_missing_source_raises(self):
        with TemporaryDirectory() as tmp:
            with self.assertRaises(FileNotFoundError):
                conv.convert_intensity_tiff_to_jpg(Path(tmp) / 'nope.tiff')

    def test_idempotent_reuses_valid_jpg(self):
        with TemporaryDirectory() as tmp:
            rgb, depth = _make_images(tmp)
            jpg = conv.convert_intensity_tiff_to_jpg(rgb, depth)
            mtime = jpg.stat().st_mtime_ns
            again = conv.convert_intensity_tiff_to_jpg(rgb, depth)
            self.assertEqual(again, jpg)
            self.assertEqual(jpg.stat().st_mtime_ns, mtime)

    def test_corrupt_jpg_is_regenerated(self):
        with TemporaryDirectory() as tmp:
            rgb, depth = _make_images(tmp)
            jpg = rgb.with_suffix('.jpg')
            jpg.write_bytes(b'not a jpeg')
            conv.convert_intensity_tiff_to_jpg(rgb, depth)
            self.assertEqual(conv._image_size(jpg, color=True), (16, 24))

    def test_group_convert_skips_failed_pair_and_keeps_others(self):
        """一组两张 intensity，一张深度不匹配失败，另一张仍转换成功。"""
        import cv2
        import numpy as np
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            dest = root / 'dest'
            ins = dest / '20261210' / 'intensity'
            dep = dest / '20261210' / 'Depth'
            ins.mkdir(parents=True)
            dep.mkdir(parents=True)
            for name, size in (('a_20261210_120000_111.tiff', (16, 24)),
                               ('b_20261210_120001_222.tiff', (8, 12))):
                img = np.zeros((size[0], size[1], 3), dtype=np.uint8)
                ok, buf = cv2.imencode('.tiff', img)
                assert ok
                (ins / name).write_bytes(buf.tobytes())
            dm = np.zeros((16, 24), dtype=np.uint16)
            ok, buf = cv2.imencode('.tiff', dm)
            assert ok
            (dep / 'd_20261210_120000_099.tiff').write_bytes(buf.tobytes())
            group = dict(
                intensity=[str(root / 'src' / '20261210' / 'intensity' / 'a_20261210_120000_111.tiff'),
                           str(root / 'src' / '20261210' / 'intensity' / 'b_20261210_120001_222.tiff')],
                depth=[str(root / 'src' / '20261210' / 'Depth' / 'd_20261210_120000_099.tiff')])
            converted = conv.convert_group(group, root=root / 'src', dest=dest)
            self.assertEqual(len(converted), 1)
            self.assertTrue(any('a_' in Path(v).name for v in converted.values()))


if __name__ == '__main__':
    unittest.main()
