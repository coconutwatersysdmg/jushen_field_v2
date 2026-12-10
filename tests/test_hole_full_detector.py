"""离线校验整图双孔模型的坐标映射与调用约定（不依赖本机是否装 ultralytics）。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import services.hole_full_detector as detector


class FakeResult:
    def __init__(self, boxes):
        self.boxes = SimpleNamespace(data=SimpleNamespace(tolist=lambda: boxes))


class HoleFullDetectorTests(unittest.TestCase):
    H = 1500  # 横图高度

    def _run(self, boxes):
        fake = SimpleNamespace(predict=lambda image, **kw: [FakeResult(boxes)])
        with patch.object(detector, '_load', return_value=(fake, detector.DELIVERY_SHA256)), \
             patch.object(detector, 'WEIGHTS', Path('x.pt')):
            return detector.detect_holes(Image.new('RGB', (2000, self.H)))

    def test_two_horizontal_boxes_map_to_upright_left_right_holes(self):
        # 横图里上下两个孔框（x 相同），按交付说明按 y 排序
        upper = [1747, 395, 1798, 741, 0.89, 0.0]   # y 小 -> 竖图右孔
        lower = [1749, 766, 1798, 1123, 0.95, 0.0]  # y 大 -> 竖图左孔
        r = self._run([upper, lower])
        self.assertTrue(r['success'])
        self.assertEqual((r['model_file'], r['model_sha256']), ('x.pt', detector.DELIVERY_SHA256))
        self.assertEqual(detector.result_model_name(r), detector.DELIVERY_NAME)
        self.assertEqual(r['method'], 'full_image_two_holes_horizontal')
        # 竖图映射: (H-1-y2, x1, H-1-y1, x2)
        self.assertAlmostEqual(r['hole_R']['box'][0], self.H - 1 - 741)
        self.assertAlmostEqual(r['hole_L']['box'][0], self.H - 1 - 1123)
        self.assertLess(r['hole_L']['center'][0], r['hole_R']['center'][0])
        self.assertGreater(r['hole_L']['center'][1], 1500)  # 托盘在竖图下方
        self.assertAlmostEqual(r['center_x'], (554.43 + 931.10) / 2, delta=2)
        self.assertAlmostEqual(r['confidence'], 0.89)

    def test_predict_uses_delivery_params(self):
        seen = {}
        def predict(image, **kw):
            seen.update(kw)
            return [FakeResult([[1, 2, 3, 4, 0.9, 0], [5, 6, 7, 8, 0.9, 0]])]
        fake = SimpleNamespace(predict=predict)
        with patch.object(detector, '_load', return_value=(fake, detector.DELIVERY_SHA256)), \
             patch.object(detector, 'WEIGHTS', Path('x.pt')):
            detector.detect_holes(Image.new('RGB', (2000, self.H)))
        self.assertEqual(seen['imgsz'], 1280)
        self.assertEqual(seen['conf'], 0.25)
        self.assertEqual(seen['iou'], 0.7)

    def test_single_or_extra_box_rejected(self):
        for boxes in ([[1, 2, 3, 4, 0.9, 0]],
                      [[1, 2, 3, 4, 0.9, 0], [5, 6, 7, 8, 0.9, 0], [9, 10, 11, 12, 0.9, 0]]):
            r = self._run(boxes)
            self.assertFalse(r['success'])
            self.assertIsNone(r['center_x'])
            self.assertIn('2 个孔框', r['failure_reason'])

    def test_non_hole_class_ignored(self):
        boxes = [[1747, 395, 1798, 741, 0.9, 0], [1749, 766, 1798, 1123, 0.9, 0],
                 [10, 10, 40, 40, 0.9, 1]]  # class 1 应被忽略
        r = self._run(boxes)
        self.assertTrue(r['success'])

    def test_portrait_input_rejected(self):
        with patch.object(detector, 'WEIGHTS', Path('x.pt')):
            with self.assertRaises(ValueError):
                detector.detect_holes(Image.new('RGB', (self.H, 2000)))

    def test_weights_match_delivery_hash(self):
        import hashlib
        p = detector.WEIGHTS
        self.assertTrue(p.is_file(), p)
        self.assertEqual(hashlib.sha256(p.read_bytes()).hexdigest(),
                         '7b59a64e2ae9b870a541dd80461cb9cdd7f011d7a56b1063662a6b428b8a39a8')

    def test_historical_result_uses_recorded_method_or_unknown_model(self):
        old_method = {'method': 'holes_only_overlapping_tiles_lowest_unambiguous_pair'}
        self.assertEqual(detector.result_model_name(old_method), 'holes.pt')
        self.assertEqual(detector.result_model_name({'success': False}), '未记录模型')
        self.assertEqual(detector.result_model_name({}), '---')


if __name__ == '__main__':
    unittest.main()
