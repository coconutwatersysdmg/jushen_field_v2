import json
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from services.axis_settings import AxisAddress, default_axis_settings, load_axis_settings, save_axis_settings


class AxisSettingsTests(unittest.TestCase):
    def test_defaults_and_custom_settings_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "plc.json"
            initial = load_axis_settings(path)
            self.assertEqual(initial.interval_ms, 200)
            self.assertEqual(initial.axes, tuple(AxisAddress(200, offset, "REAL") for offset in (320, 324, 328, 332)))
            custom = replace(initial, host="127.0.0.1", interval_ms=500,
                             axes=(*initial.axes[:3], AxisAddress(20, 44, "LREAL")))
            save_axis_settings(custom, path)
            self.assertEqual(load_axis_settings(path), custom)

    def test_only_unversioned_field_default_mapping_is_upgraded(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "plc.json"
            for kind in ("REAL", "DINT"):
                original = replace(default_axis_settings(), interval_ms=500,
                                   axes=tuple(AxisAddress(18, offset, kind) for offset in (8, 12, 16, 20)))
                save_axis_settings(original, path)
                self.assertEqual(load_axis_settings(path), original)
                legacy = json.loads(path.read_text(encoding="utf-8"))
                del legacy["version"]
                path.write_text(json.dumps(legacy), encoding="utf-8")
                self.assertEqual(load_axis_settings(path), replace(original, axes=default_axis_settings().axes))
                legacy["axes"]["R"]["offset"] = 76
                path.write_text(json.dumps(legacy), encoding="utf-8")
                self.assertEqual(load_axis_settings(path).axes, (*original.axes[:3], AxisAddress(18, 76, kind)))

    def test_corrupt_address_is_reported_without_replacing_it(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "plc.json"
            save_axis_settings(default_axis_settings(), path)
            config = json.loads(path.read_text(encoding="utf-8"))
            config["axes"]["X"]["offset"] = -1
            original = json.dumps(config)
            path.write_text(original, encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "字节偏移"):
                load_axis_settings(path)
            self.assertEqual(path.read_text(encoding="utf-8"), original)
