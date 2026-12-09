import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

from lidar.records import capture_time_from_name
from services.radar_archive import RadarArchive


class RadarArchiveTest(unittest.TestCase):
    def test_itl_conversion_round_receipt_and_late_sibling(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            share = root/'share'
            share.mkdir()
            src = share/'LaserData-2026-12-09-23-59-59.itl'
            frame = bytearray(2980)
            frame[:8] = bytes.fromhex('0202020200000b9b')
            frame[8:24] = b'sSN LMDscandata '
            frame[64:69] = b'DIST1'
            struct.pack_into('>ffiHH', frame, 69, 1., 0., 0, 12500, 1441)
            src.write_bytes(frame)
            (share/'other.json').write_text('{}')
            db = Mock()
            db.fetch.side_effect = lambda table, **kw: (
                [dict(vehicle_serial=128,start_time='2026-12-09 23:59:59')] if table=='vehicle_run' else [])
            archive = RadarArchive(db, root/'data', root/'legacy', Mock(), Mock())
            archive.register('event',dict(vehicle_cycle_id=72, received_at='2026-12-10'),src,share)
            receipt = next(archive.journal.glob('*.json'))
            archive._sync(receipt, json.loads(receipt.read_text(encoding='utf-8')))
            directory = root/'data'/'2026_12_09+128'/'radar'
            pcd = directory/'pcd'/src.with_suffix('.pcd').name
            self.assertIn(b'POINTS 1441', pcd.read_bytes()[:180])
            archive.ready.assert_called_once_with(str(pcd), ('event','2026-12-10',72))
            src.with_suffix('.json').write_text('metadata')
            archive.pause()
            archive._sync(receipt, json.loads(receipt.read_text(encoding='utf-8')))
            self.assertFalse((directory/'source'/src.with_suffix('.json').name).exists())
            archive.resume()
            archive._sync(receipt, json.loads(receipt.read_text(encoding='utf-8')))
            self.assertTrue((directory/'source'/src.with_suffix('.json').name).is_file())
            self.assertFalse((directory/'source'/'other.json').exists())
            self.assertEqual(db.sync_capture_archive.call_args.kwargs['archive_status'], 'complete')
            self.assertEqual(len(db.sync_capture_archive.call_args.kwargs['files']), 2)

    def test_unknown_device_timestamp_is_missing_and_fraction_preserved(self):
        self.assertIsNone(capture_time_from_name('temporary.pcd'))
        self.assertEqual(capture_time_from_name('radar_20261209_093012_345.pcd').microsecond,345000)
