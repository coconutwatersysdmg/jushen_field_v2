"""Offline checks: an unresolved earlier debt must not cascade into later pallets.

The pick ledger used to turn every new RGB into review whenever any debt was
outstanding, so one failed pick poisoned every following pallet.  These tests
drive the real session/submit/observe flow against a temporary SQLite ledger
and stub only the SMB receipt helpers (no network, no real share).
"""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from services.mech_pick_queue import MechPickQueue

STAMP = '20261210_100000_001'
REL = '2026-12-10/cam-color/rgb_image_' + STAMP + '.jpg'


class MechDebtChainTests(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.stage = Path(self.tmp.name) / 'stage'
        self.stage.mkdir()
        self.queue = MechPickQueue(self.stage, r'\\10.11.207.111\深度学习图片采集')
        self.queue.begin_session()

    def tearDown(self):
        try:
            self.queue.end_session()
        finally:
            self.tmp.cleanup()

    def _baseline(self):
        """First inventory: establish indexed=1, ready=1 with no photos yet."""
        token = self.queue.scan_token()
        self.queue.observe(token, {}, full=True)

    def _pick(self, key, seq=2, photos=None):
        self.queue.submit(key, 7, seq)
        token = self.queue.scan_token()
        with patch('scripts.camera_sync_core.mech_image_is_owned', return_value=False), \
             patch('scripts.camera_sync_core.reserve_indexed_mech_image', return_value=True):
            self.queue.observe(token, photos if photos is not None else {REL: STAMP})
        return [row for row in self.queue.status(7) if row['key'] == key][0]

    def test_outstanding_debt_no_longer_poisons_following_pallet(self):
        """Regression: one unresolved debt must not force the next pick into review."""
        self.queue.vehicle_start(7)
        self._baseline()
        # An unresolved earlier event carrying debt (the seed of the old chain).
        self.queue.import_review('old-key', 7, 0, '人工核对', outstanding=True)

        second = self._pick('k2', seq=2)

        self.assertEqual(second['state'], 'preview')
        self.assertEqual(second['rgb'], REL)
        self.assertIn(STAMP, second['stamp'])

    def test_boundary_gap_still_blocks_pick(self):
        """The car-boundary confirmation is preserved: a gap still yields review."""
        self.queue.vehicle_start(7)
        self._baseline()
        token = self.queue.scan_token()
        self.queue.scan_gap(token)  # epoch bump, ready=0, gap=1
        self.queue.submit('k2', 7, 2)

        row = [r for r in self.queue.status(7) if r['key'] == 'k2'][0]

        self.assertEqual(row['state'], 'review')
        self.assertTrue(row['debt'])
        self.assertTrue(row['reason'])

    def test_already_owned_photo_still_rejected(self):
        """The 'never claim a photo twice' guard is preserved."""
        self.queue.vehicle_start(7)
        self._baseline()
        self.queue.submit('k2', 7, 2)
        token = self.queue.scan_token()
        with patch('scripts.camera_sync_core.mech_image_is_owned', return_value=True):
            self.queue.observe(token, {REL: STAMP})

        row = [r for r in self.queue.status(7) if r['key'] == 'k2'][0]

        self.assertEqual(row['state'], 'review')
        self.assertTrue(row['reason'])

    def test_two_picks_after_debt_are_both_matched(self):
        """A whole run of pallets must not be dragged down by one earlier debt."""
        self.queue.vehicle_start(7)
        self._baseline()
        self.queue.import_review('old-key', 7, 0, '人工核对', outstanding=True)

        first = self._pick('p1', seq=1, photos={'2026-12-10/cam-color/rgb_image_20261210_100001_001.jpg': '20261210_100001_001'})
        second = self._pick('p2', seq=2, photos={'2026-12-10/cam-color/rgb_image_20261210_100002_001.jpg': '20261210_100002_001'})

        self.assertEqual(first['state'], 'preview')
        self.assertEqual(second['state'], 'preview')


if __name__ == '__main__':
    unittest.main()
