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

    def test_new_post_gap_signal_uses_its_own_successful_snapshot(self):
        self.queue.vehicle_start(7)
        self._baseline()
        self.queue.scan_gap(self.queue.scan_token())
        self.assertEqual(self._pick('k2')['state'], 'preview')

    def test_first_inventory_before_radar_can_transfer_then_register_exact_pick(self):
        self.queue.submit('early', 7, 1)
        self.queue.observe(self.queue.scan_token(), {REL: STAMP}, full=True)
        self.assertEqual(self.queue.status(None)[0]['rgb'], REL)
        self.assertEqual(self.queue.transfers()[0]['state'], 'preview')
        self.queue.preview_done('early')
        self.queue.inputs_done('early', [REL])
        self.assertEqual(self.queue.transfers(), [])

        self.queue.vehicle_start(7)
        self.assertEqual(self.queue.status(None), [])
        job, = self.queue.transfers()
        self.assertEqual((job['state'], job['key'], job['paths']), ('register', 'early', [REL]))
        self.assertEqual((job['run_id'], job['pallet_seq']), (7, 1))

    def test_radar_during_snapshot_keeps_original_key(self):
        self.queue.submit('early', 7, 1)
        token = self.queue.scan_token()
        self.queue.vehicle_start(7)
        self.queue.observe(token, {REL: STAMP})
        job, = self.queue.status(7)
        self.assertEqual((job['state'], job['rgb'], job['awaiting_vehicle']), ('preview', REL, 0))

    def test_old_poll_failure_does_not_close_new_fork(self):
        old_token = self.queue.scan_token()
        self.queue.submit('early', 7, 1)
        self.queue.scan_gap(old_token)
        self.queue.observe(self.queue.scan_token(), {REL: STAMP})
        self.assertEqual(self.queue.status(None)[0]['rgb'], REL)

    def test_binding_conflict_keeps_photo_and_preview_without_registering(self):
        self.queue.submit('early', 7, 1)
        self.queue.observe(self.queue.scan_token(), {REL: STAMP})
        self.queue.review_binding('early', '原叉取行与雷达车次不符')
        self.queue.vehicle_start(7)
        self.assertEqual(self.queue.transfers()[0]['rgb'], REL)
        self.queue.preview_done('early')
        self.queue.inputs_done('early', [REL])
        self.assertFalse(self.queue.transfers())
        job, = self.queue.pending_bindings()
        self.assertEqual(job['binding_issue'], '原叉取行与雷达车次不符')
        self.assertEqual(job['rgb'], REL)

    def test_missing_original_ids_preserve_preview_until_exact_confirmation(self):
        self.queue.submit('early', None, None)
        self.queue.observe(self.queue.scan_token(), {REL: STAMP}, full=True)
        self.queue.end_session()
        self.queue.begin_session()
        self.queue.vehicle_start(8)
        self.assertEqual(self.queue.status(8), [])
        self.assertIsNone(self.queue.status(None)[0]['run_id'])
        self.assertFalse(self.queue.bind_vehicle('early', 7, 4))
        self.assertTrue(self.queue.bind_vehicle('early', 7, 4, confirmed=True))
        self.assertTrue(self.queue.bind_vehicle('early', 7, 4, confirmed=True))
        self.assertEqual(self.queue.status(7)[0]['rgb'], REL)

    def test_restore_only_original_recorded_candidate_on_restart(self):
        from scripts.camera_sync_core import reserved_files
        from services.mech_pick_transfer import queue_mech_review

        self.queue.vehicle_start(9)
        self._baseline()
        self.queue.scan_gap(self.queue.scan_token())
        self.queue.observe(self.queue.scan_token(), {REL: STAMP})
        isolated, = self.queue.reviews()
        queue_mech_review(self.queue.source, self.stage, REL, isolated['reason'])
        self.queue.review_done(REL)
        self.queue.import_review('historical', 9, 1, '最新照片已领取、属于其他车次或尚待核对')
        with self.queue._connection(write=True) as db:
            db.execute("UPDATE pick SET candidate_rgb=?,candidate_stamp=? WHERE key=?",
                       (REL, STAMP, 'historical'))

        self.queue.end_session()
        self.queue.begin_session()
        job, = self.queue.status(9)
        self.assertEqual((job['key'], job['state'], job['rgb']), ('historical', 'preview', REL))
        files = reserved_files(self.queue.source, self.stage, 'historical')
        self.assertEqual([Path(path) for path in files], [Path(REL)])
        self.assertEqual(self.queue.recover_boundary_claims(), 0)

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
