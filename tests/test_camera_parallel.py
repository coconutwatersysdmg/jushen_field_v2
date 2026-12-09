# -*- coding: utf-8 -*-
"""海康、梅卡、雷达三条链路的执行池互不阻塞。"""
from __future__ import annotations

import unittest
from concurrent.futures import Future

from services.camera_pose_runtime import CameraImageProcessor


class _FakeRuntime:
    def process(self, job):
        return dict(job=job, prediction={}, rgb=None, elapsed_s=0, error=None)

    def model_signature(self):
        return 'fake'


class CameraParallelTest(unittest.TestCase):
    def test_hik_and_mech_have_separate_pools(self):
        processor = CameraImageProcessor(runtime=_FakeRuntime())
        try:
            self.assertEqual(set(processor._pools), {'hik', 'mech'})
            self.assertIsNot(processor._pools['hik'], processor._pools['mech'])
            self.assertNotEqual(processor._pools['hik']._thread_name_prefix,
                                processor._pools['mech']._thread_name_prefix)
        finally:
            processor.shutdown()

    def test_submit_routes_by_device(self):
        processor = CameraImageProcessor(runtime=_FakeRuntime())
        calls = []
        try:
            for kind in ('hik', 'mech'):
                processor._pools[kind].submit = lambda fn, arg, _k=kind: (
                    calls.append(_k), Future())[1]
            processor.submit(dict(device='hik'))
            processor.submit(dict(device='mech'))
            self.assertEqual(calls, ['hik', 'mech'])
        finally:
            processor.shutdown()


if __name__ == '__main__':
    unittest.main()
