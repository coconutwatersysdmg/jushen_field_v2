"""Site guidance provenance: no copied corners, even in the real flow adapter."""
import json
from types import SimpleNamespace
from unittest.mock import patch
import unittest
import threading


class SiteGuidanceTests(unittest.TestCase):

    def test_flow_accepts_explicit_site_guidance_for_exact_measurement(self):
        from flow import FlowEngine
        points=[[1,2,3,4],[5,6,7,8]]
        calls=[]
        def fetch(table,**kwargs):
            calls.append(kwargs)
            return [dict(reference_result_json=json.dumps({'hik_guide_plc_coordinates':points}))]
        owner=SimpleNamespace(db=SimpleNamespace(fetch=fetch),_step=lambda *a:None,
            _gate=lambda:True,stop_event=threading.Event())
        self.assertEqual(FlowEngine._wait_site_guidance(owner,17,2),points)
        self.assertEqual(calls[0]['params'],(17,))

    def test_flow_does_not_use_old_calculated_hik_column_and_can_stop_waiting(self):
        from flow import FlowEngine
        stop=threading.Event()
        def fetch(*a,**k):
            stop.set()
            return [dict(hik_guide_json='[[1,2,3]]',reference_result_json=None)]
        owner=SimpleNamespace(db=SimpleNamespace(fetch=fetch),_step=lambda *a:None,
            _gate=lambda:not stop.is_set(),stop_event=stop)
        self.assertIsNone(FlowEngine._wait_site_guidance(owner,17,1))


if __name__=='__main__':unittest.main()
