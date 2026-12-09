"""Site guidance provenance: no copied corners, even in the real flow adapter."""
import json
from types import SimpleNamespace
import unittest


class SiteGuidanceTests(unittest.TestCase):

    def test_flow_accepts_explicit_site_guidance_for_exact_measurement(self):
        from flow import FlowEngine
        points=[[1,2,3,4],[5,6,7,8]]
        calls=[]
        def fetch(table,**kwargs):
            calls.append(kwargs)
            return [dict(reference_result_json=json.dumps({'hik_guide_plc_coordinates':points}))]
        engine=FlowEngine(SimpleNamespace(fetch=fetch),SimpleNamespace())
        self.assertEqual(engine._wait_site_guidance(17,2),points)
        self.assertEqual(calls[0]['params'],(17,))

    def test_flow_does_not_use_old_calculated_hik_column_and_can_stop_waiting(self):
        from flow import FlowEngine
        def fetch(*a,**k):
            engine.stop_event.set()
            return [dict(hik_guide_json='[[1,2,3]]',reference_result_json=None)]
        engine=FlowEngine(SimpleNamespace(fetch=fetch),SimpleNamespace())
        self.assertIsNone(engine._wait_site_guidance(17,1))


if __name__=='__main__':unittest.main()
