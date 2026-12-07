import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import cv2


class MetricOffsetTests(unittest.TestCase):
    def test_factory_loads_only_holes_for_pick_and_direct_for_monitoring(self):
        from services.pallet_vision_runtime import PalletVisionRuntime
        with patch('algorithm_modules.pallet_vision_module.common.engine.Detector') as factory:
            runtime=PalletVisionRuntime()
            runtime._create_detector('center');runtime._create_detector('offset')
            calls=factory.call_args_list
            self.assertEqual([Path(c.kwargs['weights']).name for c in calls],['holes.pt','direct.pt'])
            self.assertTrue(all(c.kwargs['mode']=='direct' for c in calls))

    def test_all_cargo_layers_share_loading_pallet_and_ignore_white_mother_pallet(self):
        from algorithm_modules.pallet_vision_module.common.field_measurement import measure_stack
        boxes=[dict(**{'class':c},box=b,confidence=.9) for c,b in [
            (1,[20,80,80,90]),(2,[22,65,78,75]),(0,[15,40,85,65]),
            (2,[18,35,82,40]),(0,[10,10,90,35])]]
        value=measure_stack(boxes)
        self.assertEqual(value['pallet_box'],[22,65,78,75])
        goods=[x for x in value['objects'] if x['kind']=='cargo']
        self.assertEqual([x['left_offset'] for x in goods],[7,12])
        self.assertEqual([x['right_offset'] for x in goods],[7,12])
        self.assertEqual(value['baseline_class'],2)
        self.assertTrue(value['success'])

    def test_white_mother_pallet_cannot_replace_a_missing_loading_pallet(self):
        from algorithm_modules.pallet_vision_module.common.field_measurement import measure_stack
        items=[dict(**{'class':c},box=b,confidence=.9) for c,b in [(1,[20,80,80,90]),(0,[15,40,85,65])]]
        value=measure_stack(items)
        self.assertFalse(value['success']);self.assertIsNone(value['pallet_box'])
        self.assertIn('随货',value['failure_reason'])

    def test_outward_summary_uses_largest_upper_part_and_ignores_inward_movement(self):
        from services.mech_geometry import summarize_outward
        objects=[dict(key=k,kind=kind,index=i,offset_mm=v) for k,kind,i,v in
            [('cargo_1','cargo',1,-20),('cargo_2','cargo',2,12),('upper_pallet_1','upper_pallet',1,8)]]
        value=summarize_outward(objects)
        self.assertEqual(value['max_outward_mm'],12)
        self.assertEqual(value['worst_object_key'],'cargo_2')
        self.assertTrue(value['has_outward']);self.assertTrue(value['max_outward_complete'])
        value=summarize_outward([dict(key='cargo_1',kind='cargo',index=1,offset_mm=-20)])
        self.assertEqual(value['max_outward_mm'],0);self.assertFalse(value['has_outward'])

    def test_incomplete_offsets_never_claim_zero_outward_or_a_known_exact_maximum(self):
        from services.mech_geometry import summarize_outward
        objects=[dict(key='cargo_1',kind='cargo',offset_mm=-10),dict(key='cargo_2',kind='cargo',offset_mm=None)]
        value=summarize_outward(objects)
        self.assertIsNone(value['max_outward_mm']);self.assertIsNone(value['has_outward'])
        self.assertFalse(value['max_outward_complete'])
        objects[0]['offset_mm']=12
        value=summarize_outward(objects)
        self.assertIsNone(value['max_outward_mm']);self.assertEqual(value['observed_max_outward_mm'],12)
        self.assertTrue(value['has_outward'])
        # Seeing only upper pallets does not certify the undetected cargo.
        value=summarize_outward([dict(key='upper_pallet_1',kind='upper_pallet',offset_mm=-10)])
        self.assertIsNone(value['max_outward_mm']);self.assertIsNone(value['has_outward'])

    def bundle(self,root,z=1000):
        # Identity RGB/depth registration; x pixels become 10 mm at this depth.
        p=Path(root)/'depth.png';depth=np.full((100,100),z,dtype='<f4').view(np.uint8).reshape(100,100,4)
        cv2.imencode('.png',depth)[1].tofile(p)
        k=dict(intrinsic=[100,100,50,50],dist_coefficients=[0]*5,image_size=[100,100])
        return dict(camera_id='TEST',depth_path=str(p),intri_param=dict(camera_id='TEST',intrinsic_2d_camera=k,
            intrinsic_3d_camera=k,intrinsic_cam3d_in_cam2d=[0,0,0,1,0,0,0]),
            extri_param=dict(is_eye_in_hand=True,depthInBase=[.2,-.3,.4,1,0,0,0],segment_params=dict(image_size=[100,100])),
            flange_pose_xyz_wxyz_m=[2,3,4,2**-.5,0,0,2**-.5])

    def prediction(self):
        return dict(pallet_box=[20,80,80,90],objects=[dict(key='cargo_1',kind='cargo',box=[15,40,85,65]),
            dict(key='cargo_2',kind='cargo',box=[25,10,75,35])])

    def test_signed_world_offsets_are_invariant_under_world_rotation_and_translation(self):
        from services.mech_geometry import measure_stack_offsets
        with TemporaryDirectory() as folder:
            bundle=self.bundle(folder)
            for edge in ('left','right'):
                value=measure_stack_offsets(self.prediction(),bundle,(100,100),False,focus_edge=edge)
                self.assertTrue(value['world_ready'],value)
                self.assertEqual(value['unit'],'mm');self.assertEqual(value['coordinate_frame'],'plc_base')
                self.assertAlmostEqual(value['objects'][0]['offset_mm'],50,places=4)
                self.assertEqual(len(value['objects']),1)
                self.assertAlmostEqual(value['candidate_outward_mm'],50,places=4)
                self.assertIsNone(value['max_outward_mm'])
                self.assertEqual(value['selected_object_key'],'cargo_1')

    def test_depth_changes_metric_distance_even_when_pixel_difference_is_identical(self):
        from services.mech_geometry import measure_stack_offsets
        with TemporaryDirectory() as folder:
            bundle=self.bundle(folder,2000)
            value=measure_stack_offsets(self.prediction(),bundle,(100,100),False,focus_edge='left')
            self.assertAlmostEqual(value['objects'][0]['offset_mm'],100,places=4)

    def test_missing_depth_never_uses_pixel_difference_as_millimeters(self):
        from services.mech_geometry import measure_stack_offsets
        value=measure_stack_offsets(self.prediction(),None,(100,100),False,focus_edge='left')
        self.assertFalse(value['world_ready']);self.assertFalse(value.get('objects'))
        self.assertIn('深度',value['message'])

    def test_holes_tiling_uses_only_same_hole_session_and_restores_crop_coordinates(self):
        from PIL import Image
        from algorithm_modules.pallet_vision_module.common.field_measurement import infer_holes,measure_holes
        class Session:
            def predict(self,source,classes):
                self.assert_classes=classes
                return [dict(**{'class':c},box=b,confidence=.9) for c,b in [(4,[20,10,40,20]),(3,[60,10,80,20])]]
        session=Session();items=infer_holes(session,Image.new('RGB',(100,150)))
        self.assertEqual(session.assert_classes,[3,4])
        value=measure_holes(items,(100,150))
        self.assertTrue(value['success'],value);self.assertIsNone(value['pallet_box'])
        self.assertGreater(value['center_y'],100)

    def test_two_holes_always_produce_midpoint_without_material_or_depth_guard(self):
        from algorithm_modules.pallet_vision_module.common.field_measurement import measure_holes
        items=[dict(**{'class':c},box=b,confidence=.7) for c,b in [(4,[10,10,30,20]),(3,[60,40,80,50])]]
        value=measure_holes(items,(100,150))
        self.assertTrue(value['success']);self.assertEqual((value['center_x'],value['center_y']),(45,30))

    def test_field_holes_never_call_material_review_for_any_material_setting(self):
        from PIL import Image
        from types import SimpleNamespace
        from algorithm_modules.pallet_vision_module.common.engine import detect
        holes=[dict(**{'class':c},box=b,confidence=.9) for c,b in [(4,[20,10,40,20]),(3,[60,10,80,20])]]
        session=SimpleNamespace(weights=Path('holes.pt'),predict=lambda image,classes:holes)
        with patch('algorithm_modules.pallet_vision_module.common.engine.apply_boundary_guard',side_effect=AssertionError('material review called')):
            values=[detect(Image.new('RGB',(100,150)),'center',detector=session,material=m,pipeline='field') for m in ('auto','wood','white','black')]
        self.assertTrue(all(v['success'] for v in values))
        self.assertEqual(len({(v['center_x'],v['center_y']) for v in values}),1)

    def test_projection_code_changes_invalidate_saved_geometry_signature(self):
        from services.pallet_vision_runtime import PalletVisionRuntime
        path=Path('services/mech_depth_projection.py').resolve()
        original=Path.read_bytes
        before=PalletVisionRuntime.model_signature('place')
        import services.pallet_vision_runtime as runtime_module
        runtime_module._SIGNATURES.clear()
        with patch.object(Path,'read_bytes',lambda p:original(p)+(b'projection_changed' if p.resolve()==path else b'')):
            after=PalletVisionRuntime.model_signature('place')
        runtime_module._SIGNATURES.clear()
        self.assertNotEqual(before,after)

    def test_depth_hole_at_rgb_edge_borrows_only_depth_without_moving_original_edge(self):
        from services.mech_geometry import measure_stack_offsets
        with TemporaryDirectory() as folder:
            bundle=self.bundle(folder)
            depth=np.full((100,100),1000,dtype='<f4');depth[36:69,10:24]=0
            packed=depth.view(np.uint8).reshape(100,100,4);cv2.imencode('.png',packed)[1].tofile(bundle['depth_path'])
            result=measure_stack_offsets(self.prediction(),bundle,(100,100),False,focus_edge='left')
            self.assertAlmostEqual(result['objects'][0]['offset_mm'],50,places=3)
            self.assertTrue(result['objects'][0]['depth_borrowed'])
            self.assertEqual(result['objects'][0]['edge_pixel_upright'][0],15)
            self.assertFalse(result['contains_plane_estimates'])

    def test_cross_layer_rejection_is_never_overridden_by_majority_background_plane(self):
        from services.mech_depth_projection import CalibratedDepth
        with TemporaryDirectory() as folder:
            p=CalibratedDepth(self.bundle(folder),(100,100),False)
            p._zmap=np.full((100,100),2000,np.float32);p._zmap[40:66,15:21]=1000
            with self.assertRaisesRegex(ValueError,'跨层'):p.edge_points([15,40,85,65],'left')

    def test_plane_estimate_must_match_target_interior_depth_not_background(self):
        from services.mech_depth_projection import CalibratedDepth
        with TemporaryDirectory() as folder:
            p=CalibratedDepth(self.bundle(folder),(100,100),False)
            p._zmap=np.full((100,100),2000,np.float32);p._zmap[35:70,45:81]=1000;p._zmap[35:70,10:21]=np.inf
            with self.assertRaisesRegex(ValueError,'同一目标'):p.edge_points([15,40,85,65],'left')


if __name__=='__main__':unittest.main()
