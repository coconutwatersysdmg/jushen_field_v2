import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
from unittest.mock import patch
import cv2,numpy as np


class LateralCandidateTests(unittest.TestCase):
    def fixture(self,folder,upper_depth=1000,translation=(0,0,0)):
        from services.mech_depth_projection import CalibratedDepth
        depth=np.zeros((180,200),'<f4')
        # The original outer edge itself has NO depth. Each object's body does.
        depth[155:166,36:70]=1000
        depth[15:64,18:48]=upper_depth
        depth[95:140,33:55]=1000;depth[74:85,28:55]=1000
        path=Path(folder)/'depth.png';cv2.imencode('.png',depth.view(np.uint8).reshape(*depth.shape,4))[1].tofile(path)
        k=dict(intrinsic=[200,200,100,90],dist_coefficients=[0]*5,image_size=[200,180])
        bundle=dict(camera_id='TEST',depth_path=str(path),intri_param=dict(camera_id='TEST',intrinsic_2d_camera=k,
            intrinsic_3d_camera=k,intrinsic_cam3d_in_cam2d=[0,0,0,1,0,0,0]),extri_param=dict(is_eye_in_hand=True,
            depthInBase=[0,0,0,1,0,0,0],segment_params=dict(image_size=[200,180])),flange_pose_xyz_wxyz_m=[*translation,1,0,0,0])
        prediction=dict(pallet_box=[30,150,170,170],baseline_class=2,objects=[
            dict(key='cargo_1',kind='cargo',index=1,box=[25,90,175,145]),
            dict(key='upper_pallet_1',kind='upper_pallet',index=1,box=[20,70,180,88]),
            dict(key='cargo_2',kind='cargo',index=2,box=[10,10,190,68])])
        return bundle,prediction

    def test_2d_maximum_selects_upper_cargo_and_measures_only_it_and_baseline(self):
        from services.mech_lateral_offset import measure_lateral_candidate
        with TemporaryDirectory() as folder:
            bundle,p=self.fixture(folder);r=measure_lateral_candidate(p,bundle,(200,180),False,focus_edge='left')
            self.assertTrue(r['world_ready'],r);self.assertEqual(r['selected_object_key'],'cargo_2')
            self.assertEqual(r['two_d_protrusion_px'],20)
            self.assertAlmostEqual(r['candidate_offset_mm'],100,places=5)
            self.assertEqual(r['reference_object_keys'],['baseline','cargo_2'])
            self.assertIsNone(r['max_outward_mm'])  # Unchecked objects cannot certify a global3Dmaximum.
            self.assertEqual(r['baseline']['edge_pixel_upright'][0],30)
            self.assertEqual(r['objects'][0]['edge_pixel_upright'][0],10)
            self.assertGreater(r['baseline']['reference_pixel_upright'][0],30)

    def test_each_object_uses_its_own_depth_not_one_pixel_scale(self):
        from services.mech_lateral_offset import measure_lateral_candidate
        with TemporaryDirectory() as folder:
            bundle,p=self.fixture(folder,upper_depth=2000)
            r=measure_lateral_candidate(p,bundle,(200,180),False,focus_edge='left')
            self.assertAlmostEqual(r['candidate_offset_mm'],550,places=5)

    def test_absolute_world_translation_does_not_change_one_direction_distance(self):
        from services.mech_lateral_offset import measure_lateral_candidate
        with TemporaryDirectory() as folder:
            a,p=self.fixture(folder);b=dict(a,flange_pose_xyz_wxyz_m=[100,-200,300,1,0,0,0])
            r1=measure_lateral_candidate(p,a,(200,180),False,focus_edge='left')
            r2=measure_lateral_candidate(p,b,(200,180),False,focus_edge='left')
            self.assertEqual(r1['candidate_offset_mm'],r2['candidate_offset_mm'])

    def test_missing_unfocused_right_edge_cannot_block_left_measurement(self):
        from services.mech_lateral_offset import measure_lateral_candidate
        with TemporaryDirectory() as folder:
            bundle,p=self.fixture(folder)
            r=measure_lateral_candidate(p,bundle,(200,180),False,focus_edge='left')
            self.assertTrue(r['world_ready'],r)

    def test_missing_selected_object_depth_is_unknown_not_zero(self):
        from services.mech_lateral_offset import measure_lateral_candidate
        with TemporaryDirectory() as folder:
            bundle,p=self.fixture(folder);raw=np.zeros((180,200),'<f4');raw[155:166,36:70]=1000
            cv2.imencode('.png',raw.view(np.uint8).reshape(*raw.shape,4))[1].tofile(bundle['depth_path'])
            r=measure_lateral_candidate(p,bundle,(200,180),False,focus_edge='left')
            self.assertFalse(r['world_ready']);self.assertIsNone(r['candidate_outward_mm'])
            self.assertEqual(r['selected_object_key'],'cargo_2')

    def test_2d_selection_is_explicitly_an_estimate_not_a_certified_3d_ranking(self):
        from services.mech_lateral_offset import select_2d_candidate
        p=dict(pallet_box=[30,150,170,170],objects=[dict(key='one',kind='cargo',box=[25,30,180,90]),
            dict(key='two',kind='cargo',box=[26,10,190,25])])
        self.assertEqual(select_2d_candidate(p,'left')[0]['key'],'one')
        self.assertEqual(select_2d_candidate(p,'right')[0]['key'],'two')

    def test_inward_candidate_retains_negative_offset_and_zero_outward(self):
        from services.mech_lateral_offset import measure_lateral_candidate
        with TemporaryDirectory() as folder:
            bundle,p=self.fixture(folder)
            p['objects']=[dict(key='cargo_1',kind='cargo',index=1,box=[35,90,165,145])]
            r=measure_lateral_candidate(p,bundle,(200,180),False,focus_edge='left')
            self.assertAlmostEqual(r['candidate_offset_mm'],-25,places=5)
            self.assertEqual(r['candidate_outward_mm'],0)
            self.assertFalse(r['has_outward'])

    def test_candidate_geometry_code_invalidates_place_cache_only(self):
        from services.pallet_vision_runtime import PalletVisionRuntime
        import services.pallet_vision_runtime as runtime
        import services.mech_lateral_offset as candidate_module
        target=Path(candidate_module.__file__).resolve();original=Path.read_bytes
        before=[PalletVisionRuntime.model_signature(phase) for phase in ('pick','place')]
        runtime._SIGNATURES.clear()
        with patch.object(Path,'read_bytes',lambda p:original(p)+(b'candidate_changed' if p.resolve()==target else b'')):
            after=[PalletVisionRuntime.model_signature(phase) for phase in ('pick','place')]
        runtime._SIGNATURES.clear()
        self.assertEqual(before[0],after[0]);self.assertNotEqual(before[1],after[1])

    def test_missing_loading_side_is_unknown_instead_of_silently_assuming_left(self):
        from services.mech_lateral_offset import measure_lateral_candidate
        with TemporaryDirectory() as folder:
            bundle,p=self.fixture(folder)
            r=measure_lateral_candidate(p,bundle,(200,180),False)
            self.assertFalse(r['world_ready']);self.assertIsNone(r['candidate_outward_mm'])
            self.assertIn('关注侧',r['message'])


if __name__=='__main__':unittest.main()
