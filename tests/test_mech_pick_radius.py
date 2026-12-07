import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import cv2


class PickRadiusTests(unittest.TestCase):
    def fixture(self,folder,rotated=False):
        from services.mech_depth_projection import CalibratedDepth
        k=dict(intrinsic=[100,100,50,50],dist_coefficients=[0]*5,image_size=[100,100])
        path=Path(folder)/'depth.png';depth=np.zeros((100,100),'<f4')
        cv2.imencode('.png',depth.view(np.uint8).reshape(100,100,4))[1].tofile(path)
        bundle=dict(camera_id='TEST',depth_path=str(path),intri_param=dict(camera_id='TEST',intrinsic_2d_camera=k,
            intrinsic_3d_camera=k,intrinsic_cam3d_in_cam2d=[0,0,0,1,0,0,0]),extri_param=dict(is_eye_in_hand=True,
            depthInBase=[.2,-.3,.4,1,0,0,0],segment_params=dict(image_size=[100,100])),
            flange_pose_xyz_wxyz_m=[2,3,4,2**-.5,0,0,2**-.5])
        projection=CalibratedDepth(bundle,(100,100),rotated);projection._zmap=np.full((100,100),np.inf,np.float32)
        prediction=dict(success=True,center_x=50.,center_y=50.)
        return projection,prediction

    def test_neighbor_depth_is_backprojected_at_original_center_not_reference_pixel(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder);projection._zmap[48:53,60:65]=1000
            result=locate_with_nearby_depth(projection,p)
            np.testing.assert_allclose(result['world_xyz_mm'],[2300,3200,5400],atol=1e-6)
            self.assertEqual(result['source_rgb_pixel'],[50.,50.]);self.assertTrue(result['depth_borrowed'])
            self.assertNotEqual(result['reference_rgb_pixel'],result['source_rgb_pixel'])
            self.assertLessEqual(result['search_radius_px'],96)

    def test_valid_entity_center_uses_its_depth_without_moving_center(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder);projection._zmap[45:56,45:56]=1000
            result=locate_with_nearby_depth(projection,p)
            self.assertFalse(result['depth_borrowed']);self.assertEqual(result['search_radius_px'],0)
            self.assertEqual(result['reference_rgb_pixel'],[50.,50.])

    def test_center_on_a_stable_surface_keeps_local_depth_despite_mild_surface_variation(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder);projection._zmap[45:56,45:56]=1020;projection._zmap[45:56,60:68]=1000
            result=locate_with_nearby_depth(projection,p)
            self.assertFalse(result['depth_borrowed']);self.assertAlmostEqual(result['reference_depth_mm'],1020)

    def test_isolated_nearer_point_is_not_used_as_surface_depth(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder);projection._zmap[50,51]=500;projection._zmap[48:53,60:65]=1000
            result=locate_with_nearby_depth(projection,p)
            self.assertAlmostEqual(result['reference_depth_mm'],1000)

    def test_deeper_center_background_is_replaced_by_nearby_foreground_depth(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder);projection._zmap[45:56,45:56]=1700;projection._zmap[45:56,60:68]=1000
            result=locate_with_nearby_depth(projection,p)
            self.assertAlmostEqual(result['reference_depth_mm'],1000)
            self.assertTrue(result['depth_borrowed'])
            np.testing.assert_allclose(result['world_xyz_mm'],[2300,3200,5400],atol=1e-6)

    def test_search_ignores_cargo_above_hole_row_and_mother_pallet_below(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder);projection._zmap[:35]=700;projection._zmap[65:]=700
            projection._zmap[47:54,62:70]=1000
            p.update(hole_L=dict(box=[10,35,40,65]),hole_R=dict(box=[60,35,90,65]))
            result=locate_with_nearby_depth(projection,p)
            self.assertAlmostEqual(result['reference_depth_mm'],1000)

    def test_rotated_reference_is_mapped_back_but_midpoint_ray_stays_original(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder,True)
            upright=np.full((100,100),np.inf,np.float32);upright[48:53,60:65]=1000
            projection._zmap=cv2.rotate(upright,cv2.ROTATE_90_COUNTERCLOCKWISE)
            result=locate_with_nearby_depth(projection,p)
            self.assertEqual(result['source_rgb_pixel'],[50.,49.])
            np.testing.assert_allclose(result['world_xyz_mm'],[2310,3200,5400],atol=1e-6)

    def test_no_reliable_depth_preserves_midpoint_and_does_not_invent_coordinates(self):
        from services.mech_pick_radius import locate_with_nearby_depth
        with TemporaryDirectory() as folder:
            projection,p=self.fixture(folder);before=dict(p)
            with self.assertRaises(ValueError):locate_with_nearby_depth(projection,p)
            self.assertEqual(p,before)

    def test_pick_result_signature_tracks_reference_depth_algorithm_changes(self):
        from services.pallet_vision_runtime import PalletVisionRuntime
        from unittest.mock import patch
        import services.pallet_vision_runtime as runtime
        path=Path('services/mech_pick_radius.py').resolve();original=Path.read_bytes
        before=PalletVisionRuntime.model_signature('pick');runtime._SIGNATURES.clear()
        with patch.object(Path,'read_bytes',lambda p:original(p)+(b'changed reference-depth algorithm' if p.resolve()==path else b'')):
            after=PalletVisionRuntime.model_signature('pick')
        runtime._SIGNATURES.clear();self.assertNotEqual(before,after)


if __name__=='__main__':unittest.main()
