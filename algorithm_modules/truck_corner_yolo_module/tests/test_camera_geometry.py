import tempfile
from pathlib import Path
import unittest
import numpy as np
from algorithm_modules.truck_corner_yolo_module import CameraCoordinateProjector,GeometryNotReady,CameraCornerPipeline,aggregate_camera_points
from algorithm_modules.truck_corner_yolo_module.capture_io import load_organized_ply,scan_capture_folder,load_capture_geometry


def grid():
    y,x=np.mgrid[:9,:9]
    return np.stack([x*10.,y*20.,x*0.+1500.],axis=-1)


class GeometryTests(unittest.TestCase):
    def test_xyz_subpixel_outlier_and_missing_center(self):
        xyz=grid();xyz[4,4]=[9000,9000,20000];xyz[3,4]=np.nan
        result=CameraCoordinateProjector().project([4.25,4.5],[9,9],xyz_map=xyz,geometry_unit='mm',aligned_to_rgb=True)
        np.testing.assert_allclose(result['camera_xyz_mm'],[42.5,90,1500],atol=1e-8)
        self.assertLess(result['quality']['inlier_points'],49)

    def test_depth_units_and_real_intrinsics(self):
        K=dict(K=[[100,0,4],[0,100,4],[0,0,1]],resolution=[9,9],status='calibrated')
        result=CameraCoordinateProjector().project([5.25,4.5],[9,9],depth=np.ones((9,9)),intrinsics=K,geometry_unit='m',aligned_to_rgb=True)
        np.testing.assert_allclose(result['camera_xyz_mm'],[12.5,5,1000],atol=1e-8)
        with self.assertRaises(GeometryNotReady):
            CameraCoordinateProjector().project([4,4],[9,9],depth=np.ones((9,9))*1000,intrinsics=dict(K,status='placeholder'),geometry_unit='mm',aligned_to_rgb=True)

    def test_no_unverified_resize_between_rgb_and_cloud(self):
        for size,aligned in (([18,18],False),([18,18],True),([9,9],False)):
            with self.assertRaises(GeometryNotReady) as caught:
                CameraCoordinateProjector().project([4,4],size,xyz_map=grid(),geometry_unit='mm',aligned_to_rgb=aligned)
            self.assertEqual(caught.exception.code,'rgb_geometry_registration_required')

    def test_explicit_registration_callback(self):
        result=CameraCoordinateProjector().project([8.5,9],[18,18],xyz_map=grid(),geometry_unit='mm',registration=lambda uv,rs,gs:np.asarray(uv)/2)
        np.testing.assert_allclose(result['camera_xyz_mm'],[42.5,90,1500],atol=1e-8)

    def test_preview_and_unknown_unit_are_not_depth(self):
        with self.assertRaises(GeometryNotReady):CameraCoordinateProjector().project([4,4],[9,9],depth=np.zeros((9,9,3),np.uint8),geometry_unit='mm',aligned_to_rgb=True)
        with self.assertRaises(GeometryNotReady):CameraCoordinateProjector().project([4,4],[9,9],xyz_map=grid(),aligned_to_rgb=True)

    def test_ambiguous_edge_cannot_fabricate_xyz(self):
        xyz=grid();xyz[:,:4,2]=1000;xyz[:,4:,2]=2000;xyz[4,4]=np.nan
        with self.assertRaises(GeometryNotReady):CameraCoordinateProjector().project([4,4],[9,9],xyz_map=xyz,geometry_unit='mm',aligned_to_rgb=True)

    def test_sparse_or_collinear_points_rejected(self):
        for xyz in (np.full((9,9,3),np.nan),grid()):
            if np.isfinite(xyz).any():xyz[:4]=np.nan;xyz[5:]=np.nan
            with self.assertRaises(GeometryNotReady):CameraCoordinateProjector().project([4,4],[9,9],xyz_map=xyz,geometry_unit='mm',aligned_to_rgb=True)

    def test_organized_ply_keeps_invalid_vertex_indices(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'a.ply';xyz=np.arange(18,dtype='<f4').reshape(2,3,3);xyz[0,1]=np.nan
            p.write_bytes(b'ply\nformat binary_little_endian 1.0\nelement vertex 6\nproperty float x\nproperty float y\nproperty float z\nend_header\n'+xyz.tobytes())
            result=load_organized_ply(p,[2,3]);np.testing.assert_equal(result,xyz)
            with self.assertRaises(ValueError):load_organized_ply(p,[3,3])

    def test_capture_pairing_does_not_treat_depth_as_rgb(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            for name in ('a_RGB.jpg','a_Depth.bmp','a_PointCloud.ply','b_RGB.jpg','a_params.json'):(root/name).write_bytes(b'')
            groups=scan_capture_folder(root)
            self.assertEqual(len(groups),2);self.assertEqual(groups[0]['capture_id'],'a')
            self.assertTrue(groups[0]['pointcloud_path'].endswith('a_PointCloud.ply'))
            self.assertIsNone(groups[1]['depth_path'])

    def test_pipeline_returns_2d_when_registration_missing(self):
        class Detector:
            def predict(self,path):return dict(success=True,detections=[dict(pixel_xy=[4,4],image_size_px=[18,18])])
        result=CameraCornerPipeline(Detector()).recognize_capture(dict(rgb_path='test.jpg',capture_id='c',xyz_map=grid()),geometry_unit='mm')
        self.assertTrue(result['detection_success']);self.assertFalse(result['camera_point_ready'])
        self.assertIsNone(result['camera_xyz_mm']);self.assertEqual(result['status'],'rgb_geometry_registration_required')

    def test_same_pose_temporal_stability_with_outlier(self):
        rows=[dict(camera_point_ready=True,camera_xyz_mm=p,camera_id='cam',point_id='P1',pose_id='fixed1',capture_id=str(i),coordinate_frame='camera') for i,p in enumerate(([1,2,1000],[1.2,2.1,1000.5],[.8,1.9,999.5],[100,100,1500]))]
        result=aggregate_camera_points(rows);self.assertTrue(result['stable']);self.assertEqual(result['quality']['inlier_frames'],3)
        rows[1]['pose_id']='moved'
        with self.assertRaises(ValueError):aggregate_camera_points(rows)

    def test_repeated_capture_cannot_count_as_three_frames(self):
        rows=[dict(camera_point_ready=True,camera_xyz_mm=[1,2,1000],camera_id='cam',point_id='P1',pose_id='fixed1',capture_id='same',coordinate_frame='camera') for _ in range(3)]
        with self.assertRaises(ValueError):aggregate_camera_points(rows)


if __name__=='__main__':unittest.main()
