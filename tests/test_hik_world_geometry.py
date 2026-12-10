import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np
from services.hik_world_geometry import HikWorldGeometry,actual_robot_matrix,DEFAULT_PROFILE
from services.camera_capture_store import CameraCaptureStore


class WorldTests(unittest.TestCase):
    def test_field_xyz_tiff_uses_its_own_pixel_and_decodes_only_the_raw_plc_rotation(self):
        import cv2

        with TemporaryDirectory() as directory:
            folder = Path(directory)
            profile = json.loads(DEFAULT_PROFILE.read_text(encoding='utf-8'))
            profile['rgb_intrinsics'] = dict(fx=100., fy=100., cx=10., cy=10., distortion=[])
            calibration = folder / 'camera.json'
            calibration.write_text(json.dumps(profile), encoding='utf-8')
            geometry = HikWorldGeometry(calibration)
            v, u = np.mgrid[:20, :20]
            xyz = np.stack(((u-10)*10., (v-10)*10., np.full_like(u, 1000)), axis=-1).astype('float32')
            xyz_path, depth_path = folder / 'xyz.tiff', folder / 'depth.tiff'
            def write_tiff(path, grid):
                ok, encoded = cv2.imencode('.tiff', grid, [cv2.IMWRITE_TIFF_COMPRESSION, 1])
                self.assertTrue(ok)
                path.write_bytes(encoded.tobytes())
            write_tiff(xyz_path, np.ascontiguousarray(xyz[:, :, ::-1]))
            write_tiff(depth_path, np.full((20,20), 40000, dtype='uint16'))
            detection = dict(pixel_xy=[5.,14.], image_size_px=[20,20])
            meta = dict(source_kind='hik_vehicle_batch', xyz_map_path=str(xyz_path), depth_path=str(depth_path),
                        pointcloud_path=str(folder / 'still_copying.ply'))
            record = dict(capture_x=123., capture_y=234., capture_z=345., capture_r=1090.,
                          capture_meta_json=json.dumps(meta))
            result = geometry.convert(detection, record)
            self.assertTrue(result['world_ready'], result)
            camera = [-50., 40., 1000.]
            np.testing.assert_allclose(result['camera_xyz_mm'], camera, atol=1.e-5)
            np.testing.assert_allclose(result['world_xyz_mm'], geometry.camera_to_world(camera, [123,234,345,90]))
            self.assertEqual(record['capture_r'], 1090.)
            override = dict(meta, actual_robot_pose={'T_world_tool': np.eye(4).tolist()})
            explicit = geometry.convert(detection, dict(record, capture_meta_json=override))
            np.testing.assert_allclose(explicit['world_xyz_mm'], geometry.camera_to_world(camera, [0,0,0,0]))
            write_tiff(depth_path, np.full((20,20), 20000, dtype='uint16'))
            rejected = geometry.convert(detection, record)
            self.assertFalse(rejected['world_ready'])
            self.assertIn('尺度', rejected['message'])

    def test_supplied_mfa_inverse_direction_and_actual_pose_composition(self):
        geometry=HikWorldGeometry();profile=geometry.profile()
        self.assertEqual(profile['source_name'],'第二组.mfa')
        self.assertAlmostEqual(profile['T_tool_rgb'][0][3],63.297736530408436)
        camera=np.array([0.,0.,1000.]);tool=np.asarray(profile['T_tool_rgb'])@np.r_[camera,1.]
        world=geometry.camera_to_world(camera,[1000,2000,3000,90])
        np.testing.assert_allclose(world,[1000-tool[1],2000+tool[0],3000+tool[2]],atol=1e-8)
        with self.assertRaises(ValueError):actual_robot_matrix([None,None,None,None])

    def test_metric_depth_and_bound_pose_produce_world_without_guide_substitution(self):
        with TemporaryDirectory() as folder:
            folder=Path(folder);profile=json.loads(DEFAULT_PROFILE.read_text(encoding='utf-8'))
            profile['rgb_intrinsics']=dict(fx=100.,fy=100.,cx=10.,cy=10.,distortion=[])
            path=folder/'calibration.json';path.write_text(json.dumps(profile),encoding='utf-8')
            geometry=HikWorldGeometry(path)
            depth=folder/'depth.npy';np.save(depth,np.full((20,20),1000,dtype=np.uint16))
            detection=dict(pixel_xy=[10.,10.],image_size_px=[20,20])
            meta=dict(depth_path=str(depth),intrinsics_resolution=[20,20],geometry_unit='mm',aligned_to_rgb=True)
            record=dict(capture_x=1000.,capture_y=2000.,capture_z=3000.,capture_r=0.,capture_meta_json=json.dumps(meta),
                hik_guide_plc_coordinates=[[99999,99999,99999]])
            result=geometry.convert(detection,record)
            self.assertTrue(result['world_ready'],result)
            np.testing.assert_allclose(result['camera_xyz_mm'],[0,0,1000],atol=1e-5)
            expected=geometry.camera_to_world([0,0,1000],[1000,2000,3000,0])
            np.testing.assert_allclose(result['world_xyz_mm'],expected,atol=1e-5)
            self.assertEqual(result['coordinate_frame'],'world')
            missing=dict(record,capture_x=None,capture_y=None,capture_z=None,capture_r=None)
            self.assertFalse(geometry.convert(detection,missing)['world_ready'])

    def test_rgb_alone_does_not_make_up_xyz(self):
        result=HikWorldGeometry().convert(dict(pixel_xy=[10,10],image_size_px=[20,20]),
            dict(capture_x=1,capture_y=2,capture_z=3,capture_r=4))
        self.assertFalse(result['world_ready']);self.assertIsNone(result['world_xyz_mm'])

    def test_plc_pose_is_attached_to_specific_photo_and_cannot_overwrite_another_pose(self):
        row=dict(photo_id=7,run_id=3,corner_no=2)
        class DB:
            def __init__(self):self.writes=[]
            def fetch(self,*a,**kw):return [row]
            def update(self,table,column,key,values):self.writes.append((key,values));row.update(values)
        db=DB();store=CameraCaptureStore(db)
        with self.assertRaises(ValueError):store.attach_plc_pose(7,'P1',run_id=3,capture_pose=[1,2,3,4])
        store.attach_plc_pose(7,'P2',run_id=3,capture_pose=[1,2,3,4])
        self.assertEqual(db.writes[0],(7,dict(capture_x=1.,capture_y=2.,capture_z=3.,capture_r=4.)))
        with self.assertRaises(ValueError):store.attach_plc_pose(7,'P2',run_id=3,capture_pose=[5,6,7,8])
        self.assertEqual(len(db.writes),1)


if __name__=='__main__':unittest.main()
