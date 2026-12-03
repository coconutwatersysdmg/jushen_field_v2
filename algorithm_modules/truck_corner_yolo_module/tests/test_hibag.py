"""Checks for record bounds, channel order, same-file calibration and RGB-frame projection."""
from pathlib import Path
import struct
import tempfile
import unittest
import numpy as np
import algorithm_modules.truck_corner_yolo_module as package


XML=b'''<?xml version="1.0"?><RGBD_CALIB><RGBD_MAX>
<Camera img_w="21" img_h="21"/><RGB_Camera img_w="21" img_h="21"/>
<Left_correct><Intrins fx="100" fy="100" cx="10" cy="10"/></Left_correct>
<RGB><Intrins fx="100" fy="100" cx="10" cy="10"/><Distort k1="0" k2="0" p1="0" p2="0" k3="0"/></RGB>
<Left_correct_2_RGB><RotMat r00="1" r01="0" r02="0" r10="0" r11="1" r12="0" r20="0" r21="0" r22="1"/>
<TVec t0="20" t1="0" t2="0"/></Left_correct_2_RGB></RGBD_MAX></RGBD_CALIB>'''


def block(kind,payload):
    header=bytearray(72);struct.pack_into('<IIQQQ',header,0,kind,0,len(payload),len(payload),1000000)
    return bytes(header)+payload


def record():
    device=bytearray(196);device[:8]=b'Hikrobot';device[32:42]=b'TEST-RGBD\0'
    calibration=bytearray(100);struct.pack_into('<I',calibration,0,len(XML));calibration[4:9]=b'cam01'
    parameter=bytearray(464);struct.pack_into('<I',parameter,0,1)
    name=b'LSLProfileCoordZUnit';parameter[36:36+len(name)]=name;struct.pack_into('<If',parameter,164,3,.025)
    def image(kind,content):
        header=bytearray(104);struct.pack_into('<III',header,0,kind,21,21)
        struct.pack_into('<Q',header,16,len(content));struct.pack_into('<Q',header,32,len(content))
        return bytes(header)+content
    depth=np.full((21,21),40000,dtype='<u2');depth[0,0]=0
    rgb=np.zeros((3,21,21),np.uint8);rgb[0]=220;rgb[1]=50;rgb[2]=10
    frame=bytearray(36);struct.pack_into('<I',frame,0,2)
    frame=bytes(frame)+image(0x011000B8,depth.tobytes())+image(0x02180021,rgb.tobytes())
    header=bytearray(176);header[:4]=b'RKH\0';struct.pack_into('<II',header,4,176,0x00010100);struct.pack_into('<I',header,44,4)
    return bytes(header)+block(8,device)+block(2,bytes(calibration)+XML)+block(10,parameter)+block(1,frame)


class HibagTests(unittest.TestCase):
    def require_reader(self):
        self.assertTrue(hasattr(package,'read_hibag'),'尚未接入HIBAG统一输入')
        return package.read_hibag

    def test_raw_rgb_channel_order_and_depth_unit_from_same_file(self):
        reader=self.require_reader()
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'capture.hibag';original=record();path.write_bytes(original)
            frame=reader(path)
            self.assertEqual(frame.rgb_bgr[10,10].tolist(),[10,50,220])
            self.assertEqual(frame.depth_raw[10,10],40000)
            self.assertAlmostEqual(frame.xyz_map_depth_mm()[10,10,2],1000,places=4)
            self.assertTrue(np.isnan(frame.xyz_map_depth_mm()[0,0]).all())
            self.assertEqual(frame.metadata['camera_id'],'cam01')
            self.assertEqual(path.read_bytes(),original)

    def test_corrupt_or_compressed_records_do_not_get_guessed(self):
        reader=self.require_reader()
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'capture.hibag'
            for data in (record()[:-4],b'not a hibag',record()+b'extra'):
                path.write_bytes(data)
                with self.assertRaises(ValueError):reader(path)
            compressed=bytearray(record());struct.pack_into('<I',compressed,180,1);path.write_bytes(compressed)
            with self.assertRaises(ValueError):reader(path)

    def test_rgb_xyz_applies_extrinsic_translation_not_resolution_scaling(self):
        reader=self.require_reader()
        self.assertTrue(hasattr(package,'HibagCameraProjector'),'HIBAG深度还没有投影到RGB相机')
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'capture.hibag';path.write_bytes(record());frame=reader(path)
            result=package.HibagCameraProjector().project(frame,[12.25,10.5])
            np.testing.assert_allclose(result['camera_xyz_mm'],[22.5,5,1000],atol=.002)
            self.assertEqual(result['coordinate_frame'],'camera_rgb_optical')
            self.assertIsNone(result['stable'])
            self.assertLess(result['quality']['reprojection_error_px'],.001)

    def test_no_support_does_not_invent_camera_xyz(self):
        reader=self.require_reader()
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'capture.hibag';path.write_bytes(record());frame=reader(path)
            frame.depth_raw=np.zeros_like(frame.depth_raw)
            with self.assertRaises(package.GeometryNotReady):package.HibagCameraProjector().project(frame,[12,10])

    def test_pipeline_single_file_needs_no_exported_sidecars(self):
        self.require_reader()
        class Detector:
            def predict_array(self,image,source_name):
                return dict(success=True,detections=[dict(pixel_xy=[12.25,10.5],image_size_px=[21,21])])
        pipeline=package.CameraCornerPipeline(detector=Detector())
        self.assertTrue(hasattr(pipeline,'recognize_hibag'),'缺少HIBAG统一流程入口')
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'capture.hibag';path.write_bytes(record())
            result=pipeline.recognize_hibag(path)
            self.assertTrue(result['camera_point_ready'])
            np.testing.assert_allclose(result['camera_xyz_mm'],[22.5,5,1000],atol=.002)
            self.assertEqual(len(list(Path(folder).iterdir())),1)


if __name__=='__main__':unittest.main()
