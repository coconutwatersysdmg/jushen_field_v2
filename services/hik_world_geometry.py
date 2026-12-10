"""MFA eye-in-hand calibration + synchronized camera geometry + actual PLC pose."""
from pathlib import Path
from hashlib import sha256
import json
import xml.etree.ElementTree as ET
import numpy as np

DEFAULT_PROFILE=Path(__file__).resolve().parents[1]/'camera_config/hik_hand_eye.json'


def _matrix_valid(value):
    T=np.asarray(value,dtype=float)
    if (T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1],atol=1e-8)
            or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=2e-5)
            or abs(np.linalg.det(T[:3,:3])-1)>2e-5):raise ValueError('标定变换不是有效的刚体矩阵')
    return T


def parse_mfa(path):
    path=Path(path);data=path.read_bytes();root=ET.fromstring(data)
    if root.find('.//CalibType').get('value')!='EyeInHand':raise ValueError('此接入要求眼在手上标定')
    system=root.find('.//SYS_CALIB_INFO')
    def matrix(name):
        node=system.find(name);r=node.find('RotMat');t=node.find('TVec');T=np.eye(4)
        T[:3,:3]=[[float(r.get(f'r{i}{j}')) for j in range(3)] for i in range(3)]
        T[:3,3]=[float(t.get(f't{i}')) for i in range(3)]
        return _matrix_valid(T)
    rgb=matrix('RTmatRgb2robot');inverse=matrix('RTmatRobot2rgb')
    if not np.allclose(rgb@inverse,np.eye(4),atol=1e-6):raise ValueError('MFA正反变换不一致')
    intrinsic=system.find('Intrins');distortion=system.find('Distort')
    return dict(source_name=path.name,source_sha256=sha256(data).hexdigest(),status='temporary_user_calibration',
        calibration_type='EyeInHand',coordinate_unit='mm',world_frame='world',
        robot_pose_convention='XYZR_Z_DEG',T_tool_rgb=rgb.tolist(),T_tool_depth=matrix('RTmatDepth2robot').tolist(),
        rgb_intrinsics={**{key:float(intrinsic.get(key)) for key in ('fx','fy','cx','cy')},
                        'distortion':[float(distortion.get(key,'0')) for key in ('k1','k2','p1','p2','k3')]},
        reported_translation_error_mm=float(system.find('CalibResult').get('translationError')),
        equation='P_world = T_world_tool(actual_capture_XYZR) @ T_tool_camera @ P_camera')


def actual_robot_matrix(pose):
    if isinstance(pose,dict) and 'T_world_tool' in pose:return _matrix_valid(pose['T_world_tool'])
    if isinstance(pose,dict):pose=[pose.get(key) for key in ('x','y','z','r')]
    value=np.asarray(pose,dtype=float)
    if value.shape!=(4,) or not np.isfinite(value).all():raise ValueError('缺少拍照瞬间实际PLC位姿XYZR')
    x,y,z,r=value;angle=np.deg2rad(r);c,s=np.cos(angle),np.sin(angle)
    return np.array([[c,-s,0,x],[s,c,0,y],[0,0,1,z],[0,0,0,1.]])


class HikWorldGeometry:
    def __init__(self,path=DEFAULT_PROFILE):self.path=Path(path);self._key=None;self._profile=None

    def profile(self):
        stat=self.path.stat();key=(stat.st_mtime_ns,stat.st_size)
        if key!=self._key:
            value=json.loads(self.path.read_text(encoding='utf-8-sig'))
            if value.get('calibration_type')!='EyeInHand' or value.get('coordinate_unit')!='mm':raise ValueError('海康手眼标定格式无效')
            _matrix_valid(value['T_tool_rgb']);_matrix_valid(value['T_tool_depth'])
            self._profile=value;self._key=key
        return self._profile

    @staticmethod
    def capture_meta(record):
        value=record.get('capture_meta_json') or {}
        return json.loads(value) if isinstance(value,str) else dict(value)

    def signature(self,record):
        from services.camera_pose_runtime import image_signature
        meta=self.capture_meta(record);parts=dict(profile=self.profile(),meta=meta,pose=[record.get(f'capture_{axis}') for axis in 'xyzr'])
        files={}
        for key in ('hibag_path','depth_path','pointcloud_path','xyz_map_path','registration'):
            path=meta.get(key)
            if isinstance(path,str):
                try:files[key]=image_signature(path)
                except OSError:files[key]='missing'
        parts['files']=files
        if meta.get('source_kind') == 'hik_vehicle_batch':
            # Previously these batches skipped float TIFF geometry and used raw PLC R.
            parts['field_geometry_version'] = 2
        return sha256(json.dumps(parts,sort_keys=True,default=str).encode('utf-8')).hexdigest()

    def camera_to_world(self,camera_xyz,pose,frame='camera_rgb_optical'):
        profile=self.profile();key={'camera_rgb_optical':'T_tool_rgb','camera_depth_optical':'T_tool_depth'}.get(frame)
        if key is None:raise ValueError('三维输入必须明确为RGB或深度相机坐标系')
        point=np.asarray(camera_xyz,dtype=float)
        if point.shape!=(3,) or not np.isfinite(point).all():raise ValueError('相机三维点无效')
        T=actual_robot_matrix(pose)@_matrix_valid(profile[key])
        return (T@np.r_[point,1.])[:3].tolist()

    def convert(self,detection,record,*,frame=None):
        result=dict(world_ready=False,world_xyz_mm=None,camera_xyz_mm=None,coordinate_frame='world',coordinate_unit='mm',status='geometry_required')
        if not detection:return dict(result,status='not_detected')
        try:
            profile=self.profile();meta=self.capture_meta(record)
            if frame is None and meta.get('hibag_path'):
                from algorithm_modules.truck_corner_yolo_module.hibag_reader import read_hibag
                frame=read_hibag(meta['hibag_path'])
            if frame is not None:
                from algorithm_modules.truck_corner_yolo_module.hibag_geometry import HibagCameraProjector
                if list(detection['image_size_px'])!=[frame.rgb_bgr.shape[1],frame.rgb_bgr.shape[0]]:
                    raise ValueError('当前RGB与配套HIBAG尺寸不一致')
                converted=HibagCameraProjector().project(frame,detection['pixel_xy'])
                coordinate_frame='camera_rgb_optical'
            elif (meta.get('source_kind') == 'hik_vehicle_batch'
                  and (Path(meta.get('xyz_map_path') or '').suffix.lower() in ('.tif', '.tiff')
                       or not meta.get('geometry_unit'))):
                from algorithm_modules.truck_corner_yolo_module.capture_io import load_hik_batch_xyz
                from algorithm_modules.truck_corner_yolo_module.camera_geometry import CameraCoordinateProjector
                xyz = load_hik_batch_xyz(meta, detection['image_size_px'], profile['rgb_intrinsics'])
                converted = CameraCoordinateProjector().project(
                    detection['pixel_xy'], detection['image_size_px'],
                    xyz_map=xyz, geometry_unit='mm', aligned_to_rgb=True)
                coordinate_frame = 'camera_rgb_optical'
            else:
                from algorithm_modules.truck_corner_yolo_module.capture_io import load_capture_geometry
                from algorithm_modules.truck_corner_yolo_module.camera_geometry import CameraCoordinateProjector
                geometry=load_capture_geometry(meta)
                intrinsic=meta.get('intrinsics')
                if intrinsic is None and meta.get('intrinsics_resolution'):
                    intrinsic=dict(profile['rgb_intrinsics'],resolution=meta['intrinsics_resolution'],status='temporary_user_calibration')
                registration=meta.get('registration')
                if isinstance(registration,str):registration=np.load(registration,allow_pickle=False)
                converted=CameraCoordinateProjector().project(detection['pixel_xy'],detection['image_size_px'],
                    xyz_map=geometry['xyz_map'],depth=geometry['depth'],intrinsics=intrinsic,
                    geometry_unit=meta.get('geometry_unit'),scale_mm=meta.get('scale_mm'),registration=registration,
                    aligned_to_rgb=bool(meta.get('aligned_to_rgb')))
                coordinate_frame=meta.get('camera_coordinate_frame') or ('camera_rgb_optical' if geometry['xyz_map'] is None else None)
            result['camera_xyz_mm']=converted['camera_xyz_mm']
            pose = meta.get('actual_robot_pose')
            if pose is None:
                pose = [record.get(f'capture_{axis}') for axis in 'xyzr']
                if meta.get('source_kind') == 'hik_vehicle_batch' and frame is None and pose[3] is not None:
                    # The site's DB200 corner-send encodes 90 degrees as 1090.
                    # Preserve the original receipt and convert only for this transform.
                    pose[3] = float(pose[3]) - 1000.
            world=self.camera_to_world(converted['camera_xyz_mm'],pose,coordinate_frame)
            result.update(world_ready=True,world_xyz_mm=world,status='world_point_ready',
                          calibration_source=profile['source_name'],calibration_sha256=profile['source_sha256'],geometry=converted)
        except (ValueError,OSError,KeyError,TypeError) as exc:
            result.update(status=getattr(exc,'code','world_not_ready'),message=str(exc))
        return result
