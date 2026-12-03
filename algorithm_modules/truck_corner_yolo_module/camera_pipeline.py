"""Standalone RGB -> original-image keypoint -> camera XYZ. No hardware or WORLD transforms."""
from pathlib import Path
import json
import numpy as np
from .detector import CornerPoseDetector,load_config,MODULE_ROOT
from .capture_io import scan_capture_folder,load_capture_geometry
from .camera_geometry import CameraCoordinateProjector,GeometryNotReady,aggregate_camera_points


class CameraCornerPipeline:
    def __init__(self,detector=None,projector=None,config=None):
        self.detector=detector or CornerPoseDetector()
        self.config=dict(load_config().get('camera_geometry',{}) if config is None else config)
        options={k:self.config[k] for k in ('window_radius_px','min_points','max_spatial_rms_mm','max_extrapolation_px') if k in self.config}
        self.projector=projector or CameraCoordinateProjector(**options)

    def recognize_capture(self,capture,*,intrinsics=None,registration=None,geometry_unit=None,scale_mm=None,aligned_to_rgb=None):
        if isinstance(capture,(str,Path)):
            if Path(capture).suffix.lower()=='.hibag':return self.recognize_hibag(capture)
            raise ValueError('单文件输入仅支持.hibag；二维RGB请使用rgb_path记录')
        capture=dict(capture)
        if capture.get('hibag_path'):
            return self.recognize_hibag(capture['hibag_path'],point_id=capture.get('point_id','P1'),pose_id=capture.get('pose_id'))
        rgb=capture.get('rgb_path') or capture.get('image_path')
        if not rgb:raise ValueError('采集记录缺少原始RGB文件')
        visual=self.detector.predict(rgb);detections=visual.get('detections') or []
        result=dict(success=False,detection_success=bool(visual.get('success') and detections),
            capture_id=capture.get('capture_id'),camera_id=capture.get('camera_id'),point_id=capture.get('point_id','P1'),
            pose_id=capture.get('pose_id'),coordinate_frame=capture.get('camera_coordinate_frame','camera'),coordinate_unit='mm',
            camera_xyz_mm=None,camera_point_ready=False,stable=None,image_point=detections[0] if detections else None,
            visual=visual,status='not_detected',message='未识别到角点')
        if not result['detection_success']:return result
        try:
            def option(explicit,key):
                return explicit if explicit is not None else capture.get(key,self.config.get(key))
            intrinsics=option(intrinsics,'intrinsics');registration=option(registration,'registration')
            if isinstance(intrinsics,(str,Path)):
                path=Path(intrinsics);path=path if path.is_absolute() else MODULE_ROOT/path
                intrinsics=json.loads(path.read_text(encoding='utf-8-sig'))
            if isinstance(registration,(str,Path)):
                path=Path(registration);path=path if path.is_absolute() else MODULE_ROOT/path
                registration=np.load(path,allow_pickle=False)
            geometry=load_capture_geometry(capture)
            result['input_geometry']=dict(depth_preview_only=geometry['depth_preview_only'],geometry_grid_shape=geometry['geometry_grid_shape'])
            detection=detections[0]
            size=detection.get('image_size_px')
            if not size:raise ValueError('二维识别结果缺少原图尺寸')
            converted=self.projector.project(detection['pixel_xy'],size,
                xyz_map=geometry['xyz_map'],depth=geometry['depth'],
                intrinsics=intrinsics,registration=registration,
                geometry_unit=option(geometry_unit,'geometry_unit'),scale_mm=option(scale_mm,'scale_mm'),
                aligned_to_rgb=bool(option(aligned_to_rgb,'aligned_to_rgb')))
            result.update(success=True,camera_point_ready=True,camera_xyz_mm=converted['camera_xyz_mm'],
                geometry=converted,status='camera_point_ready',message='已获得空间过滤后的相机XYZ；多帧稳定性需固定相机位姿复查')
        except GeometryNotReady as error:
            result.update(status=error.code,message=str(error))
        return result

    def recognize_hibag(self,path,*,point_id='P1',pose_id=None,calibration_profile=None):
        from time import perf_counter
        from .hibag_reader import read_hibag
        from .hibag_geometry import HibagCameraProjector
        started=perf_counter();frame=read_hibag(path,profile=calibration_profile)
        read_seconds=perf_counter()-started
        visual=self.detector.predict_array(frame.rgb_bgr,source_name=frame.path)
        detections=visual.get('detections') or []
        result=dict(success=False,detection_success=bool(visual.get('success') and detections),
            source_type='hibag',source_path=str(frame.path),capture_id=frame.metadata['capture_id'],
            camera_id=frame.metadata['camera_id'],point_id=str(point_id),pose_id=pose_id,
            coordinate_frame='camera_rgb_optical',coordinate_unit='mm',camera_xyz_mm=None,
            camera_point_ready=False,stable=None,image_point=detections[0] if detections else None,
            visual=visual,status='not_detected',message='未识别到角点',
            capture_metadata=frame.metadata,embedded_calibration=frame.calibration_summary(),
            input_read_seconds=read_seconds)
        if not result['detection_success']:return result
        try:
            options=self.config.get('hibag_projector',{})
            started=perf_counter();converted=HibagCameraProjector(**options).project(frame,detections[0]['pixel_xy'])
            result.update(success=True,camera_point_ready=True,camera_xyz_mm=converted['camera_xyz_mm'],
                geometry=converted,status='camera_point_ready',geometry_seconds=perf_counter()-started,
                message='已从同一HIBAG的RGB、真实深度与内嵌标定获得RGB相机XYZ；固定同位姿多帧可另做稳定性检查')
        except GeometryNotReady as error:result.update(status=error.code,message=str(error))
        return result

    def recognize_folder(self,folder,**geometry_options):
        captures=scan_capture_folder(folder)
        if not captures:raise ValueError('目录中没有.hibag或*_RGB图像采集组')
        results=[self.recognize_capture(c,**geometry_options) for c in captures]
        return dict(success=all(r['camera_point_ready'] for r in results),captures=len(results),
            detection_count=sum(r['detection_success'] for r in results),
            camera_point_count=sum(r['camera_point_ready'] for r in results),results=results)

    def recognize_stable(self,captures,**geometry_options):
        captures=list(captures)
        paths=[str(Path(c.get('hibag_path') or c.get('rgb_path') or c.get('image_path') or '').resolve()).casefold() for c in captures]
        if len(paths)!=len(set(paths)):raise ValueError('多帧稳定性检查需要不同采集照片，不能重复使用同一文件')
        results=[self.recognize_capture(c,**geometry_options) for c in captures]
        try:result=aggregate_camera_points(results,min_frames=int(self.config.get('min_stable_frames',3)),
                                           max_spread_mm=float(self.config.get('max_temporal_spread_mm',5.)))
        except GeometryNotReady as error:result=dict(success=False,stable=False,camera_point_ready=False,camera_xyz_mm=None,status=error.code,message=str(error))
        result['frames']=results
        return result
