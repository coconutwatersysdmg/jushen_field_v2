"""Calibrated RGB/depth reprojection and camera-to-PLC-base coordinates, in mm."""
from pathlib import Path
import json
import numpy as np
import cv2

DEFAULT_PROFILE=Path(__file__).resolve().parents[1]/'camera_config/mech_calibration.json'


def pose_matrix(values):
    v=np.asarray(values,dtype=float)
    if v.shape!=(7,) or not np.isfinite(v).all():raise ValueError('缺少有效的XYZ(m)+四元数WXYZ')
    t=v[:3]*1000;w,x,y,z=v[3:];norm=np.linalg.norm(v[3:])
    if abs(norm-1)>.01:raise ValueError('拍照或标定四元数无效')
    w,x,y,z=np.array([w,x,y,z])/norm
    T=np.eye(4);T[:3,3]=t
    T[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
              [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
              [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    return T


def decode_depth(path):
    image=cv2.imdecode(np.fromfile(path,dtype=np.uint8),cv2.IMREAD_UNCHANGED)
    if image is None:raise ValueError('同步深度图无法读取')
    if image.dtype==np.uint8 and image.ndim==3 and image.shape[2]==4:
        return np.ascontiguousarray(image).view('<f4').reshape(image.shape[:2])
    if image.ndim==2 and image.dtype in (np.float32,np.float64):return image
    raise ValueError('需要厂商32FC1或8UC4编码的毫米深度，不能使用灰度/彩色预览')


def _intrinsic(data):
    fx,fy,cx,cy=map(float,data['intrinsic']);K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
    if not np.isfinite(K).all() or min(fx,fy)<=0:raise ValueError('相机内参无效')
    return K,np.asarray(data.get('dist_coefficients',[0]*5),dtype=float)


def locate_pick_center(prediction,bundle,rgb_size,rotated,capture_pose=None):
    base=dict(world_ready=False,world_xyz_mm=None,coordinate_frame='plc_base',unit='mm')
    try:
        if not prediction.get('success'):raise ValueError(prediction.get('failure_reason') or '插孔定位未通过复核')
        from services.mech_depth_projection import CalibratedDepth
        projection=CalibratedDepth(bundle,rgb_size,rotated,capture_pose)
        from services.mech_pick_radius import locate_with_nearby_depth
        value=locate_with_nearby_depth(projection,prediction)
        message=(f'圆形邻域{value["search_radius_px"]}px借用表面深度；保留原二维中点，换算世界XYZ(mm)' if value['depth_borrowed'] else '中点实体深度稳定，按原二维中点换算世界XYZ(mm)')
        base.update(value,world_ready=True,status='ready',message=message,
            calibration=projection.bundle.get('extri_path') or str(DEFAULT_PROFILE))
    except (ValueError,KeyError,TypeError,OSError,cv2.error) as exc:
        base.update(status='not_ready',message=str(exc))
    return base


def summarize_outward(objects):
    """Unknown edges cannot certify zero, or a complete maximum, as safe."""
    targets=[obj for obj in objects if obj.get('kind') in ('cargo','upper_pallet')]
    known=[]
    for obj in targets:
        value=obj.get('offset_mm')
        if value is not None and not isinstance(value,bool) and np.isfinite(value):
            signed=float(value)
            if abs(signed)<1e-8:signed=0.
            known.append((signed,obj))
    complete=any(obj.get('kind')=='cargo' for obj in targets) and len(known)==len(targets)
    maximum=max((max(0.,v) for v,_ in known),default=None)
    worst=max(known,key=lambda pair:pair[0])[1] if maximum is not None and maximum>0 else {}
    return dict(max_outward_mm=maximum if complete else None,observed_max_outward_mm=maximum,
        max_outward_complete=complete,has_outward=True if maximum is not None and maximum>0 else False if complete else None,
        worst_object_key=worst.get('key'),worst_object_kind=worst.get('kind'),worst_object_index=worst.get('index'))


def measure_stack_offsets(prediction,bundle,rgb_size,rotated,capture_pose=None,*,focus_edge=None):
    """Select in 2D first, then estimate only that candidate's lateral offset."""
    from services.mech_lateral_offset import measure_lateral_candidate
    return measure_lateral_candidate(prediction,bundle,rgb_size,rotated,capture_pose,focus_edge=focus_edge)
