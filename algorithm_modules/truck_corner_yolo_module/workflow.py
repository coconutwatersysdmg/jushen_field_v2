"""Prepared orchestration interfaces. Hardware is supplied explicitly by the caller."""
from __future__ import annotations
from copy import deepcopy
from datetime import datetime,timezone
import json
import math
from pathlib import Path
import re
from uuid import uuid4
from .detector import CornerPoseDetector

def _xyz(value):
    if isinstance(value,dict):
        values=[value.get(axis,value.get(axis+'_mm')) for axis in ('x','y','z')]
    elif isinstance(value,(list,tuple)) and len(value)==3:values=value
    else:raise ValueError('雷达WORLD角点必须包含完整XYZ')
    if any(v is None or isinstance(v,bool) for v in values):raise ValueError('雷达角点XYZ缺失或无效')
    values=list(map(float,values))
    if not all(math.isfinite(v) for v in values):raise ValueError('雷达角点XYZ不能为NaN/Inf')
    return values

def build_capture_plan(radar_result):
    if not isinstance(radar_result,dict) or radar_result.get('success') is not True:
        raise ValueError('雷达处理未成功，不能生成拍照引导')
    if str(radar_result.get('coordinate_frame','')).lower()!='world':
        raise ValueError('引导目标要求已转换的WORLD坐标，不能把原始雷达坐标当成WORLD')
    if str(radar_result.get('coordinate_unit','')).lower()!='mm':raise ValueError('引导坐标单位必须为mm')
    if radar_result.get('geometry_status') in ('partial','unsupported','failed'):raise ValueError('雷达角点几何不完整')
    points=radar_result.get('world_points') or {}
    ids=list(radar_result.get('corner_ids') or sorted(points,key=lambda x:int(x[1:]) if re.fullmatch(r'P[1-8]',str(x)) else 99))
    if len(ids) not in (4,6,8) or len(set(ids))!=len(ids) or any(not re.fullmatch(r'P[1-8]',str(i)) for i in ids):
        raise ValueError('期望4/6/8个不重复Pn角点')
    plan_id=uuid4().hex
    return dict(schema_version='truck-corner-guidance/1.0',plan_id=plan_id,status='awaiting_capture',
        created_at=datetime.now(timezone.utc).isoformat(),coordinate_frame='world',coordinate_unit='mm',
        target_kind='radar_coarse_corner_search_target',is_robot_motion_command=False,
        corner_ids=ids,capture_sequence=[dict(index=i+1,plan_id=plan_id,point_id=pid,
            world_xyz_mm=_xyz(points.get(pid)),action='MOVE_NEAR_TARGET_WAIT_AND_CAPTURE',
            source='radar_coarse_guidance') for i,pid in enumerate(ids)],
        note='WORLD目标是角点附近的搜索目标，不是机器人末端指令；移动姿态和相机偏置由调用方已标定适配器处理。')

def save_json(path,payload):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temporary=path.with_name(path.name+'.writing')
    temporary.write_text(json.dumps(payload,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    temporary.replace(path)

class GuidedCornerWorkflow:
    def __init__(self,detector=None):self.detector=detector or CornerPoseDetector()

    def prepare(self,radar_result,output_path=None):
        plan=build_capture_plan(radar_result)
        if output_path:save_json(output_path,plan)
        return plan

    def recognize_capture(self,plan,point_id,capture):
        if plan.get('schema_version')!='truck-corner-guidance/1.0' or not plan.get('plan_id'):
            raise ValueError('拍照计划无效')
        if point_id not in plan.get('corner_ids',[]):raise ValueError('角点不属于本次计划')
        if not isinstance(capture,dict) or capture.get('success') is not True:
            raise ValueError('尚未确认拍照成功，不调用YOLO')
        if capture.get('plan_id')!=plan['plan_id'] or capture.get('point_id')!=point_id:
            raise ValueError('照片未绑定本次计划和Pn编号，拒绝串图')
        image=capture.get('rgb_path') or capture.get('image_path')
        if not image or not Path(image).is_file():raise ValueError('拍照图片未落盘，不调用YOLO')
        visual=self.detector.predict(image)
        target=next(t for t in plan['capture_sequence'] if t['point_id']==point_id)
        detections=visual.get('detections') or []
        return dict(success=bool(visual.get('success') and detections),plan_id=plan['plan_id'],point_id=point_id,
            radar_guidance_world_xyz_mm=deepcopy(target['world_xyz_mm']),
            image_point=deepcopy(detections[0]) if detections else None,visual=visual,
            capture_metadata=deepcopy(capture),camera_world_xyz_mm=None,final_world_ready=False,
            world_conversion_status='requires_synchronized_depth_and_matching_camera_calibration')

    def recognize_captures(self,plan,captures,output_path=None):
        if set(captures)!=set(plan['corner_ids']):raise ValueError('照片Pn集合与本次计划不一致')
        results={};used=set()
        for pid in plan['corner_ids']:
            capture=captures[pid];image=capture.get('rgb_path') or capture.get('image_path')
            if image:
                canonical=str(Path(image).resolve()).casefold()
                if canonical in used:raise ValueError('逐角点引导模式不能把同一照片重复分配给多个Pn')
                used.add(canonical)
            results[pid]=self.recognize_capture(plan,pid,capture)
        result=dict(success=all(r['success'] for r in results.values()),plan_id=plan['plan_id'],
            corner_ids=plan['corner_ids'],results=results,
            image_points={pid:r['image_point'] for pid,r in results.items() if r['success']},
            camera_world_points={},final_world_ready=False)
        if output_path:save_json(output_path,result)
        return result

    def run(self,pcd_path,lidar_processor,move_and_capture,output_dir):
        """Order: process LiDAR -> save guidance -> caller moves/captures -> detect.

        lidar_processor(path) returns the normalized existing software radar result.
        move_and_capture(target) must wait for arrival and a new saved photo, then
        return success, plan_id, point_id, image_path/rgb_path and actual pose.
        This module never imports or operates PLC/robot/camera hardware itself.
        """
        if not callable(lidar_processor) or not callable(move_and_capture):raise ValueError('需显式提供雷达和移动拍照回调')
        folder=Path(output_dir)
        if folder.exists() and any(folder.iterdir()):raise ValueError('请使用新的结果目录，避免混入旧照片')
        radar=lidar_processor(str(pcd_path));plan=self.prepare(radar,folder/'capture_guidance.json')
        results={};used=set()
        for target in plan['capture_sequence']:
            capture=move_and_capture(deepcopy(target))
            if not isinstance(capture,dict):raise ValueError('拍照回调必须返回元数据字典')
            image=capture.get('rgb_path') or capture.get('image_path')
            if image:
                image_key=str(Path(image).resolve()).casefold()
                if image_key in used:raise ValueError('不同Pn回调返回了同一照片')
                used.add(image_key)
            pid=target['point_id'];results[pid]=self.recognize_capture(plan,pid,capture)
            save_json(folder/'points'/f'{pid}.json',results[pid])
            if not results[pid]['success']:
                result=dict(success=False,plan_id=plan['plan_id'],failed_point=pid,results=results,final_world_ready=False)
                save_json(folder/'result.json',result);return result
        result=dict(success=True,plan_id=plan['plan_id'],corner_ids=plan['corner_ids'],results=results,
            image_points={pid:r['image_point'] for pid,r in results.items()},camera_world_points={},final_world_ready=False)
        save_json(folder/'result.json',result);return result
