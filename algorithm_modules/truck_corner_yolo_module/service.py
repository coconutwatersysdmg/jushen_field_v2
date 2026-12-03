"""Thin compatibility adapter for the software's existing corner service API."""
from .detector import CornerPoseDetector,DEFAULT_WEIGHTS,load_config
from .workflow import GuidedCornerWorkflow
from services.corner_recognition_service import CornerRecognitionService as ExistingCornerService

class TruckCornerRecognitionService(ExistingCornerService):
    def __init__(self,model_path=None,confidence=None,imgsz=None,device=None,result_root=None):
        config=load_config()
        confidence=config['confidence'] if confidence is None else confidence
        imgsz=config['imgsz'] if imgsz is None else imgsz
        device=config['device'] if device is None else device
        super().__init__(model_path=model_path or DEFAULT_WEIGHTS,confidence=confidence,imgsz=imgsz,
            device=device,result_root=result_root)
        self.pose_detector=CornerPoseDetector(self.model_path,confidence,imgsz,device)
        self.guided_workflow=GuidedCornerWorkflow(self.pose_detector)

    def _predict_one(self,image_path):return self.pose_detector.predict_one(image_path)

    def prepare_capture_plan(self,radar_result,output_path=None):
        return self.guided_workflow.prepare(radar_result,output_path)

    def recognize_guided_captures(self,plan,captures,output_path=None):
        return self.guided_workflow.recognize_captures(plan,captures,output_path)

    def recognize_visual_only(self,image_source,expected_corner_ids,result_tag='cargo'):
        ids=list(map(str,expected_corner_ids))
        if len(ids) not in (4,6,8) or len(set(ids))!=len(ids):raise ValueError('角点必须为4/6/8个不重复Pn')
        folder=self._create_result_dir(result_tag)
        points=self.recognize_image_points(image_source,ids,output_dir=folder)
        result=dict(success=True,recognition_source='yolo_pose_keypoint_visual_only',model_path=str(self.model_path),
            model_task='pose',corner_ids=ids,image_points=points,result_dir=str(folder),
            result_image_paths_by_point={pid:points[pid].get('result_image','') for pid in ids},
            physical_image_count=len({str(p) for value in image_source.values() for p in self._normalize_sources(value)}),
            camera_world_points={},final_world_ready=False,radar_used_for_final_geometry=False,
            message=f'{len(ids)}个角点已按Pose关键点识别；精确WORLD坐标等待同步深度与相机标定转换')
        from .workflow import save_json
        save_json(folder/'pose_pixel_result.json',result)
        return result

    def recognize(self,*args,**kwargs):
        # Legacy API retains its original radar-reference XYZ fields. Mark their
        # provenance explicitly; the new guided API never presents them as camera XYZ.
        result=super().recognize(*args,**kwargs)
        result.update(model_task='pose',pixel_source='yolo_pose_keypoint',
            world_points_source='radar_coarse_reference',camera_world_points={},final_world_ready=False)
        return result
