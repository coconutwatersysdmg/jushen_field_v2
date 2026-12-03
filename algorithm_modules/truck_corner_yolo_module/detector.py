"""Lazy, cached YOLO Pose detector. No camera/PLC calls and no import-time inference."""
from __future__ import annotations
from copy import deepcopy
from hashlib import sha256
import json
import math
from pathlib import Path
from threading import RLock
from time import perf_counter

MODULE_ROOT=Path(__file__).resolve().parent
DEFAULT_WEIGHTS=MODULE_ROOT/'model/best.pt'

def load_config():
    return json.loads((MODULE_ROOT/'config.json').read_text(encoding='utf-8-sig'))

def _tolist(value):
    if hasattr(value,'detach'):value=value.detach()
    if hasattr(value,'cpu'):value=value.cpu()
    return value.tolist() if hasattr(value,'tolist') else list(value)

def extract_pose_detections(result,image_path,confidence=.1,keypoint_confidence=.1,class_ids=(0,)):
    """Use the original-image Pose keypoint, never the bounding-box centre."""
    boxes=getattr(result,'boxes',None);keypoints=getattr(result,'keypoints',None)
    if boxes is None or len(boxes)==0:return []
    if keypoints is None:raise ValueError('此模块要求单关键点Pose结果，不能使用检测框中心代替角点')
    shape=getattr(result,'orig_shape',None)
    if shape is None or len(shape)<2:raise ValueError('识别结果缺少原始图像尺寸')
    height,width=int(shape[0]),int(shape[1])
    if min(height,width)<1:raise ValueError('原始图像尺寸无效')
    xyxy=_tolist(boxes.xyxy);scores=_tolist(boxes.conf);classes=_tolist(boxes.cls)
    points=_tolist(keypoints.data)
    if not(len(xyxy)==len(scores)==len(classes)==len(points)):raise ValueError('检测实例与关键点数量不一致')
    names=getattr(result,'names',{}) or {};detections=[]
    for bbox,score,cid,kpts in zip(xyxy,scores,classes,points):
        score=float(score);class_id=int(cid)
        if class_id not in class_ids or not math.isfinite(score) or not confidence<=score<=1:continue
        if len(kpts)!=1 or len(kpts[0])!=3:raise ValueError('模型每个实例必须输出一个[x,y,confidence]角点')
        x,y,kconf=map(float,kpts[0]);bbox=list(map(float,bbox))
        if len(bbox)!=4 or not all(math.isfinite(v) for v in [x,y,kconf,*bbox]):continue
        if not keypoint_confidence<=kconf<=1 or not(0<=x<width and 0<=y<height):continue
        detections.append(dict(x=x,y=y,pixel_xy=[x,y],confidence=score,keypoint_confidence=kconf,
            class_id=class_id,class_name=str(names.get(class_id,class_id)),bbox_xyxy=bbox,
            image=str(Path(image_path).resolve()),image_size_px=[width,height],pixel_source='yolo_pose_keypoint'))
    detections.sort(key=lambda d:(d['confidence'],d['keypoint_confidence']),reverse=True)
    return detections

class CornerPoseDetector:
    def __init__(self,model_path=None,confidence=None,imgsz=None,device=None,config=None,model_factory=None):
        self.config=deepcopy(load_config() if config is None else config)
        self.model_path=Path(model_path or DEFAULT_WEIGHTS).expanduser().resolve()
        self.confidence=float(self.config['confidence'] if confidence is None else confidence)
        self.imgsz=int(self.config['imgsz'] if imgsz is None else imgsz)
        self.device=self.config['device'] if device is None else device
        if not 0<self.confidence<=1 or self.imgsz<32:raise ValueError('无效的置信度或图像尺寸')
        self._factory=model_factory;self._model=None;self._lock=RLock();self.last_model_load_seconds=0.

    def _ensure_model(self):
        if self._model is not None:return self._model
        if not self.model_path.is_file():raise FileNotFoundError('角点模型不存在：'+str(self.model_path))
        expected=self.config.get('weights_sha256')
        if self.model_path==DEFAULT_WEIGHTS.resolve() and expected:
            if sha256(self.model_path.read_bytes()).hexdigest()!=expected:raise ValueError('角点模型SHA256与配置不符')
        factory=self._factory
        if factory is None:
            from ultralytics import YOLO
            factory=YOLO
        started=perf_counter();model=factory(str(self.model_path))
        if getattr(model,'task',None)!='pose':raise ValueError('当前权重不是YOLO Pose角点模型')
        head=model.model.model[-1]
        if list(getattr(head,'kpt_shape',[]))!=[1,3]:raise ValueError('角点模型必须为单关键点[1,3]')
        self._model=model;self.last_model_load_seconds=perf_counter()-started
        return model

    def predict(self,image_path):
        path=Path(image_path).expanduser().resolve()
        if not path.is_file():raise FileNotFoundError('拍照文件尚不存在：'+str(path))
        import cv2
        import numpy as np
        started=perf_counter();image=cv2.imdecode(np.fromfile(path,dtype=np.uint8),cv2.IMREAD_COLOR)
        if image is None:raise ValueError('图片不能解码：'+str(path))
        read_seconds=perf_counter()-started
        result=self.predict_array(image,source_name=path)
        result['image_read_seconds']=read_seconds
        return result

    def predict_array(self,image,source_name='<memory>'):
        import numpy as np
        image=np.asarray(image)
        if image.ndim!=3 or image.shape[2]!=3 or image.dtype!=np.uint8 or min(image.shape[:2])<1:
            raise ValueError('角点模型输入必须是原始uint8 BGR彩色图')
        with self._lock:
            was_loaded=self._model is not None;model=self._ensure_model()
            device=self.device
            if device=='auto':
                import torch
                device=0 if torch.cuda.is_available() else 'cpu'
            started=perf_counter()
            results=model.predict(source=np.ascontiguousarray(image),imgsz=self.imgsz,device=device,conf=self.confidence,
                iou=float(self.config['iou']),classes=self.config['class_ids'],max_det=int(self.config['max_det']),
                rect=bool(self.config.get('rect',True)),augment=False,verbose=False,save=False,save_txt=False)
            predict_seconds=perf_counter()-started
            detections=extract_pose_detections(results[0],source_name,self.confidence,float(self.config['keypoint_confidence']),
                tuple(self.config['class_ids'])) if results else []
            return dict(success=bool(detections),image_path=str(source_name),model_path=str(self.model_path),
                model_task='pose',detections=detections,candidate_count=len(detections),
                model_load_seconds=0. if was_loaded else self.last_model_load_seconds,
                image_read_seconds=0.,predict_seconds=predict_seconds,
                pixel_coordinate_frame='original_image',world_xyz_mm=None,
                message='已识别角点像素' if detections else '未检测到满足置信度条件的角点')

    def predict_one(self,image_path):return self.predict(image_path)['detections']
