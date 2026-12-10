"""Background decoding, resident Hik Pose and phase-specific Mech YOLO models."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
from threading import RLock
from time import perf_counter

from PySide6.QtCore import QObject, Signal


IMAGE_SUFFIXES={'.jpg','.jpeg','.png','.bmp','.tif','.tiff'}


def image_signature(path, *, file_stat=None):
    """A file version at its recorded path. A preserved copy can supply its original stat data."""
    path = Path(path).resolve()
    stat = file_stat if file_stat is not None else path.stat()
    return hashlib.sha256(f'{path}|{stat.st_size}|{stat.st_mtime_ns}'.encode('utf-8')).hexdigest()


def point_name(value):
    text=str(value).strip().upper()
    if text.startswith('P'):text=text[1:]
    return f'P{text}' if text in tuple(map(str,range(1,9))) else None


class CameraPoseRuntime:
    def __init__(self):
        self._detector=None;self._lock=RLock()
        from services.hik_world_geometry import HikWorldGeometry
        self.geometry=HikWorldGeometry()
        self._pallet=None

    @staticmethod
    def model_signature():
        from algorithm_modules.truck_corner_yolo_module.detector import load_config,DEFAULT_WEIGHTS
        config=load_config()
        config['actual_weights_sha256']=hashlib.sha256(DEFAULT_WEIGHTS.read_bytes()).hexdigest()
        return hashlib.sha256(json.dumps(config,sort_keys=True).encode('utf-8')).hexdigest()

    def process(self,job):
        import cv2
        import numpy as np
        path=Path(job['path']);started=perf_counter()
        if image_signature(path)!=job['signature']:raise ValueError('图像文件已更新')
        frame=None
        if path.suffix.lower()=='.hibag' and job['device']=='hik':
            from algorithm_modules.truck_corner_yolo_module.hibag_reader import read_hibag
            frame=read_hibag(path);bgr=frame.rgb_bgr
        else:bgr=cv2.imdecode(np.fromfile(path,dtype=np.uint8),cv2.IMREAD_COLOR)
        if bgr is None:raise ValueError('图像尚未完整写入或无法解码')
        prediction={};cached=False
        geometry={};mech_processed=False
        if job['device']=='hik':
            old=job.get('cached_prediction')
            if isinstance(old,dict):prediction=old;cached=True
            else:
                with self._lock:
                    if self._detector is None:
                        from algorithm_modules.truck_corner_yolo_module.detector import CornerPoseDetector
                        self._detector=CornerPoseDetector()
                    prediction=self._detector.predict_array(bgr,source_name=path)
        if job['device']=='mech' and job.get('run_algorithm') and job.get('phase') in ('pick','place'):
            from services.pallet_vision_runtime import PalletVisionRuntime
            from services.mech_field_samples import record_bundle,bundle_signature
            if self._pallet is None:self._pallet=PalletVisionRuntime()
            row=job.get('record') or {};phase=job['phase']
            model_version=self._pallet.model_signature(phase,job.get('material','auto'))
            if job.get('model_signature') not in (None,model_version):raise ValueError('模型版本已更新，等待重新处理')
            job=dict(job,model_signature=model_version)
            bundle=job.get('sample_bundle') or row.get('sample_bundle')
            if bundle is None:
                bundle=record_bundle(dict(row,**{phase+'_photo_path':str(path)}),phase)
            before=bundle_signature(bundle)
            cached=bool(job.get('cached_prediction'))
            from services.pallet_positions import pallet_number,monitoring_edge
            number=pallet_number(job.get('round_no') or row.get('round_no'))
            focus=monitoring_edge(number) if number is not None and phase=='place' else None
            prediction,bgr,geometry=self._pallet.process(bgr,phase,material=job.get('material','auto'),bundle=bundle,
                capture_pose=[row.get(phase+'_capture_'+axis) for axis in 'xyzr'],cached_prediction=job.get('cached_prediction'),focus_edge=focus)
            if bundle_signature(bundle)!=before:raise ValueError('深度或标定在处理期间更新，结果未采用')
            if self._pallet.model_signature(phase,job.get('material','auto'))!=model_version:raise ValueError('模型在识别期间更新，结果未采用')
            job=dict(job,bundle_signature=before,sample_bundle=bundle)
            mech_processed=True
        if image_signature(path)!=job['signature']:raise ValueError('图像文件在识别期间更新，等待新图')
        if job['device']=='hik':
            best=next(iter(prediction.get('detections') or []),None)
            geometry=self.geometry.convert(best,job.get('record') or {},frame=frame)
        if job['device']=='mech' and not mech_processed and bgr.shape[1]>bgr.shape[0]:
            bgr=cv2.rotate(bgr,cv2.ROTATE_90_CLOCKWISE)
        if job['device']=='mech' and max(bgr.shape[:2])>1000:
            ratio=1000/max(bgr.shape[:2])
            bgr=cv2.resize(bgr,(round(bgr.shape[1]*ratio),round(bgr.shape[0]*ratio)),interpolation=cv2.INTER_AREA)
        elapsed=perf_counter()-started
        return dict(job=job,prediction=prediction,rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB),
                    elapsed_s=elapsed,from_cache=cached,error=None,world_result=geometry)


class CameraImageProcessor(QObject):
    completed=Signal(dict)

    def __init__(self,parent=None,runtime=None):
        super().__init__(parent);self.runtime=runtime or CameraPoseRuntime()
        # 海康、梅卡各走一条独立执行通道：一个设备慢或排队时不挡另一个。
        # 雷达有自己的 lidar 执行池，三线互不等待。
        self._pools={kind:ThreadPoolExecutor(max_workers=1,thread_name_prefix=f'camera-{kind}')
                     for kind in ('hik','mech')}
        self._pending={};self._lock=RLock();self._closed=False
        try:
            self.model_signature=self.runtime.model_signature()
        except (OSError, ValueError):
            # A missing detector asset still allows viewing the bound intensity image.
            self.model_signature=None

    def submit(self,job):
        with self._lock:
            if self._closed:return
            pool=self._pools.get(job.get('device')) or self._pools['hik']
            future=pool.submit(self.runtime.process,dict(job));self._pending[future]=job
            future.add_done_callback(self._finished)

    def geometry_signature(self,record):return self.runtime.geometry.signature(record)

    def mech_model_signature(self,phase,material='auto'):
        from services.pallet_vision_runtime import PalletVisionRuntime
        return PalletVisionRuntime.model_signature(phase,material)

    def calibration_source(self):return self.runtime.geometry.profile()['source_name']

    def _finished(self,future):
        with self._lock:job=self._pending.pop(future,None)
        if future.cancelled() or job is None:return
        try:payload=future.result()
        except Exception as exc:payload=dict(job=job,error=f'{type(exc).__name__}: {exc}',prediction={},rgb=None,elapsed_s=None)
        with self._lock:
            if not self._closed:self.completed.emit(payload)

    def cancel_waiting(self):
        with self._lock:
            for future in list(self._pending):future.cancel()

    def cancel_mech_waiting(self,*,preview_only=False,scope=None,phase=None):
        with self._lock:
            for future,job in list(self._pending.items()):
                if job.get('device')!='mech':continue
                if preview_only and not (job.get('record') or {}).get('_sample_preview'):continue
                if scope is not None and job.get('run_id')!=scope:continue
                if phase is not None and job.get('phase')!=phase:continue
                future.cancel()

    def shutdown(self):
        with self._lock:self._closed=True
        for pool in self._pools.values():pool.shutdown(wait=False,cancel_futures=True)
