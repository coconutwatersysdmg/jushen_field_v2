"""One resident radar model per process; serialize requests and detach UI callbacks."""
from __future__ import annotations
import threading
import time
import tempfile
from pathlib import Path


class DemoPreempted(RuntimeError):
    """A disposable demo yielded at an existing pipeline progress checkpoint."""


class ResidentLidarRuntime:
    def __init__(self):
        self._lock = threading.RLock()
        self._service = None
        self._checkpoint_key = None
        self._metadata = {}
        self._load_count = 0

    @staticmethod
    def _key(service):
        path = service.checkpoint_path.resolve()
        stat = path.stat()
        return str(path), stat.st_mtime_ns, stat.st_size

    def prepare(self, progress=None):
        with self._lock:
            if self._service is not None and self._key(self._service) == self._checkpoint_key:
                return dict(self._metadata, reused=True, prepare_s=0.)
            from services.point_cloud_processing_service import PointCloudProcessingService
            start = time.perf_counter()
            if callable(progress):
                progress(1, '首次加载模型并准备显卡…')
            candidate = PointCloudProcessingService(progress_callback=progress)
            pipeline = candidate._ensure_pipeline()
            device = pipeline.segmenter.device
            device_name = str(device)
            gpu_name = None
            if device_name.startswith('cuda'):
                import torch
                gpu_name = torch.cuda.get_device_name(device)
                if callable(progress):
                    progress(2, '显卡模型预热…')
                pipeline.segmenter.warmup()
            candidate.progress_callback = None
            pipeline.progress_callback = None
            self._service = candidate
            self._checkpoint_key = self._key(candidate)
            self._load_count += 1
            self._metadata = dict(device=device_name, gpu_name=gpu_name, resident=True,
                                  model_load_count=self._load_count,
                                  initial_load_and_warmup_s=round(time.perf_counter()-start, 6))
            return dict(self._metadata, reused=False, prepare_s=self._metadata['initial_load_and_warmup_s'])

    def process_file(self, path, *, progress=None, result_tag='radar_view', result_root=None):
        with self._lock:
            metadata = self.prepare(progress)
            service = self._service
            service.progress_callback = progress
            service._pipeline.progress_callback = progress
            try:
                result = service.process_file(path, result_tag=result_tag, result_root=result_root)
                result['model_runtime'] = metadata
                return result
            finally:
                # Never keep a deleted Qt worker/signal alive in the resident model.
                service.progress_callback = None
                service._pipeline.progress_callback = None

    def process_demo_file(self, path, *, progress=None):
        """Run the same model, return RAM cloud, retain no result artifacts.

        The existing pipeline exports only into an owned temporary directory.
        Read its full cloud into memory and clean that directory before return.
        No database service is involved, and the normal result root is restored.
        """
        import numpy as np
        with self._lock:
            metadata=self.prepare(progress)
            service=self._service
            original_root=service.result_root
            def report(value,message):
                if callable(progress):
                    progress(min(value,97),'准备演示显示…' if value>=95 else message)
            try:
                with tempfile.TemporaryDirectory(prefix='jushen-lidar-demo-') as temporary:
                    root=Path(temporary).resolve()
                    assert root.parent==Path(tempfile.gettempdir()).resolve()
                    service.result_root=root
                    service.progress_callback=report
                    service._pipeline.progress_callback=report
                    result=service.process_file(path,result_tag='temporary_demo')
                    report(98,'读取演示点云到内存…')
                    cloud=np.loadtxt(result['segmented_cloud_path'],ndmin=2)
                    if cloud.shape[1]!=4:raise ValueError('演示点云缺少 XYZ/标签列')
                    xyz=cloud[:,:3].astype(np.float32);labels=cloud[:,3].astype(np.int32)
                    artifact_keys={'result_dir','result_json_path','segmented_cloud_path'}
                    def clean(value):
                        if isinstance(value,dict):return {k:clean(v) for k,v in value.items() if k not in artifact_keys}
                        if isinstance(value,list):return [clean(v) for v in value]
                        if isinstance(value,str) and (value==str(root) or value.startswith(str(root)+'\\') or value.startswith(str(root)+'/')):return None
                        return value
                    result=clean(result)
                # Temp outputs have already gone; the renderer owns only arrays.
                if callable(progress):progress(100,'演示完成（未保存）')
                result.update(_demo_cloud=(xyz,labels),persisted=False,input_source='manual',model_runtime=metadata)
                return result
            finally:
                service.result_root=original_root
                service.progress_callback=None
                service._pipeline.progress_callback=None


_RUNTIME = ResidentLidarRuntime()


def get_lidar_runtime():
    return _RUNTIME
