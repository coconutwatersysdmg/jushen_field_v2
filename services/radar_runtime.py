"""One resident radar model per process; serialize requests and detach UI callbacks."""
from __future__ import annotations
import threading
import time


class ResidentRadarRuntime:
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

    def process_file(self, path, *, progress=None, result_tag='radar_view'):
        with self._lock:
            metadata = self.prepare(progress)
            service = self._service
            service.progress_callback = progress
            service._pipeline.progress_callback = progress
            try:
                result = service.process_file(path, result_tag=result_tag)
                result['model_runtime'] = metadata
                return result
            finally:
                # Never keep a deleted Qt worker/signal alive in the resident model.
                service.progress_callback = None
                service._pipeline.progress_callback = None


_RUNTIME = ResidentRadarRuntime()


def get_radar_runtime():
    return _RUNTIME
