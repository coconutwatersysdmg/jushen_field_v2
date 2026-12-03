"""卡车角点：雷达WORLD引导目标 -> 完成拍照 -> YOLO Pose像素识别。"""
from .detector import CornerPoseDetector, extract_pose_detections
from .workflow import GuidedCornerWorkflow, build_capture_plan

__all__ = ['CornerPoseDetector','extract_pose_detections','GuidedCornerWorkflow','build_capture_plan']

from .capture_io import scan_capture_folder,load_organized_ply
from .camera_geometry import CameraCoordinateProjector,GeometryNotReady,aggregate_camera_points
from .camera_pipeline import CameraCornerPipeline
__all__ += ['scan_capture_folder','load_organized_ply','CameraCoordinateProjector',
            'GeometryNotReady','aggregate_camera_points','CameraCornerPipeline']

from .hibag_reader import read_hibag,HibagFrame,HibagFormatError
from .hibag_geometry import HibagCameraProjector
__all__ += ['read_hibag','HibagFrame','HibagFormatError','HibagCameraProjector']
