# -*- coding: utf-8 -*-
from __future__ import annotations
from copy import deepcopy

from services.pallet_hole_recognition_service import PalletHoleRecognitionService
from services.pallet_cargo_offset_service import PalletCargoOffsetService
from services.point_cloud_processing_service import PointCloudProcessingService
from algorithm_modules.truck_corner_yolo_module.service import TruckCornerRecognitionService as CornerRecognitionService
from services.field_camera_transform import CameraWorldTransform
from pathlib import Path


class AlgorithmFacade:
    """已接入算法的统一门面。

    注意：雷达 point_cloud 的 board_mode / loading_plan 不再作为最终装载规划依据；
    它们即使由旧模块返回，也只保存在原始结果中。最终板型和区域由相机 WORLD 角点计算。

    现场使用 PointNet 点云、角点 YOLO 与传统插孔识别。
    """
    def __init__(self):
        self.pallet_hole = PalletHoleRecognitionService()
        self.offset = PalletCargoOffsetService()
        self.point_cloud = PointCloudProcessingService()
        self.corner = CornerRecognitionService()
        self._camera_transform = None
        self._traditional_fork_hole: TraditionalForkHoleService | None = None


    def _traditional_fork_hole_service(self) -> TraditionalForkHoleService:
        if self._traditional_fork_hole is None:
            # Keep optional fork-hole dependencies from blocking corner-module imports.
            from services.traditional_fork_hole_service import TraditionalForkHoleService
            self._traditional_fork_hole = TraditionalForkHoleService()
        return self._traditional_fork_hole

    def pre_pick_offset(self, image_path: str, cargo: dict):
        return self.offset.detect(image_path, phase="pre_pick", cargo=cargo, result_tag=cargo.get("instance_id", "cargo"))

    def post_place_offset(self, image_path: str, cargo: dict):
        return self.offset.detect(image_path, phase="post_place", cargo=cargo, result_tag=cargo.get("instance_id", "cargo"))

    def pallet_hole_recognize(self, rgb_path: str, depth_path: str, cargo: dict):
        return self.pallet_hole.recognize(rgb_path, depth_path, result_tag=cargo.get("instance_id", "cargo"))

    def radar_process(self, locate_result: dict, cargo: dict):
        if locate_result.get("pcd_path"):
            result = self.point_cloud.process_file(locate_result["pcd_path"], result_tag=cargo.get("instance_id", "cargo"))
            result["radar_raw_board_analysis_reference_only"] = {
                "board_mode": result.get("board_mode"),
                "vehicle_classification": deepcopy(result.get("vehicle_classification")),
                "boards": deepcopy(result.get("boards")),
                "first_workface_loading_plan": deepcopy(result.get("first_workface_loading_plan")),
            }
            return result
        return deepcopy(locate_result)

    def corner_image_recognize(self, image_paths_by_point: dict, corner_ids: list[str], cargo: dict):
        return self.corner.recognize_visual_only(
            image_source=image_paths_by_point,
            expected_corner_ids=corner_ids,
            result_tag=cargo.get("instance_id", "cargo"),
        )



    def corner_capture_plan(self, radar_result: dict, output_path=None):
        """雷达WORLD粗角点 -> 本次拍照搜索目标；不触发设备。"""
        return self.corner.prepare_capture_plan(radar_result, output_path)

    def corner_guided_recognize(self, plan: dict, captures: dict, output_path=None):
        """照片保存且绑定本次plan_id/Pn后，调用YOLO Pose识别。"""
        return self.corner.recognize_guided_captures(plan, captures, output_path)

    def field_pallet_hole_recognize(self, capture: dict, cargo: dict):
        """现场插孔：传统 OpenCV 算法，输出相机坐标系 XYZ(mm)。"""
        return self._traditional_fork_hole_service().recognize_capture(capture)


    def field_camera_transform(self):
        if self._camera_transform is None:
            self._camera_transform = CameraWorldTransform.from_json(Path(__file__).resolve().parents[1] / "camera_config" / "camera_extrinsic.json")
        return self._camera_transform
