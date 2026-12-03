# -*- coding: utf-8 -*-
"""现场算法门面：仅 PointNet 点云 + 角点 YOLO（与 jushenzhineng_v3 field 一致，不含实验室算法）。"""
from __future__ import annotations

from copy import deepcopy
from typing import Any

from algorithm_modules.truck_corner_yolo_module.service import TruckCornerRecognitionService as CornerRecognitionService
from services.point_cloud_processing_service import PointCloudProcessingService


class FieldAlgoFacade:
    def __init__(self) -> None:
        self.point_cloud = PointCloudProcessingService()
        self.corner = CornerRecognitionService()

    def radar_process(self, pcd_path: str, result_tag: str = "field") -> dict[str, Any]:
        result = self.point_cloud.process_file(pcd_path, result_tag=result_tag)
        result["radar_raw_board_analysis_reference_only"] = {
            "board_mode": result.get("board_mode"),
            "vehicle_classification": deepcopy(result.get("vehicle_classification")),
            "boards": deepcopy(result.get("boards")),
            "first_workface_loading_plan": deepcopy(result.get("first_workface_loading_plan")),
        }
        return result

    def corner_image_recognize(
        self,
        image_paths_by_point: dict,
        corner_ids: list[str],
        result_tag: str = "field",
    ) -> dict[str, Any]:
        return self.corner.recognize_visual_only(
            image_source=image_paths_by_point,
            expected_corner_ids=corner_ids,
            result_tag=result_tag,
        )

    def corner_capture_plan(self, radar_result: dict, output_path=None):
        """雷达WORLD粗角点 -> 本次拍照搜索目标；不触发设备。"""
        return self.corner.prepare_capture_plan(radar_result, output_path)

    def corner_guided_recognize(self, plan: dict, captures: dict, output_path=None):
        """照片保存且绑定本次plan_id/Pn后，调用YOLO Pose识别。"""
        return self.corner.recognize_guided_captures(plan, captures, output_path)
