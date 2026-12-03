# -*- coding: utf-8 -*-
"""雷达算法所需的最小系统配置（从原项目 config/system_config.py 裁出）。

只包含 point_cloud_processing_service 真正读取的字段，避免把老项目的
feature_switches / external_devices_config 连带迁移过来。
"""
from __future__ import annotations

from copy import deepcopy
from typing import Any


SYSTEM_CONFIG: dict[str, Any] = {
    "point_cloud": {
        # 与 vision_config/system_config.py 的最终算法参数保持一致
        "head_transverse_angle_limit_deg": 3.0,
        "geometry_floor_isolation_filter": True,
        "device": "auto",
        # 高低板五标签 PointNet++ MSG：每组 98304 点，单次投票；单板走独立三分类模型
        "pointnet_num_point": 98304,
        "single_board_num_point": 98304,
        "pointnet_num_votes": 1,
        "support_decision_mode": "label4_detector",
        "truck_rotation_z_deg": -1.0,
        "geometry_scheme": 2,
        "height_scheme": "A",
        "height_length_start_fraction": 0.05,
        "height_width_start_fraction": 0.05,
        "single_height_length_fraction": 0.60,
        "high_height_length_fraction": 0.90,
        "low_height_length_fraction": 0.40,
        "single_height_width_fraction": 0.90,
        "high_low_height_width_fraction": 0.90,
    },
    "devices": {},
    "plc": {"ack_timeout_ms": 5000},
}


def get_system_config() -> dict[str, Any]:
    return deepcopy(SYSTEM_CONFIG)
