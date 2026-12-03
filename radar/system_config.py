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
        "truck_rotation_z_deg": -1.0,
        "geometry_scheme": 2,
        "height_scheme": "A",
        "height_length_start_fraction": 0.05,
        "height_width_start_fraction": 0.05,
        "single_height_length_fraction": 0.60,
        "high_height_length_fraction": 0.80,
        "low_height_length_fraction": 0.40,
        "single_height_width_fraction": 0.90,
        "high_low_height_width_fraction": 0.90,
    },
    "devices": {},
    "plc": {"ack_timeout_ms": 5000},
}


def get_system_config() -> dict[str, Any]:
    return deepcopy(SYSTEM_CONFIG)
