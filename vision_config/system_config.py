# -*- coding: utf-8 -*-
"""系统总配置。

外接设备（PLC / 雷达 / 龙门架 / 相机 / 臂布局）已集中到：
  config/external_devices_config.py
现场改设备请改那个文件；本文件保留算法/数据库/流程类参数。
"""
from __future__ import annotations

from copy import deepcopy
from typing import Any, Dict

from vision_config.external_devices_config import (
    PLC,
    get_devices_section_for_system_config,
    sync_livox_mid360_json,
    sync_plc_gantry_settings_json,
)
import vision_config.feature_switches as feature_switches


SYSTEM_CONFIG: Dict[str, Any] = {
    "point_cloud": {
        "head_transverse_angle_limit_deg": 3.0,
        "geometry_floor_isolation_filter": True,
        "device": "auto",  # 有可用CUDA显卡时默认使用显卡；否则使用CPU。
        # 新训练高低板五标签PointNet++ MSG：仅XYZ，每组98304点，单次投票。
        "pointnet_num_point": 98304,
        # RANSAC判为单板时使用独立三分类模型，每组98304点。
        "single_board_num_point": 98304,
        "pointnet_num_votes": 1,
        "support_decision_mode": "label4_detector",
        # PointNet 提取/分割卡车后，绕 Z 轴旋转 XY，再进行角点与高度几何计算。
        "truck_rotation_z_deg": -1.0,
        # 边界拟合仅保留方案二；不再支持方案一或自动回退。
        "geometry_scheme": 2,
        # 高度取值方案A/B/C/D，与二维边界拟合分别控制。
        "height_scheme": "A",
        "height_length_start_fraction": 0.05,
        "height_width_start_fraction": 0.05,
        "single_height_length_fraction": 0.60,
        "high_height_length_fraction": 0.90,
        "low_height_length_fraction": 0.40,
        "single_height_width_fraction": 0.90,
        "high_low_height_width_fraction": 0.90,
    },
    "runtime": {
        # 设备模式 / Mock 开关来自 config/feature_switches.py（现场离线）
        "device_mode": feature_switches.DEVICE_MODE,
        "allow_demo_device_data": bool(feature_switches.ALLOW_DEMO_DEVICE_DATA),
        "allow_unimplemented_vision_measurement_zero": bool(
            feature_switches.ALLOW_UNIMPLEMENTED_VISION_MEASUREMENT_ZERO
        ),
        "run_profile": feature_switches.RUN_PROFILE,
    },
    "devices": get_devices_section_for_system_config(),
    "database": {
        "enabled": True,
        "driver": "mysql",
        "host": "127.0.0.1",
        "port": 3306,
        "database": "jushenzhineng",
        "user": "root",
        "password": "123456",
        "password_env": "JUSHEN_MYSQL_PASSWORD",
        "auto_start": False,
        "initialize_schema": False,
        "path": "workdir/vehicle_loading.db",
        "center_entity": "truck",
    },
    "pallet_cargo_offset": {
        "max_overhang_percent": 5.0,
        "reference_pallet_width_mm": 1200.0,
    },
    "camera_corner_world": {
        "depth_mode": "raw",
        "depth_sample_window": 5,
        "coarse_radar_warning_mm": 800.0,
    },
    "corner_review": {
        "enabled": bool(feature_switches.CORNER_REVIEW_ENABLED),
        "auto_accept_demo": bool(feature_switches.CORNER_REVIEW_AUTO_ACCEPT_DEMO),
    },
    "camera_board_geometry": {
        "row_length_mm": 1200.0,
        "high_low_height_threshold_mm": 80.0,
        "max_borrow_mm": 650.0,
        "min_second_section_remaining_mm": 600.0,
    },
    "plc": {
        "ack_timeout_ms": int(PLC.get("ack_timeout_ms", 5000)),
    },
}


def get_system_config() -> Dict[str, Any]:
    """返回系统配置深拷贝；devices 每次从外接设备配置刷新。"""
    # 将 Python 配置同步到第三方工具使用的 JSON
    try:
        sync_livox_mid360_json()
        sync_plc_gantry_settings_json()
    except Exception:
        pass
    cfg = deepcopy(SYSTEM_CONFIG)
    cfg["runtime"]["device_mode"] = feature_switches.DEVICE_MODE
    cfg["runtime"]["allow_demo_device_data"] = bool(feature_switches.ALLOW_DEMO_DEVICE_DATA)
    cfg["runtime"]["allow_unimplemented_vision_measurement_zero"] = bool(
        feature_switches.ALLOW_UNIMPLEMENTED_VISION_MEASUREMENT_ZERO
    )
    cfg["runtime"]["run_profile"] = feature_switches.RUN_PROFILE
    cfg["corner_review"] = {
        "enabled": bool(feature_switches.CORNER_REVIEW_ENABLED),
        "auto_accept_demo": bool(feature_switches.CORNER_REVIEW_AUTO_ACCEPT_DEMO),
    }
    cfg["devices"] = get_devices_section_for_system_config()
    cfg["plc"] = {"ack_timeout_ms": int(PLC.get("ack_timeout_ms", 5000))}
    return cfg
