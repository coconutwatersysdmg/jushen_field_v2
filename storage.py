# -*- coding: utf-8 -*-
"""MySQL 留底库，存储现场业务记录和从 PLC 采集的 DB200 原始数据。

业务层只依赖 insert/update/fetch/set_state 这几个方法，不再有 SQLite 概念。
首次启动会自动检查并补齐流程扩展字段（见 sync_mysql_extension.sql）。
"""
from __future__ import annotations

import json
import math
import re
import threading
from datetime import datetime
from hashlib import sha256
from typing import Any
from uuid import UUID

import pymysql
import pymysql.cursors

from config import (MYSQL_DATABASE, MYSQL_HOST, MYSQL_PASSWORD,
                    MYSQL_PORT, MYSQL_USER)
from services.db200_layout import AREAS, RADAR_PHOTO_FLAG, RADAR_SERIAL_WORD, TABLE_BY_AREA, VEHICLE_END_FLAG
from services.vehicle_serial import RUN_TABLES, SERIAL_FOR_RUN
from services import db200_vehicle_storage
from services.capture_archive_db import ARCHIVE_DDL, save_archive
from services.mechanical_views import DICTIONARY, DICTIONARY_DDL, VIEWS, install_views
from services.schema_comments import install_comments


def now_text() -> str:
    return datetime.now().isoformat(timespec="milliseconds")


def dumps(value: Any) -> str:
    return json.dumps(value, ensure_ascii=False)


TABLES = {
    "vehicle_run": {
        "run_id", "vehicle_type", "plate_no", "start_time", "end_time", "status",
    },
    "radar_measure": {
        "measure_id", "run_id", "high_low_board_flag", "has_dunnage", "has_front_baffle",
        "length", "width", "height", "deflection_angle", "front_board_length",
        "front_board_width", "front_board_height", "rear_board_length", "rear_board_width",
        "rear_board_height", "corners_json", "comp_axe1", "comp_axe2", "comp_ay",
        "point_cloud_path", "scan_time", "measured_at", "rough_corners_json",
        "hik_guide_json", "manual_compensation_json",
    },
    "hik_photo": {
        "photo_id", "run_id", "corner_no", "photo_path", "capture_x", "capture_y",
        "capture_z", "capture_r", "result_x", "result_y", "result_z", "result_r",
        "captured_at",
    },
    "pallet_task": {
        "pallet_id", "run_id", "round_no", "pick_photo_path", "pick_capture_x",
        "pick_capture_y", "pick_capture_z", "pick_capture_r", "pick_result_x",
        "pick_result_y", "pick_result_z", "pick_result_r", "place_capture_x",
        "place_capture_y", "place_capture_z", "place_capture_r", "place_photo_path",
        "pick_done", "started_at", "finished_at", "place_plc_json", "actual_pose_json",
        "deviation_json",
    },
    "verticality_check": {
        "check_id", "run_id", "pallet_id", "center_deflect_0", "center_deflect_1",
        "captured_at",
    },
    "transfer_log": {
        "transfer_id", "run_id", "pallet_id", "group_code", "step_code", "payload_json",
        "sent_at", "ack_received", "parse_status",
    },
    "mech_db200_compare": {
        "compare_id", "run_id", "pallet_id", "photo_path", "match_time",
        "our_x", "our_y", "our_z",
        "site_x", "site_y", "site_z",
        "our_capture_x", "our_capture_y", "our_capture_z",
        "site_capture_x", "site_capture_y", "site_capture_z",
    },
    "radar_db200_link": {
        "link_id", "run_id", "measure_id", "sample_key", "match_time",
        "scan_time", "db_received_at", "time_gap_s",
    },
    "radar_db200_compare": {
        "compare_id", "run_id", "measure_id", "sample_key", "corner_no",
        "match_time", "scan_time", "point_cloud_path",
        "our_x", "our_y", "our_z", "site_x", "site_y", "site_z",
    },
    "hik_db200_compare": {
        "compare_id", "run_id", "sample_key", "corner_no", "photo_id", "photo_path",
        "match_time", "our_x", "our_y", "our_z", "site_x", "site_y", "site_z",
    },
}

DATETIME_COLUMNS = {
    "vehicle_run": {"start_time", "end_time"},
    "radar_measure": {"scan_time", "measured_at"},
    "hik_photo": {"captured_at"},
    "pallet_task": {"started_at", "finished_at", "pick_captured_at", "place_captured_at"},
    "verticality_check": {"captured_at"},
    "transfer_log": {"sent_at"},
    "mech_db200_compare": {"match_time"},
    "radar_db200_link": {"match_time", "scan_time", "db_received_at"},
    "radar_db200_compare": {"match_time", "scan_time"},
    "hik_db200_compare": {"match_time"},
}

CREATE_SQL = {
    "vehicle_run": """
        CREATE TABLE IF NOT EXISTS `vehicle_run` (
          `run_id` INT NOT NULL AUTO_INCREMENT COMMENT '车次编号',
          `vehicle_type` VARCHAR(50) NULL COMMENT '车型：平板/高低板',
          `plate_no` VARCHAR(50) NULL COMMENT '车牌号',
          `start_time` DATETIME NULL COMMENT '开始时间',
          `end_time` DATETIME NULL COMMENT '结束时间',
          `status` VARCHAR(20) NULL COMMENT '进行中/已完成/中止',
          PRIMARY KEY (`run_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='车次表：一辆车一条'
    """,
    "radar_measure": """
        CREATE TABLE IF NOT EXISTS `radar_measure` (
          `measure_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL,
          `high_low_board_flag` TINYINT NULL,
          `has_dunnage` INT NULL,
          `has_front_baffle` INT NULL,
          `length` INT NULL,
          `width` INT NULL,
          `height` INT NULL,
          `deflection_angle` INT NULL,
          `front_board_length` INT NULL,
          `front_board_width` INT NULL,
          `front_board_height` INT NULL,
          `rear_board_length` INT NULL,
          `rear_board_width` INT NULL,
          `rear_board_height` INT NULL,
          `corners_json` VARCHAR(2000) NULL,
          `comp_axe1` INT NULL,
          `comp_axe2` INT NULL,
          `comp_ay` INT NULL,
          `point_cloud_path` VARCHAR(500) NULL,
          `scan_time` DATETIME NULL,
          `measured_at` DATETIME NULL,
          `rough_corners_json` VARCHAR(2000) NULL,
          `hik_guide_json` VARCHAR(2000) NULL,
          `manual_compensation_json` VARCHAR(500) NULL,
          PRIMARY KEY (`measure_id`), KEY `idx_radar_run` (`run_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='底板测量表：一辆车一条'
    """,
    "hik_photo": """
        CREATE TABLE IF NOT EXISTS `hik_photo` (
          `photo_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL,
          `corner_no` TINYINT NULL,
          `photo_path` VARCHAR(500) NULL,
          `capture_x` DOUBLE NULL,
          `capture_y` DOUBLE NULL,
          `capture_z` DOUBLE NULL,
          `capture_r` DOUBLE NULL,
          `result_x` DOUBLE NULL,
          `result_y` DOUBLE NULL,
          `result_z` DOUBLE NULL,
          `result_r` DOUBLE NULL,
          `captured_at` DATETIME NULL,
          PRIMARY KEY (`photo_id`), KEY `idx_hik_run` (`run_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='海康角点表：一个角点一条'
    """,
    "pallet_task": """
        CREATE TABLE IF NOT EXISTS `pallet_task` (
          `pallet_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL,
          `round_no` INT NULL,
          `pick_photo_path` VARCHAR(500) NULL,
          `pick_capture_x` DOUBLE NULL,
          `pick_capture_y` DOUBLE NULL,
          `pick_capture_z` DOUBLE NULL,
          `pick_capture_r` DOUBLE NULL,
          `pick_result_x` DOUBLE NULL,
          `pick_result_y` DOUBLE NULL,
          `pick_result_z` DOUBLE NULL,
          `pick_result_r` DOUBLE NULL,
          `place_capture_x` DOUBLE NULL,
          `place_capture_y` DOUBLE NULL,
          `place_capture_z` DOUBLE NULL,
          `place_capture_r` DOUBLE NULL,
          `place_photo_path` VARCHAR(500) NULL,
          `pick_done` TINYINT NULL,
          `started_at` DATETIME NULL,
          `finished_at` DATETIME NULL,
          `place_plc_json` VARCHAR(1000) NULL,
          `actual_pose_json` VARCHAR(1000) NULL,
          `deviation_json` VARCHAR(1000) NULL,
          PRIMARY KEY (`pallet_id`), KEY `idx_pallet_run` (`run_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='托盘作业表：一个托盘一条'
    """,
    "verticality_check": """
        CREATE TABLE IF NOT EXISTS `verticality_check` (
          `check_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL,
          `pallet_id` INT NULL,
          `center_deflect_0` INT NULL,
          `center_deflect_1` INT NULL,
          `captured_at` DATETIME NULL,
          PRIMARY KEY (`check_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='垂直度表：对应DB200视觉垂直度组'
    """,
    "transfer_log": """
        CREATE TABLE IF NOT EXISTS `transfer_log` (
          `transfer_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL,
          `pallet_id` INT NULL,
          `group_code` VARCHAR(30) NULL,
          `step_code` VARCHAR(30) NULL,
          `payload_json` VARCHAR(4000) NULL,
          `sent_at` DATETIME NULL,
          `ack_received` TINYINT NULL,
          `parse_status` VARCHAR(20) NULL,
          PRIMARY KEY (`transfer_id`), KEY `idx_transfer_run` (`run_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='下传记录表：每次下传一条'
    """,
    "mech_db200_compare": """
        CREATE TABLE IF NOT EXISTS `mech_db200_compare` (
          `compare_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL COMMENT '车次',
          `pallet_id` INT NULL COMMENT '托盘',
          `photo_path` VARCHAR(500) NULL COMMENT '本次计算用的照片',
          `match_time` DATETIME(3) NULL COMMENT '配对的叉取上升沿被本机采集的时间',
          `plc_sample_key` CHAR(36) CHARACTER SET ascii NULL UNIQUE COMMENT 'plc_db200_fork_send.sample_key',
          `plc_photo_hash` CHAR(64) CHARACTER SET ascii NULL UNIQUE COMMENT '规范化照片完整路径的SHA-256',
          `our_x` DOUBLE NULL COMMENT '本机算的插取点X(mm)',
          `our_y` DOUBLE NULL COMMENT '本机算的插取点Y(mm)',
          `our_z` DOUBLE NULL COMMENT '本机算的插取点Z(mm)',
          `site_x` DOUBLE NULL COMMENT 'DB200拍照结果坐标X(插取点,mm)',
          `site_y` DOUBLE NULL COMMENT 'DB200拍照结果坐标Y(插取点,mm)',
          `site_z` DOUBLE NULL COMMENT 'DB200拍照结果坐标Z(插取点,mm)',
          `our_capture_x` DOUBLE NULL COMMENT '本机拍照位X(mm，flange_pose换算)',
          `our_capture_y` DOUBLE NULL COMMENT '本机拍照位Y(mm，flange_pose换算)',
          `our_capture_z` DOUBLE NULL COMMENT '本机拍照位Z(mm，flange_pose换算)',
          `site_capture_x` DOUBLE NULL COMMENT 'DB200拍照位坐标X(mm)',
          `site_capture_y` DOUBLE NULL COMMENT 'DB200拍照位坐标Y(mm)',
          `site_capture_z` DOUBLE NULL COMMENT 'DB200拍照位坐标Z(mm)',
          PRIMARY KEY (`compare_id`), KEY `idx_cmp_run` (`run_id`), KEY `idx_cmp_time` (`match_time`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci
        COMMENT='梅卡本机插取点与DB200现场插取点比对：一个托盘一条'
    """,
    "radar_db200_link": """
        CREATE TABLE IF NOT EXISTS `radar_db200_link` (
          `link_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL COMMENT '车次',
          `measure_id` INT NULL COMMENT '本机radar_measure测量记录',
          `sample_key` CHAR(36) CHARACTER SET ascii NULL COMMENT 'DB200雷达采集批次',
          `match_time` DATETIME(3) NULL COMMENT 'DB200信号的received_at（本机钟），同时作为配对去重键',
          `scan_time` DATETIME NULL COMMENT '信号触发拉到的ITL文件名解析出的雷达工控机扫描时间',
          `db_received_at` DATETIME(3) NULL COMMENT 'DB200本机采集时间',
          `time_gap_s` DOUBLE NULL COMMENT 'received_at−scan_time秒数（含时钟差，仅留档不参与配对）',
          PRIMARY KEY (`link_id`), KEY `idx_radar_link_run` (`run_id`),
          KEY `idx_radar_link_time` (`match_time`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci
        COMMENT='雷达本机扫描与DB200现场雷达数据对应关系：一车一条'
    """,
    "radar_db200_compare": """
        CREATE TABLE IF NOT EXISTS `radar_db200_compare` (
          `compare_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL COMMENT '车次',
          `measure_id` INT NULL COMMENT '本机radar_measure测量记录',
          `sample_key` CHAR(36) CHARACTER SET ascii NULL COMMENT 'DB200雷达采集批次',
          `corner_no` TINYINT NULL COMMENT '角点序号1~8，与PLC坐标Xn/Yn/Zn对齐',
          `match_time` DATETIME(3) NULL COMMENT 'DB200信号的received_at（本机钟）',
          `scan_time` DATETIME NULL COMMENT 'ITL文件名解析的雷达工控机扫描时间',
          `point_cloud_path` VARCHAR(500) NULL COMMENT '本次计算用的点云文件',
          `our_x` DOUBLE NULL COMMENT '本机算法角点X(mm)',
          `our_y` DOUBLE NULL COMMENT '本机算法角点Y(mm)',
          `our_z` DOUBLE NULL COMMENT '本机算法角点Z(mm)',
          `site_x` DOUBLE NULL COMMENT 'DB200现场角点X(mm，坐标Xn)',
          `site_y` DOUBLE NULL COMMENT 'DB200现场角点Y(mm，坐标Yn)',
          `site_z` DOUBLE NULL COMMENT 'DB200现场角点Z(mm，坐标Zn)',
          PRIMARY KEY (`compare_id`),
          UNIQUE KEY `uq_radar_cmp` (`sample_key`, `corner_no`),
          KEY `idx_radar_cmp_run` (`run_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci
        COMMENT='雷达本机角点与DB200现场角点比对：一个角点一条，平板4条/高低板8条'
    """,
    "hik_db200_compare": """
        CREATE TABLE IF NOT EXISTS `hik_db200_compare` (
          `compare_id` INT NOT NULL AUTO_INCREMENT,
          `run_id` INT NULL COMMENT '车次，来自同一信号的hik_photo登记',
          `sample_key` CHAR(36) CHARACTER SET ascii NULL COMMENT 'plc_db200_corner_send.sample_key，一个信号一个角点',
          `corner_no` TINYINT NULL COMMENT '角点序号P1~P8，与PLC信号到达顺序一致',
          `photo_id` INT NULL COMMENT '本机hik_photo.photo_id',
          `photo_path` VARCHAR(500) NULL COMMENT '本次计算用的intensity照片',
          `match_time` DATETIME(3) NULL COMMENT 'DB200角点信号被本机采集的时间',
          `our_x` DOUBLE NULL COMMENT '本机算法世界坐标X(mm)',
          `our_y` DOUBLE NULL COMMENT '本机算法世界坐标Y(mm)',
          `our_z` DOUBLE NULL COMMENT '本机算法世界坐标Z(mm)',
          `site_x` DOUBLE NULL COMMENT 'DB200拍照结果坐标X(mm)',
          `site_y` DOUBLE NULL COMMENT 'DB200拍照结果坐标Y(mm)',
          `site_z` DOUBLE NULL COMMENT 'DB200拍照结果坐标Z(mm)',
          PRIMARY KEY (`compare_id`),
          UNIQUE KEY `uq_hik_cmp_sample` (`sample_key`),
          KEY `idx_hik_cmp_run` (`run_id`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci
        COMMENT='海康本机角点与DB200现场角点比对：一个角点信号一条，偏差现算不入库'
    """,
}

RESULT_EXTENSION_COLUMNS = {
    "radar_measure": {
        "source_captured_at": "DATETIME(3) NULL COMMENT '工控机源点云的实际扫描时间，无法可靠读取时为空'",
    },
    "hik_photo": {
        "shot_no": "TINYINT UNSIGNED NULL COMMENT '海康本车实际拍摄次序，平板 1 至 4，高低板 1 至 6'",
        "source_captured_at": "DATETIME(3) NULL COMMENT '工控机海康原图的拍摄时间，无法可靠读取时为空'",
        "match_status": "VARCHAR(32) NULL COMMENT '海康文件组与 PLC 角点事件的匹配依据或待核对状态'",
    },
    "pallet_task": {
        "pick_source_captured_at": "DATETIME(3) NULL COMMENT '工控机梅卡原始彩色图的拍摄时间，无法可靠读取时为空'",
        "pick_match_status": "VARCHAR(32) NULL COMMENT '叉取照片组与 PLC 信号的匹配依据或待核对状态'",
        "manual_observed_at": "DATETIME(3) NULL COMMENT '操作员选择或填写的放置后实际观测时间'",
        "manual_recorded_at": "DATETIME(3) NULL COMMENT '操作员提交放置后监测记录的本机时间'",
        "manual_operator": "VARCHAR(100) NULL COMMENT '放置后监测记录的登记人'",
        "manual_note": "TEXT NULL COMMENT '人工填写的放置后实测数据或观察说明'",
    },
}

EXTENSION_COLUMNS = {
    "vehicle_run": {
        "vehicle_serial": "SMALLINT NULL COMMENT 'PLC雷达流水号，1至30000循环'",
        "plc_endpoint": "VARCHAR(2048) NULL COMMENT '由该PLC采集流程建立的车次'",
    },
    "hik_photo": {
        "sample_key": "CHAR(36) NULL COMMENT 'DB200视觉角点信号sample_key'",
        "site_result_x": "DOUBLE NULL COMMENT 'DB200拍照结果坐标X(mm)'",
        "site_result_y": "DOUBLE NULL COMMENT 'DB200拍照结果坐标Y(mm)'",
        "site_result_z": "DOUBLE NULL COMMENT 'DB200拍照结果坐标Z(mm)'",
        "site_result_r": "DOUBLE NULL COMMENT 'DB200拍照结果坐标R(度)'",
        "capture_meta_json": "LONGTEXT NULL",
        "capture_image_signature": "CHAR(64) NULL",
        "world_result_json": "LONGTEXT NULL",
        "world_calibration_signature": "CHAR(64) NULL",
        "world_coordinate_frame": "VARCHAR(30) NULL",
        "camera_geometry_status": "VARCHAR(64) NULL",
        "pixel_u": "DOUBLE NULL COMMENT 'YOLO原图角点u像素'",
        "pixel_v": "DOUBLE NULL COMMENT 'YOLO原图角点v像素'",
        "pose_confidence": "DOUBLE NULL",
        "pose_elapsed_s": "DOUBLE NULL",
        "pose_status": "VARCHAR(20) NULL",
        "pose_error": "TEXT NULL",
        "pose_pixel_json": "LONGTEXT NULL",
        "pose_image_signature": "CHAR(64) NULL",
        "pose_model_signature": "CHAR(64) NULL",
    },
    "radar_measure": {
        "source_mode": "VARCHAR(12) NULL COMMENT 'automatic/manual'",
        "source_file_name": "VARCHAR(255) NULL COMMENT '原始点云文件名'",
        "file_signature": "CHAR(64) NULL COMMENT '提交时的文件版本'",
        "processing_status": "VARCHAR(20) NULL COMMENT 'queued/running/completed/partial/failed'",
        "processing_error": "TEXT NULL COMMENT '处理失败或复核原因'",
        "result_json_path": "VARCHAR(500) NULL COMMENT '完整算法结果文件'",
        "segmented_cloud_path": "VARCHAR(500) NULL COMMENT '完整分割点云文件'",
        "algorithm_result_json": "LONGTEXT NULL COMMENT '本软件完整计算结果'",
        "reference_result_json": "LONGTEXT NULL COMMENT '现场参考数据，未接入留空'",
        "comparison_json": "LONGTEXT NULL COMMENT '同坐标系下的比对结果，未对齐留空'",
        "rough_corners_json": "VARCHAR(2000) NULL DEFAULT NULL COMMENT '雷达粗角点留底'",
        "hik_guide_json": "VARCHAR(2000) NULL DEFAULT NULL COMMENT '海康引导坐标留底'",
        "manual_compensation_json": "VARCHAR(500) NULL DEFAULT NULL COMMENT '人工补偿汇总留底'",
    },
    "pallet_task": {
        "pick_capture_meta_json": "LONGTEXT NULL",
        "place_capture_meta_json": "LONGTEXT NULL",
        "pick_algorithm_result_json": "LONGTEXT NULL",
        "place_algorithm_result_json": "LONGTEXT NULL",
        "pick_algorithm_model_signature": "CHAR(64) NULL",
        "place_algorithm_model_signature": "CHAR(64) NULL",
        "pick_algorithm_image_signature": "CHAR(64) NULL",
        "place_algorithm_image_signature": "CHAR(64) NULL",
        "pick_site_xyzr_json": "VARCHAR(1000) NULL COMMENT '现场返回的插取点XYZR，与本软件结果分开'",
        "pick_captured_at": "DATETIME(3) NULL",
        "place_captured_at": "DATETIME(3) NULL",
        "pick_image_signature": "CHAR(64) NULL",
        "place_image_signature": "CHAR(64) NULL",
        "place_plc_json": "VARCHAR(1000) NULL DEFAULT NULL COMMENT '放货位PLC坐标'",
        "actual_pose_json": "VARCHAR(1000) NULL DEFAULT NULL COMMENT '货物实际位置'",
        "deviation_json": "VARCHAR(1000) NULL DEFAULT NULL COMMENT '实际位置与放货位偏差'",
    },
    "transfer_log": {
        "step_code": "VARCHAR(30) NULL DEFAULT NULL COMMENT '对应流程图步骤'",
    },
    "mech_db200_compare": {
        "plc_sample_key": "CHAR(36) CHARACTER SET ascii NULL UNIQUE COMMENT 'plc_db200_fork_send.sample_key'",
        "plc_photo_hash": "CHAR(64) CHARACTER SET ascii NULL UNIQUE COMMENT '规范化照片完整路径的SHA-256'",
        "our_capture_x": "DOUBLE NULL COMMENT '本机拍照位X(mm，flange_pose换算)'",
        "our_capture_y": "DOUBLE NULL COMMENT '本机拍照位Y(mm，flange_pose换算)'",
        "our_capture_z": "DOUBLE NULL COMMENT '本机拍照位Z(mm，flange_pose换算)'",
        "site_capture_x": "DOUBLE NULL COMMENT 'DB200拍照位坐标X(mm)'",
        "site_capture_y": "DOUBLE NULL COMMENT 'DB200拍照位坐标Y(mm)'",
        "site_capture_z": "DOUBLE NULL COMMENT 'DB200拍照位坐标Z(mm)'",
    },
}

for _table, _columns in RESULT_EXTENSION_COLUMNS.items():
    EXTENSION_COLUMNS[_table].update(_columns)

for _table in RUN_TABLES:
    EXTENSION_COLUMNS.setdefault(_table, {})["vehicle_serial"] = (
        "SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号'"
    )

for _table, _columns in EXTENSION_COLUMNS.items():
    TABLES[_table].update(_columns)

DATETIME_COLUMNS["radar_measure"].add("source_captured_at")
DATETIME_COLUMNS["hik_photo"].add("source_captured_at")
DATETIME_COLUMNS["pallet_task"].update(("pick_source_captured_at", "manual_observed_at", "manual_recorded_at"))
CREATE_SQL.update(ARCHIVE_DDL)
CREATE_SQL[DICTIONARY] = DICTIONARY_DDL
for _view, (_, _projection, _) in VIEWS.items():
    TABLES[_view] = {label for label, _, _ in _projection}

# DOUBLE can store every finite S7 REAL exactly, including on text-protocol reads.
_PLC_SQL_TYPES = {"Bool": "BOOLEAN", "Int": "SMALLINT", "DInt": "INT", "Real": "DOUBLE"}
_PLC_INT_BOUNDS = {"Int": (-32768, 32767), "DInt": (-2147483648, 2147483647)}
_PLC_REAL_MAX = float.fromhex("0x1.fffffep127")
_PLC_INSERT_SQL = {}

# Both records participate in the same transaction as the send/rev samples.
# The baseline starts with the first explicitly selected result for each source/group.
CREATE_SQL["plc_db200_result_state"] = """
    CREATE TABLE IF NOT EXISTS `plc_db200_result_state` (
        `source_group` BINARY(32) PRIMARY KEY,
        `last_sample_key` CHAR(36) CHARACTER SET ascii NULL
    ) ENGINE=InnoDB COMMENT='每一采集来源及数据组最近保留的结果'
"""
CREATE_SQL["plc_db200_result_receipt"] = """
    CREATE TABLE IF NOT EXISTS `plc_db200_result_receipt` (
        `source_group` BINARY(32) NOT NULL,
        `sample_key` CHAR(36) CHARACTER SET ascii NOT NULL,
        `archived` BOOLEAN NULL,
        PRIMARY KEY (`source_group`, `sample_key`)
    ) ENGINE=InnoDB COMMENT='采样重试时复用原归档决定'
"""
CREATE_SQL["plc_db200_vehicle_state"] = db200_vehicle_storage.STATE_DDL
CREATE_SQL["plc_db200_vehicle_receipt"] = db200_vehicle_storage.RECEIPT_DDL

for _area, _fields in AREAS.items():
    _table = TABLE_BY_AREA[_area]
    _radar = _area == "雷达数据send"
    _definitions = ",\n".join(
        f"`{field.name}` {_PLC_SQL_TYPES[field.plc_type]} NOT NULL "
        f"COMMENT 'DB200 {field.plc_type} {field.offset}'"
        for field in _fields
    )
    _metadata = {
        "vehicle_cycle_id": "INT NULL" + (" UNIQUE" if _radar else "") + " COMMENT '本周期的vehicle_run.run_id'",
        "vehicle_serial": "SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空'",
    }
    if _area.startswith("视觉引导叉取"):
        _metadata["pallet_seq"] = "INT UNSIGNED NULL COMMENT '本车第几个叉取上升沿，从1开始'"
    if _radar:
        _metadata["radar_data_at"] = "DATETIME(3) NULL COMMENT '本车首次观测到151.0时的雷达采集时间'"
    EXTENSION_COLUMNS[_table] = _metadata
    _meta_definitions = ",\n".join(f"`{col}` {spec}" for col, spec in _metadata.items())
    CREATE_SQL[_table] = f"""
        CREATE TABLE IF NOT EXISTS `{_table}` (
          `id` BIGINT UNSIGNED NOT NULL AUTO_INCREMENT,
          `sample_key` CHAR(36) CHARACTER SET ascii NOT NULL COMMENT '采样唯一标识',
          `endpoint` VARCHAR(2048) NOT NULL COMMENT '采集来源的 PLC 连接地址',
          `received_at` DATETIME(3) NOT NULL COMMENT '本机采集时间',
          {_definitions},
          {_meta_definitions},
          PRIMARY KEY (`id`), UNIQUE KEY `uq_sample_key` (`sample_key`),
          KEY `idx_received_at` (`received_at`)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='DB200 {_area}'
    """
    TABLES[_table] = {"id", "sample_key", "endpoint", "received_at", *(f.name for f in _fields), *_metadata}
    DATETIME_COLUMNS[_table] = {"received_at"}
    _columns = ["sample_key", "endpoint", "received_at", *(field.name for field in _fields)]
    _PLC_INSERT_SQL[_area] = (
        f"INSERT INTO `{_table}` ({', '.join(f'`{col}`' for col in _columns)}) "
        f"VALUES ({', '.join(['%s'] * len(_columns))}) "
        "ON DUPLICATE KEY UPDATE `id`=LAST_INSERT_ID(`id`)"
    )


def _valid_plc_value(plc_type: str, value: Any) -> bool:
    if plc_type == "Bool":
        return type(value) is bool
    if plc_type == "Real":
        return type(value) is float and math.isfinite(value) and abs(value) <= _PLC_REAL_MAX
    lower, upper = _PLC_INT_BOUNDS[plc_type]
    return type(value) is int and lower <= value <= upper


def _db200_rows(values_by_area: dict, endpoint: str, received_at: datetime,
                sample_key: str) -> dict[str, tuple]:
    """Validate and freeze every parameter before opening the transaction."""
    if not isinstance(values_by_area, dict) or not values_by_area:
        raise ValueError("DB200 采样至少需要一个有效区域")
    unknown = values_by_area.keys() - AREAS.keys()
    if unknown:
        raise ValueError(f"未知 DB200 区域 {unknown}")
    if not isinstance(endpoint, str) or not endpoint.strip() or len(endpoint) > 2048:
        raise ValueError("DB200 采样需要有效的 PLC 连接地址")
    if not isinstance(received_at, datetime) or received_at.year < 1000:
        raise ValueError("DB200 采样时间无效")
    if received_at.tzinfo is not None:
        received_at = received_at.astimezone().replace(tzinfo=None)
    received_at = received_at.replace(microsecond=received_at.microsecond // 1000 * 1000)
    if not isinstance(sample_key, str):
        raise ValueError("DB200 采样标识须为 UUID 字符串")
    key = str(UUID(sample_key))

    rows = {}
    # Every writer acquires table locks in the same order, including partial OPC UA reads.
    for area, fields in AREAS.items():
        if area not in values_by_area:
            continue
        values = values_by_area[area]
        if not isinstance(values, dict) or values.keys() != {field.name for field in fields}:
            raise ValueError(f"DB200 {area} 字段与定义不一致，无法保存")
        row = [key, endpoint, received_at]
        for field in fields:
            value = values[field.name]
            if not _valid_plc_value(field.plc_type, value):
                raise ValueError(f"DB200 {area}.{field.name} 不是有效的 {field.plc_type}")
            row.append(value)
        rows[area] = tuple(row)
    return rows


def _db200_comparisons(rows: dict, first_by_fields: dict) -> dict:
    comparisons = {}
    for area, names in first_by_fields.items():
        if area not in AREAS or not area.endswith("send"):
            raise ValueError(f"DB200 连续结果比较需要 send 区域: {area}")
        field_names = [f.name for f in AREAS[area]]
        if (not isinstance(names, (tuple, list)) or not names
                or len(set(names)) != len(names) or not set(names).issubset(field_names)):
            raise ValueError(f"DB200 {area} 的结果比较字段无效")
        if area in rows:
            record = dict(zip(field_names, rows[area][3:]))
            comparisons[area] = {name: record[name] for name in names}
    return comparisons


def _keep_db200_result(cursor, area: str, expected: dict, endpoint: str, key: str) -> bool:
    """Reserve this result under a per-source/group lock, including a durable retry decision."""
    # An endpoint is up to 2,048 Unicode characters, too large for an InnoDB key.
    scope = sha256((area + "\0" + endpoint).encode("utf-8")).digest()
    cursor.execute("INSERT INTO plc_db200_result_state (source_group) VALUES (%s) "
                   "ON DUPLICATE KEY UPDATE source_group=source_group", (scope,))
    cursor.execute("SELECT last_sample_key FROM plc_db200_result_state "
                   "WHERE source_group=%s FOR UPDATE", (scope,))
    last_key = cursor.fetchone()["last_sample_key"]

    # A retry can arrive after a different result has already advanced the baseline.
    cursor.execute("INSERT INTO plc_db200_result_receipt (source_group,sample_key) VALUES (%s,%s) "
                   "ON DUPLICATE KEY UPDATE archived=archived", (scope, key))
    cursor.execute("SELECT archived FROM plc_db200_result_receipt "
                   "WHERE source_group=%s AND sample_key=%s FOR UPDATE", (scope, key))
    archived = cursor.fetchone()["archived"]
    if archived is not None:
        return bool(archived)

    keep = True
    if last_key is not None:
        columns = ", ".join(f"`{name}`" for name in expected)
        cursor.execute(f"SELECT {columns} FROM `{TABLE_BY_AREA[area]}` "
                       "WHERE sample_key=%s FOR UPDATE", (last_key,))
        keep = cursor.fetchone() != expected
    if keep:
        cursor.execute("UPDATE plc_db200_result_state SET last_sample_key=%s "
                       "WHERE source_group=%s", (key, scope))
    cursor.execute("UPDATE plc_db200_result_receipt SET archived=%s "
                   "WHERE source_group=%s AND sample_key=%s", (keep, scope, key))
    return keep


_ORDER_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*(?:\s+(?:ASC|DESC))?$", re.I)


def _parse_dt(value: Any) -> Any:
    if isinstance(value, datetime) or value is None:
        return value
    if isinstance(value, str):
        text = value.strip()
        try:
            return datetime.fromisoformat(text.replace("Z", "+00:00"))
        except ValueError:
            for fmt in ("%Y-%m-%d %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S"):
                try:
                    return datetime.strptime(text, fmt)
                except ValueError:
                    continue
    return value


class Database:
    def __init__(self, database: str | None = None, *, result_schema_only: bool = False):
        self.database = database or MYSQL_DATABASE
        self._lock = threading.RLock()
        self._states: dict[str, Any] = {}
        self._conn = self._new_conn()
        if result_schema_only:
            self._ensure_result_schema()
        else:
            self._ensure_schema()

    def _new_conn(self):
        return pymysql.connect(
            host=MYSQL_HOST,
            port=MYSQL_PORT,
            user=MYSQL_USER,
            password=MYSQL_PASSWORD,
            database=self.database,
            charset="utf8mb4",
            cursorclass=pymysql.cursors.DictCursor,
            autocommit=True,
            connect_timeout=5,
            read_timeout=30,
            write_timeout=30,
        )

    def _ensure_schema(self) -> None:
        with self._lock:
            for table, ddl in CREATE_SQL.items():
                self._run_sql(ddl)
            for table, columns in EXTENSION_COLUMNS.items():
                cur = self._conn.cursor()
                try:
                    cur.execute(
                        "SELECT COLUMN_NAME FROM information_schema.COLUMNS "
                        "WHERE TABLE_SCHEMA=DATABASE() AND TABLE_NAME=%s",
                        (table,),
                    )
                    existing = {row["COLUMN_NAME"] for row in cur.fetchall()}
                finally:
                    cur.close()
                for column, definition in columns.items():
                    if column not in existing:
                        self._run_sql(f"ALTER TABLE `{table}` ADD COLUMN `{column}` {definition}")
                if table == "mech_db200_compare" and "plc_sample_key" not in existing:
                    self._run_sql("ALTER TABLE `mech_db200_compare` MODIFY COLUMN `match_time` "
                                  "DATETIME(3) NULL COMMENT '配对的叉取上升沿被本机采集的时间'")

            for table in RUN_TABLES:
                self._run_sql(f"UPDATE `{table}` AS t JOIN vehicle_run AS v ON v.run_id=t.run_id "
                              "SET t.vehicle_serial=v.vehicle_serial "
                              "WHERE t.vehicle_serial IS NULL AND v.vehicle_serial IS NOT NULL")

            for area, table in TABLE_BY_AREA.items():
                if area == "雷达数据send":
                    continue  # UNIQUE vehicle_cycle_id already indexes the radar record.
                indexes = self._run_sql(f"SHOW INDEX FROM `{table}` WHERE Key_name='idx_db200_vehicle'",
                                        fetch=True)
                if not indexes:
                    columns = "vehicle_cycle_id,pallet_seq" if area.startswith("视觉引导叉取") else "vehicle_cycle_id"
                    self._run_sql(f"ALTER TABLE `{table}` ADD INDEX idx_db200_vehicle ({columns})")

            # 旧版曾把现场的 16 位拍照位编号建为 BOOLEAN（MySQL TINYINT）。
            corner_table = TABLE_BY_AREA["视觉角点send"]
            legacy_column = self._run_sql(
                "SELECT 1 FROM information_schema.COLUMNS "
                "WHERE TABLE_SCHEMA=DATABASE() AND TABLE_NAME=%s AND COLUMN_NAME=%s "
                "AND DATA_TYPE='tinyint' AND IS_NULLABLE='NO'",
                (corner_table, "拍照位"), fetch=True)
            if legacy_column:
                self._run_sql(f"ALTER TABLE `{corner_table}` MODIFY COLUMN `拍照位` "
                              "SMALLINT NOT NULL COMMENT 'DB200 Int 102.0'")
            self._ensure_result_schema()

    def _ensure_result_schema(self):
        """Upgrade result reporting on an existing v2 database, without replaying PLC migrations or source DML."""
        with self._lock:
            for table in (*ARCHIVE_DDL, DICTIONARY):
                self._run_sql(CREATE_SQL[table])
            for table, columns in RESULT_EXTENSION_COLUMNS.items():
                existing = {row['COLUMN_NAME'] for row in self._run_sql(
                    'SELECT COLUMN_NAME FROM information_schema.COLUMNS '
                    'WHERE TABLE_SCHEMA=DATABASE() AND TABLE_NAME=%s', (table,), fetch=True)}
                additions = [f'ADD COLUMN `{col}` {definition}' for col,definition in columns.items()
                             if col not in existing]
                if additions:
                    self._run_sql(f'ALTER TABLE `{table}` '+', '.join(additions))
            if not self._run_sql("SHOW INDEX FROM capture_archive WHERE Key_name='uq_capture_event'",fetch=True):
                self._run_sql("ALTER TABLE capture_archive ADD UNIQUE KEY uq_capture_event(channel,event_key)")
            install_comments(self, CREATE_SQL, EXTENSION_COLUMNS)
            install_views(self)

    def save_field_result(self, run_id, pallet_id, group, step, payload):
        """按现场车次与物理点位更新一条本地留档，重复通知和重算共用同一条记录。"""
        encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        def save(cur):
            # Lock an existing owner row even for this vehicle's first result.
            cur.execute("SELECT vehicle_serial FROM vehicle_run WHERE run_id=%s FOR UPDATE", (run_id,))
            owner = cur.fetchone()
            if not owner:
                raise ValueError(f'未找到现场车次 {run_id}')
            serial = owner["vehicle_serial"]
            cur.execute("SELECT transfer_id,payload_json,pallet_id,vehicle_serial FROM transfer_log "
                        "WHERE run_id=%s AND step_code=%s AND parse_status=%s "
                        "ORDER BY transfer_id DESC LIMIT 1 FOR UPDATE", (run_id, step, "仅本地记录"))
            previous = cur.fetchone()
            if previous:
                if (previous["pallet_id"] != pallet_id or json.loads(previous["payload_json"]) != payload
                        or (previous["vehicle_serial"] is None and serial is not None)):
                    cur.execute("UPDATE transfer_log SET pallet_id=%s,payload_json=%s,sent_at=%s,"
                                "vehicle_serial=COALESCE(vehicle_serial,%s) WHERE transfer_id=%s",
                                (pallet_id, encoded, now_text(), serial, previous["transfer_id"]))
                return
            cur.execute("INSERT INTO transfer_log (run_id,vehicle_serial,pallet_id,group_code,step_code,"
                        "payload_json,sent_at,parse_status) VALUES (%s,%s,%s,%s,%s,%s,%s,%s)",
                        (run_id, serial, pallet_id, group, step, encoded, now_text(), "仅本地记录"))
        self._db200_transaction(save)

    def sync_capture_archive(self, *, run_id, channel, source_key, captured_at, event_key,
                             corner_no, pallet_seq, phase, archive_status, files):
        """幂等登记一个硬件采集组与已复制的源文件。跨车或跨任务归属冲突时整批回滚。"""
        return self._db200_transaction(lambda cur: save_archive(
            cur, run_id=run_id, channel=channel, source_key=source_key, captured_at=captured_at,
            event_key=event_key, corner_no=corner_no, pallet_seq=pallet_seq, phase=phase,
            archive_status=archive_status, files=files))

    def _run_sql(self, sql: str, params: tuple | list | None = None, fetch: bool = False):
        with self._lock:
            for attempt in (0, 1):
                try:
                    self._conn.ping(reconnect=True)
                    cur = self._conn.cursor()
                    try:
                        cur.execute(sql, params)
                        return cur.fetchall() if fetch else cur.lastrowid
                    finally:
                        cur.close()
                except (pymysql.err.OperationalError, pymysql.err.InterfaceError):
                    if attempt:
                        raise
                    try:
                        self._conn.close()
                    except Exception:
                        pass
                    self._conn = self._new_conn()

    def _check_table(self, table: str) -> None:
        if table not in TABLES:
            raise ValueError(f"未知数据表: {table}")

    def _check_columns(self, table: str, values: dict[str, Any]) -> None:
        unknown = set(values) - TABLES[table]
        if unknown:
            raise ValueError(f"{table} 不存在字段: {sorted(unknown)}")

    def _convert(self, table: str, values: dict[str, Any]) -> dict[str, Any]:
        dt_cols = DATETIME_COLUMNS.get(table, set())
        return {k: (_parse_dt(v) if k in dt_cols else v) for k, v in values.items()}

    def insert(self, table: str, values: dict[str, Any]) -> int:
        self._check_table(table)
        self._check_columns(table, values)
        if not values:
            raise ValueError("insert 不能为空")
        if table in RUN_TABLES and "vehicle_serial" in values:
            raise ValueError("业务记录的车号由所属 run_id 自动关联")
        cols = ",".join(f"`{c}`" for c in values)
        marks = ",".join(["%s"] * len(values))
        params = tuple(self._convert(table, values).values())
        if table in RUN_TABLES and values.get("run_id") is not None:
            cols += ",`vehicle_serial`"
            marks += "," + SERIAL_FOR_RUN
            params += (values["run_id"],)
        sql = f"INSERT INTO `{table}` ({cols}) VALUES ({marks})"
        return int(self._run_sql(sql, params))

    def save_db200_sample(self, area: str, values: dict, endpoint: str,
                          received_at: datetime, sample_key: str) -> int:
        """原样保存同一数据区的一次完整采样。重试同一标识返回原行的 id。"""
        rows = _db200_rows({area: values}, endpoint, received_at, sample_key)
        return int(self._run_sql(_PLC_INSERT_SQL[area], rows[area]))

    def save_db200_cycle(self, values_by_area: dict, endpoint: str, received_at: datetime,
                         sample_key: str, *, first_by_fields: dict | None = None) -> dict[str, int]:
        """在一个事务中保存本轮实际读到的区域，重试沿用同一采样标识。"""
        rows = _db200_rows(values_by_area, endpoint, received_at, sample_key)
        comparisons = _db200_comparisons(rows, first_by_fields or {})

        def store(cursor):
            ids, skipped = {}, set()
            for area, params in rows.items():
                if area in comparisons and not _keep_db200_result(
                        cursor, area, comparisons[area], endpoint, params[0]):
                    skipped.add(area.removesuffix("send") + "rev")
                    continue
                if area not in skipped:
                    cursor.execute(_PLC_INSERT_SQL[area], params)
                    ids[area] = int(cursor.lastrowid)
            return ids

        return self._db200_transaction(store)

    def save_db200_vehicle_poll(self, values_by_area: dict, endpoint: str, received_at: datetime,
                                receipt_key: str, *, radar_control: tuple | None,
                                radar_snapshot: dict | None = None, resync: bool = False) -> dict[str, str]:
        """在一个可重试的事务内处理车辆边界、托盘归属和该轮有效业务数据。"""
        if radar_control is not None:
            photo, ended, serial = radar_control
            if type(photo) is not bool or type(ended) is not bool or not _valid_plc_value("Int", serial):
                raise ValueError("DB200车辆状态位或流水号类型不符")
        if not isinstance(values_by_area, dict):
            raise ValueError("DB200采集数据格式不正确")
        if not isinstance(endpoint, str) or not endpoint.strip() or len(endpoint) > 2048:
            raise ValueError("DB200采集来源无效")
        if not isinstance(received_at, datetime) or received_at.year < 1000:
            raise ValueError("DB200采集时间无效")
        key = str(UUID(receipt_key))
        when = received_at.astimezone().replace(tzinfo=None) if received_at.tzinfo else received_at
        when = when.replace(microsecond=when.microsecond // 1000 * 1000)
        rows = _db200_rows(values_by_area, endpoint, when, key) if values_by_area else {}
        if any(area.startswith("雷达数据") for area in rows):
            raise ValueError("雷达首帧须通过 radar_snapshot 提交")
        if radar_snapshot and set(radar_snapshot) - {"雷达数据send", "雷达数据rev"}:
            raise ValueError("雷达快照包含未知区域")
        snapshot = _db200_rows(radar_snapshot, endpoint, when, key) if radar_snapshot else {}
        if snapshot:
            raw = radar_snapshot.get("雷达数据send")
            if raw is None or radar_control != (raw[RADAR_PHOTO_FLAG], raw[VEHICLE_END_FLAG], raw[RADAR_SERIAL_WORD]):
                raise ValueError("雷达首帧必须与车辆控制位和流水号来自同一次采样")
        return self._db200_transaction(
            lambda cur: db200_vehicle_storage.save_poll(cur, rows, endpoint, when, key, radar_control, snapshot, resync))

    def _db200_transaction(self, store):
        with self._lock:
            for attempt in (0, 1):
                try:
                    # A disconnected session fails BEGIN; retry the entire transaction below.
                    self._conn.begin()
                    with self._conn.cursor() as cursor:
                        result = store(cursor)
                    self._conn.commit()
                    return result
                except BaseException as exc:
                    try:
                        self._conn.rollback()
                    except (pymysql.MySQLError, OSError):
                        self.close()
                    if attempt or not isinstance(exc, (pymysql.err.OperationalError,
                                                       pymysql.err.InterfaceError)):
                        raise
                    self.close()
                    self._conn = self._new_conn()

    def update(self, table: str, key_col: str, key_value: int, values: dict[str, Any]) -> None:
        self._check_table(table)
        if key_col not in TABLES[table]:
            raise ValueError(f"{table} 不存在字段: {key_col}")
        if not values:
            return
        self._check_columns(table, values)
        if table in RUN_TABLES and "vehicle_serial" in values:
            raise ValueError("业务记录的车号由所属 run_id 自动关联")
        assignments = ",".join(f"`{k}`=%s" for k in values)
        params = tuple(self._convert(table, values).values())
        if table in RUN_TABLES and "run_id" in values:
            assignments += ",`vehicle_serial`=" + SERIAL_FOR_RUN
            params += (values["run_id"],)
        sql = f"UPDATE `{table}` SET {assignments} WHERE `{key_col}`=%s"
        self._run_sql(sql, params + (key_value,))

    def fetch(self, table: str, where: str = "", params: tuple = (),
              order: str = "", limit: int = 0) -> list[dict]:
        self._check_table(table)
        sql = f"SELECT * FROM `{table}`"
        if where:
            sql += f" WHERE {where.replace('?', '%s')}"
        if order:
            order = order.strip()
            if not _ORDER_RE.fullmatch(order):
                raise ValueError(f"非法排序表达式: {order}")
            sql += f" ORDER BY {order}"
        if limit:
            sql += f" LIMIT {int(limit)}"
        return list(self._run_sql(sql, tuple(params), fetch=True))

    def set_state(self, key: str, value: Any) -> None:
        with self._lock:
            self._states[key] = value

    def get_state(self, key: str, default=None):
        with self._lock:
            return self._states.get(key, default)

    def reset_all(self) -> None:
        """只清空本系统生成的模拟车次（车牌以“模拟-”开头），不碰现场真实数据。"""
        with self._lock:
            runs = self.fetch("vehicle_run", where="plate_no LIKE %s", params=("模拟-%",))
            ids = [int(r["run_id"]) for r in runs]
            if ids:
                marks = ",".join(["%s"] * len(ids))
                for table in ("radar_measure", "hik_photo", "pallet_task",
                              "verticality_check", "transfer_log", "radar_db200_link"):
                    self._run_sql(f"DELETE FROM `{table}` WHERE `run_id` IN ({marks})", tuple(ids))
                self._run_sql(f"DELETE FROM `vehicle_run` WHERE `run_id` IN ({marks})", tuple(ids))
            self._states.clear()

    def close(self) -> None:
        with self._lock:
            try:
                self._conn.close()
            except Exception:
                pass
