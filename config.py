# -*- coding: utf-8 -*-
"""全局配置：MySQL 连接、文件接收与 DB200 接口。

直接运行项目根目录的 main.py 即可；MySQL 连接可用环境变量覆盖：
  JUSHEN_MYSQL_HOST / JUSHEN_MYSQL_PORT / JUSHEN_MYSQL_DB
  JUSHEN_MYSQL_USER / JUSHEN_MYSQL_PASSWORD
"""
from __future__ import annotations

import os
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent
DATA_ROOT = PROJECT_ROOT.parent / "jushen_field_data"
CAMERA_HIK_DIR = DATA_ROOT / "hik"
CAMERA_MECH_DIR = DATA_ROOT / "mech"
RADAR_ITL_DIR = DATA_ROOT / "itl"
RADAR_PCD_DIR = DATA_ROOT / "pcd"
for _folder in (CAMERA_HIK_DIR, CAMERA_MECH_DIR, RADAR_ITL_DIR, RADAR_PCD_DIR):
    _folder.mkdir(parents=True, exist_ok=True)

# MySQL（现场库：jushen_field_test，六张业务表）
MYSQL_HOST = os.getenv("JUSHEN_MYSQL_HOST", "127.0.0.1")
MYSQL_PORT = int(os.getenv("JUSHEN_MYSQL_PORT", "3306"))
MYSQL_DATABASE = os.getenv("JUSHEN_MYSQL_DB", "jushen_field_test")
MYSQL_USER = os.getenv("JUSHEN_MYSQL_USER", "root")
MYSQL_PASSWORD = os.getenv("JUSHEN_MYSQL_PASSWORD", "123456")
DB_LABEL = f"{MYSQL_DATABASE}@{MYSQL_HOST}:{MYSQL_PORT}"

# 此开关仅保留 DB200 接口兼容性；算法均处理真实文件，不再有假数据演练。
# simulation=本地交换区占位；field=待现场协议实现后启用。
RUNTIME_MODE = os.getenv("JUSHEN_RUNTIME_MODE", "simulation").strip().lower()
if RUNTIME_MODE not in ("simulation", "field"):
    RUNTIME_MODE = "simulation"
MODE_LABEL = "真实文件处理 · 等待现场数据；PLC 通讯待接入"

# DB200 四组数据（与 PLC数据需求清单 / DB200 文档一致）
GROUPS = ("RADAR", "VISION_CORNER", "VISION_FORK", "VERTICALITY")

GROUP_LABELS = {
    "RADAR": "雷达数据",
    "VISION_CORNER": "海康视觉角点",
    "VISION_FORK": "梅卡视觉引导叉取",
    "VERTICALITY": "视觉垂直度",
}

# 流程默认值（界面可改）
DEFAULT_CORNER_COUNT = 8
DEFAULT_PALLET_COUNT = 3
DEFAULT_VEHICLE_COUNT = 2

# 离线对比模式：结果只写本地库/下传记录，不真正等 PLC ACK。
# 需要演练 DB200 握手时设 JUSHEN_OFFLINE_COMPARE=0。
OFFLINE_COMPARE = os.getenv(
    "JUSHEN_OFFLINE_COMPARE", "1").strip().lower() in ("1", "true", "yes")

# DB200 模拟：自动 ACK 延迟与可选解析异常概率（解析异常不挡流程）
DEFAULT_ACK_DELAY_MS = 700
DEFAULT_PARSE_FAIL_RATE = 0.15

ACK_WAIT_SLICE_S = 0.08

# 自动与手动均处理实际文件；手动演示不入库。
MONITOR_PCD_DIRS = (RADAR_PCD_DIR,)
MONITOR_IMAGE_DIRS = (CAMERA_HIK_DIR, CAMERA_MECH_DIR)

# 雷达文件接收独立于 PLC/业务流程模拟，默认拉取共享目录；环境变量可关闭。
RADAR_SYNC_ENABLED = os.getenv(
    "JUSHEN_RADAR_SYNC_ENABLED", "1").strip().lower() in ("1", "true", "yes")
# 新 PCD 到达后是否自动跑 PointNet++。
# 默认自动计算稳定的新文件；不再用模拟模式关闭真实点云处理。
RADAR_AUTO_ALGORITHM = os.getenv(
    "JUSHEN_RADAR_AUTO_ALG", "1"
).strip().lower() in ("1", "true", "yes")
# 现场两台相机的工控机共享目录：拿到地址后填这里或设环境变量，留空则只扫本地目录。
CAMERA_HIK_SHARE = os.getenv("JUSHEN_HIK_SHARE", "").strip()
CAMERA_MECH_SHARE = os.getenv("JUSHEN_MECH_SHARE", "").strip()
CAMERA_SHARE_USER = os.getenv("JUSHEN_CAMERA_SHARE_USER", "").strip()
CAMERA_SHARE_PASSWORD = os.getenv("JUSHEN_CAMERA_SHARE_PASSWORD", "").strip()
CAMERA_SYNC_INTERVAL_S = float(os.getenv("JUSHEN_CAMERA_SYNC_INTERVAL", "5"))
