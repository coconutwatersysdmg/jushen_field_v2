# -*- coding: utf-8 -*-
"""全局配置：MySQL 连接、DB200 模拟参数、演示节奏。

直接运行项目根目录的 main.py 即可；MySQL 连接可用环境变量覆盖：
  JUSHEN_MYSQL_HOST / JUSHEN_MYSQL_PORT / JUSHEN_MYSQL_DB
  JUSHEN_MYSQL_USER / JUSHEN_MYSQL_PASSWORD
"""
from __future__ import annotations

import os
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent
DATA_DIR = PROJECT_ROOT / "workdir" / "field_system_v2"
DATA_DIR.mkdir(parents=True, exist_ok=True)

# 数据文件统一放到项目外的同级目录：本机演练存模拟数据，现场直接存实际数据。
SIM_DATA_ROOT = PROJECT_ROOT.parent / "jushen_field_data"
SIM_HIK_DIR = SIM_DATA_ROOT / "hik"
SIM_MECH_DIR = SIM_DATA_ROOT / "mech"
SIM_PCD_DIR = SIM_DATA_ROOT / "pcd"
SIM_ITL_DIR = SIM_DATA_ROOT / "itl"
SIM_PCD_SOURCE_DIR = SIM_DATA_ROOT / "pcd_source"
# 从用户已有真实点云里选的一块车板，作为本机演练素材（不是随机默认点）。
REAL_PCD_SOURCE = SIM_PCD_SOURCE_DIR / "20261014_173750_board.pcd"
for _folder in (SIM_DATA_ROOT, SIM_HIK_DIR, SIM_MECH_DIR, SIM_PCD_DIR,
                SIM_ITL_DIR, SIM_PCD_SOURCE_DIR):
    _folder.mkdir(parents=True, exist_ok=True)

# MySQL（现场库：jushen_field_test，六张业务表）
MYSQL_HOST = os.getenv("JUSHEN_MYSQL_HOST", "127.0.0.1")
MYSQL_PORT = int(os.getenv("JUSHEN_MYSQL_PORT", "3306"))
MYSQL_DATABASE = os.getenv("JUSHEN_MYSQL_DB", "jushen_field_test")
MYSQL_USER = os.getenv("JUSHEN_MYSQL_USER", "root")
MYSQL_PASSWORD = os.getenv("JUSHEN_MYSQL_PASSWORD", "123456")
DB_LABEL = f"{MYSQL_DATABASE}@{MYSQL_HOST}:{MYSQL_PORT}"

# 运行模式：simulation=本机演练（DB200/算法本地模拟）；field=现场（接真实设备）
RUNTIME_MODE = os.getenv("JUSHEN_RUNTIME_MODE", "simulation").strip().lower()
if RUNTIME_MODE not in ("simulation", "field"):
    RUNTIME_MODE = "simulation"
MODE_LABEL = ("本机演练模式 · DB200/算法本地模拟" if RUNTIME_MODE == "simulation"
              else "现场模式 · 等待接入真实 DB200")

# TODO: 现场/模拟开关
# 关（默认，False）：十步流程的雷达/海康角点/梅卡插孔识别用 simulator.fake_* 本机模拟数据。
# 开（True）：十步流程改走 flow_algorithms 里的真实算法（已迁移的 PointNet++/YOLO Pose/传统 OpenCV）。
# 现场打开前需确认：ITL→PCD→点云识别已落库、海康/梅卡照片与标定/深度图已接入；
# 未接通的环节会明确报错停下（见 flow_algorithms 各函数 TODO），不会下发假坐标。
# 可用环境变量 JUSHEN_FLOW_USE_REAL_ALGORITHM=1 覆盖。
FLOW_USE_REAL_ALGORITHM = os.getenv(
    "JUSHEN_FLOW_USE_REAL_ALGORITHM", "0"
).strip().lower() in ("1", "true", "yes")

# DB200 四组数据（与 PLC数据需求清单 / DB200 文档一致）
GROUPS = ("RADAR", "VISION_CORNER", "VISION_FORK", "VERTICALITY")

GROUP_LABELS = {
    "RADAR": "雷达数据",
    "VISION_CORNER": "海康视觉角点",
    "VISION_FORK": "梅卡视觉引导叉取",
    "VERTICALITY": "视觉垂直度",
}

# 演示默认值（现场可从界面改）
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

# 每步之间的可视停顿，让现场人员看得清流程
STEP_PAUSE_MS = 220
PALLET_PAUSE_MS = 500
VEHICLE_PAUSE_MS = 900

ACK_WAIT_SLICE_S = 0.08

# ---- 文件夹监控（现场：工控机共享目录 → 本机；本机演练：本地目录模拟）----
RADAR_ITL_DIR = SIM_ITL_DIR
RADAR_PCD_DIR = SIM_PCD_DIR
CAMERA_HIK_DIR = SIM_HIK_DIR
CAMERA_MECH_DIR = SIM_MECH_DIR
# 演练产物与 ITL 转换产物都在项目外的同一个目录里，监控只看这里。
MONITOR_PCD_DIRS = (SIM_PCD_DIR,)
MONITOR_IMAGE_DIRS = (SIM_HIK_DIR, SIM_MECH_DIR)

# 现场才拉 SMB 共享；本机演练只扫本地目录。
RADAR_SYNC_ENABLED = RUNTIME_MODE == "field" and os.getenv(
    "JUSHEN_RADAR_SYNC_ENABLED", "1").strip().lower() in ("1", "true", "yes")
# 新 PCD 到达后是否自动跑 PointNet++。
# 现场模式：必须自动算；本机演练：示例 PCD 由 RadarMonitor 启动时自动算一次，
# 演练流程生成的 PCD 不再重复触发（40 秒/次会拖慢演示节奏）。
RADAR_AUTO_ALGORITHM = os.getenv(
    "JUSHEN_RADAR_AUTO_ALG", "0" if RUNTIME_MODE == "simulation" else "1"
).strip().lower() in ("1", "true", "yes")
# 收到 PCD / 相机图像时自动跳到对应 tab。
AUTO_SWITCH_TAB = os.getenv("JUSHEN_AUTO_SWITCH_TAB", "1").strip().lower() in ("1", "true", "yes")

# 现场两台相机的工控机共享目录：拿到地址后填这里或设环境变量，留空则只扫本地目录。
CAMERA_HIK_SHARE = os.getenv("JUSHEN_HIK_SHARE", "").strip()
CAMERA_MECH_SHARE = os.getenv("JUSHEN_MECH_SHARE", "").strip()
CAMERA_SHARE_USER = os.getenv("JUSHEN_CAMERA_SHARE_USER", "").strip()
CAMERA_SHARE_PASSWORD = os.getenv("JUSHEN_CAMERA_SHARE_PASSWORD", "").strip()
CAMERA_SYNC_INTERVAL_S = float(os.getenv("JUSHEN_CAMERA_SYNC_INTERVAL", "5"))
