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
DATA_ROOT = Path(os.getenv("JUSHEN_DATA_ROOT") or (Path.home() / "Desktop" / "jushen_field_data")).expanduser().resolve()
LEGACY_DATA_ROOT = PROJECT_ROOT.parent / "jushen_field_data"
RECEIVE_ROOT = DATA_ROOT / "_接收"
CAMERA_HIK_DIR = RECEIVE_ROOT / "hik"
CAMERA_MECH_DIR = RECEIVE_ROOT / "mech"
RADAR_ITL_DIR = RECEIVE_ROOT / "itl"
RADAR_PCD_DIR = RECEIVE_ROOT / "pcd"
for _folder in (CAMERA_HIK_DIR, CAMERA_MECH_DIR, RADAR_ITL_DIR, RADAR_PCD_DIR):
    _folder.mkdir(parents=True, exist_ok=True)

# MySQL（业务记录和 DB200 采集表）
MYSQL_HOST = os.getenv("JUSHEN_MYSQL_HOST", "127.0.0.1")
MYSQL_PORT = int(os.getenv("JUSHEN_MYSQL_PORT", "3306"))
MYSQL_DATABASE = os.getenv("JUSHEN_MYSQL_DB", "jushen_field_test")
MYSQL_USER = os.getenv("JUSHEN_MYSQL_USER", "root")
MYSQL_PASSWORD = os.getenv("JUSHEN_MYSQL_PASSWORD", "123456")
DB_LABEL = f"{MYSQL_DATABASE}@{MYSQL_HOST}:{MYSQL_PORT}"

# 现场窗口由“开始监听”启动只读采集；显式 simulation 可演练本地握手。
RUNTIME_MODE = os.getenv("JUSHEN_RUNTIME_MODE", "field").strip().lower()
if RUNTIME_MODE not in ("simulation", "field"):
    raise ValueError("JUSHEN_RUNTIME_MODE 须为 field 或 simulation")
PLC_PROTOCOL = os.getenv("JUSHEN_PLC_PROTOCOL", "s7").strip().lower()
if PLC_PROTOCOL not in ("s7", "opcua"):
    raise ValueError("JUSHEN_PLC_PROTOCOL 须为 s7 或 opcua")
PLC_PROTOCOL_LABEL = {"s7": "S7", "opcua": "OPC UA"}[PLC_PROTOCOL]
MODE_LABEL = (f"真实文件处理 · DB200 {PLC_PROTOCOL_LABEL} 只读采集" if RUNTIME_MODE == "field"
              else "真实文件处理 · 本地 DB200 模拟")

# 装车 2 的机架、槽号沿用旧版实时坐标配置。
S7_IP = os.getenv("JUSHEN_S7_IP", "10.11.207.100").strip()
S7_RACK = os.getenv("JUSHEN_S7_RACK", "0")
S7_SLOT = os.getenv("JUSHEN_S7_SLOT", "1")
S7_PORT = os.getenv("JUSHEN_S7_PORT", "102")
S7_POLL_S = os.getenv("JUSHEN_S7_POLL_S", "1")

# 切换到 opcua 时使用以下地址和凭据。
OPCUA_ENDPOINT = os.getenv("JUSHEN_OPCUA_ENDPOINT", "10.11.207.100").strip()
OPCUA_ROOT_NODEID = os.getenv("JUSHEN_OPCUA_ROOT_NODEID", "").strip()
OPCUA_USER = os.getenv("JUSHEN_OPCUA_USER", "")
OPCUA_PASSWORD = os.getenv("JUSHEN_OPCUA_PASSWORD", "")
OPCUA_SECURITY = os.getenv("JUSHEN_OPCUA_SECURITY", "").strip()
OPCUA_POLL_S = os.getenv("JUSHEN_OPCUA_POLL_S", "1")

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
# 现场三台工控机各有各的 SMB 账号，绝不共用一套全局凭据：
#   海康 10.11.207.114 / 梅卡 10.11.207.111 / 雷达 10.11.207.112
# 每个子进程只拿自己那台工控机的密码，避免 A 的密码覆盖 B 的会话。
CAMERA_HIK_SHARE = os.getenv("JUSHEN_HIK_SHARE", "").strip()
CAMERA_MECH_SHARE = os.getenv("JUSHEN_MECH_SHARE", "").strip()

# 海康：优先级 HIK_SMB_PASSWORD > JUSHEN_HIK_SMB_PASSWORD > JUSHEN_HIK_PASSWORD > 默认值
CAMERA_HIK_USER = os.getenv("JUSHEN_HIK_SMB_USER", "Administrator").strip()
CAMERA_HIK_PASSWORD = (os.getenv("HIK_SMB_PASSWORD")
                       or os.getenv("JUSHEN_HIK_SMB_PASSWORD")
                       or os.getenv("JUSHEN_HIK_PASSWORD")
                       or "Operation666").strip()
os.environ.setdefault("HIK_SMB_PASSWORD", CAMERA_HIK_PASSWORD)

# 梅卡：优先级 MECH_SMB_PASSWORD > JUSHEN_MECH_SMB_PASSWORD > JUSHEN_MECH_PASSWORD > 默认值
CAMERA_MECH_USER = os.getenv("JUSHEN_MECH_SMB_USER", "MECH MIND").strip()
CAMERA_MECH_PASSWORD = (os.getenv("MECH_SMB_PASSWORD")
                        or os.getenv("JUSHEN_MECH_SMB_PASSWORD")
                        or os.getenv("JUSHEN_MECH_PASSWORD")
                        or "123456").strip()
os.environ.setdefault("MECH_SMB_PASSWORD", CAMERA_MECH_PASSWORD)

# 雷达：独立于两台相机， lidar_sync.ps1 优先读这两个环境变量。
RADAR_SMB_USER = os.getenv("JUSHEN_RADAR_SMB_USER", "Administrator").strip()
RADAR_SMB_PASSWORD = (os.getenv("RADAR_SMB_PASSWORD")
                      or os.getenv("JUSHEN_RADAR_SMB_PASSWORD")
                      or "123456").strip()
os.environ.setdefault("RADAR_SMB_USER", RADAR_SMB_USER)
os.environ.setdefault("RADAR_SMB_PASSWORD", RADAR_SMB_PASSWORD)

CAMERA_SYNC_INTERVAL_S = float(os.getenv("JUSHEN_CAMERA_SYNC_INTERVAL", "5"))
