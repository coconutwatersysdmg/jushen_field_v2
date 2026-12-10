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
# 现场两台相机的工控机共享目录：拿到地址后填这里或设环境变量，留空则只扫本地目录。
CAMERA_HIK_SHARE = os.getenv("JUSHEN_HIK_SHARE", "").strip()
CAMERA_MECH_SHARE = os.getenv("JUSHEN_MECH_SHARE", "").strip()
CAMERA_SHARE_USER = os.getenv("JUSHEN_CAMERA_SHARE_USER", "").strip()
CAMERA_SHARE_PASSWORD = os.getenv("JUSHEN_CAMERA_SHARE_PASSWORD", "").strip()
# 海康工控机 SMB 密码：写在这里随项目迁移，本机 main.py 与现场 bat 都读同一份。
# 所有海康链路（归档基线 / 信号触发取图）都走 HIK_SMB_PASSWORD 环境变量，这里给出项目内默认值，
# 子进程 copy 父进程环境即可继承，不必在多个脚本里各写一遍。
# 覆盖优先级：系统环境变量 HIK_SMB_PASSWORD > JUSHEN_HIK_PASSWORD > 下面的默认值。
# 注意：梅卡密码是另一套（camera_sync_mech.py 默认 123456），不要共用，否则会把梅卡连错工控机。
CAMERA_HIK_PASSWORD = os.getenv("JUSHEN_HIK_PASSWORD", "Operation666").strip()
os.environ.setdefault("HIK_SMB_PASSWORD", CAMERA_HIK_PASSWORD)
CAMERA_SYNC_INTERVAL_S = float(os.getenv("JUSHEN_CAMERA_SYNC_INTERVAL", "5"))
