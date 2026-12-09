# -*- coding: utf-8 -*-
"""梅卡工控机照片同步（10.11.207.111）——由 lidar_monitor 启动，也可单独运行。

单独运行：python scripts/camera_sync_mech.py [--source ...] [--dest ...] [--hours 2]
现场实测参数：共享 \\10.11.207.111\深度学习图片采集，账号 MECH MIND / 123456。
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_sync_core import log, pull_latest_group, watch  # noqa: E402

HOST = "10.11.207.111"
USER = "MECH MIND"
PASSWORD = os.getenv("MECH_SMB_PASSWORD", "123456")
SOURCE = r"\\10.11.207.111\深度学习图片采集"
DEST = str(Path(os.getenv("JUSHEN_DATA_ROOT") or (Path.home() / "Desktop" / "jushen_field_data")) / "_接收" / "mech")
INTERVAL = 1.0
STABLE_S = 1.0
HOURS = 2.0             # 只拷最近 2 小时修改过的；0=拷全部历史（现场别设 0）


def main() -> None:
    p = argparse.ArgumentParser(description="梅卡工控机照片实时同步")
    p.add_argument("--source", default=SOURCE)
    p.add_argument("--request-id", help="现场 PLC 已归档的采集事件编号，重试复用同一编号")
    p.add_argument("--since", help="已确认相机与现场时钟同步时可指定最早采集时间")
    p.add_argument("--dest", default=DEST)
    p.add_argument("--user", default=USER)
    p.add_argument("--password", default=PASSWORD)
    p.add_argument("--interval", type=float, default=INTERVAL)
    p.add_argument("--stable", type=float, default=STABLE_S)
    p.add_argument("--hours", type=float, default=HOURS,
                   help="只拷最近 N 小时修改的文件；0=拷全部历史")
    p.add_argument("--once", type=int, help="只跑 N 轮（调试用）")
    p.add_argument("--latest-group", action="store_true",
                   help="PLC 信号触发模式：只拉最新一组完整照片后退出")
    args = p.parse_args()
    since = None
    if args.since:
        from datetime import datetime
        since = datetime.fromisoformat(args.since).strftime("%Y%m%d_%H%M%S")
    try:
        if args.latest_group:
            pull_latest_group(host=HOST, user=args.user, password=args.password,
                              source=args.source, dest=Path(args.dest), stable_s=args.stable,
                              request_id=args.request_id, since=since)
            return
        watch(host=HOST, user=args.user, password=args.password, source=args.source,
              dest=Path(args.dest), interval=args.interval, stable_s=args.stable,
              hours=args.hours, once=args.once)
    except KeyboardInterrupt:
        log("已停止")
    except SystemExit:
        raise
    except Exception as exc:
        log(f"错误：{type(exc).__name__}: {exc}")
        raise


if __name__ == "__main__":
    main()
