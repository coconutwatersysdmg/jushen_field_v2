# -*- coding: utf-8 -*-
r"""海康工控机照片同步（10.11.207.114）——由 lidar_monitor 启动，也可单独运行。

单独运行：python scripts/camera_sync_hik.py [--source ...] [--dest ...] [--hours 24]
现场实测参数：共享 \\10.11.207.114\C$\Users\Administrator\Desktop\新建文件夹，
账号 Administrator，密码从环境变量 HIK_SMB_PASSWORD 或 --password 传入（不写死进仓库）。
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_sync_core import log, watch  # noqa: E402

HOST = "10.11.207.114"
USER = "Administrator"
PASSWORD = os.getenv("HIK_SMB_PASSWORD", "")
SOURCE = r"\\10.11.207.114\C$\Users\Administrator\Desktop\新建文件夹"
DEST = r"E:\Homework\AA定位\AA出差准备\jushen_field_data\hik"
INTERVAL = 1.0
STABLE_S = 1.0
HOURS = 24.0            # 海康按日期\子目录存，默认拉近一天；0=拷全部历史


def main() -> None:
    p = argparse.ArgumentParser(description="海康工控机照片实时同步")
    p.add_argument("--source", default=SOURCE)
    p.add_argument("--dest", default=DEST)
    p.add_argument("--user", default=USER)
    p.add_argument("--password", default=PASSWORD)
    p.add_argument("--interval", type=float, default=INTERVAL)
    p.add_argument("--stable", type=float, default=STABLE_S)
    p.add_argument("--hours", type=float, default=HOURS,
                   help="只拷最近 N 小时修改的文件；0=拷全部历史")
    p.add_argument("--once", type=int, help="只跑 N 轮（调试用）")
    args = p.parse_args()
    try:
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
