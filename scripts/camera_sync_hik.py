# -*- coding: utf-8 -*-
r"""海康工控机照片同步（10.11.207.114）——由 lidar_monitor 启动，也可单独运行。

单独运行：
  python scripts/camera_sync_hik.py [--source ...] [--dest ...] [--hours 24]   常驻同步（调试/非现场）
  python scripts/camera_sync_hik.py --latest-groups N                          信号触发单次拉取（现场）
现场导出目录：\\10.11.207.114\D$\1QSJ\release20251021\Image，下面按 YYYYMMDD 分目录，
再分 Depth / intensity / PLY / XYZ 四类。旧的「桌面\新建文件夹」是早期测试路径，已废弃。
--latest-groups N：整车收到 N 个角点信号后调用，只拉最新 N 组未拉过的照片。
  intensity/Depth/XYZ 落地后打印 HIK_GROUPS_READY:stamp|相对路径,...;...，界面立即登记；
  PLY 随后在同一进程后台继续拉，拉完打印 PLY_DONE，不挡主流程。
账号 Administrator，密码从环境变量 HIK_SMB_PASSWORD 或 --password 传入（不写死进仓库）。
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_sync_core import log, pull_latest_groups_hik, watch  # noqa: E402

HOST = "10.11.207.114"
USER = "Administrator"
PASSWORD = os.getenv("HIK_SMB_PASSWORD", "")
SOURCE = r"\\10.11.207.114\D$\1QSJ\release20251021\Image"
DEST = str(Path(os.getenv("JUSHEN_DATA_ROOT") or (Path.home() / "Desktop" / "jushen_field_data")) / "_接收" / "hik")
INTERVAL = 1.0
STABLE_S = 1.0
HOURS = 24.0            # 海康按日期\子目录存，默认拉近一天；0=拷全部历史


def main() -> None:
    p = argparse.ArgumentParser(description="海康工控机照片实时同步")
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
    p.add_argument("--latest-groups", type=int, metavar="N",
                   help="信号触发：只拉最新 N 组角点照片，拉完退出（现场模式）")
    p.add_argument("--gap", type=float, default=10.0, help="角点组切分间隔秒数（默认 10）")
    args = p.parse_args()
    since = None
    if args.since:
        from datetime import datetime
        since = datetime.fromisoformat(args.since).strftime("%Y%m%d_%H%M%S")
    try:
        if args.latest_groups is not None:
            pull_latest_groups_hik(host=HOST, user=args.user, password=args.password,
                                   source=args.source, dest=Path(args.dest),
                                   count=args.latest_groups, stable_s=args.stable,
                                   gap_s=args.gap, request_id=args.request_id, since=since)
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
