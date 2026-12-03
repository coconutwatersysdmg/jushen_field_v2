# -*- coding: utf-8 -*-
"""开机自检：跑一遍完整流程，校验 MySQL 六张表与 DB200 ACK 通道。

本机演练时执行：`python self_check.py`
现场部署后同样可用它检查数据库、流程和握手通道是否正常。
"""
from __future__ import annotations

import os
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QCoreApplication

from config import DB_LABEL
from db200 import SimulatedDB200
from flow import FlowEngine
from storage import Database


def main() -> int:
    app = QCoreApplication(sys.argv)
    try:
        db = Database()
    except Exception as exc:
        print(f"FAIL: 无法连接 MySQL（{DB_LABEL}）：{type(exc).__name__}: {exc}")
        return 1

    try:
        db.reset_all()
        gw = SimulatedDB200(auto_ack=True, delay_ms=20, parse_fail_rate=0.0)
        engine = FlowEngine(db, gw)
        logs: list[str] = []
        engine.logMessage.connect(lambda msg: logs.append(msg))
        engine.start("高低板车", 8, 2, 2)
        deadline = time.monotonic() + 60
        while engine.running and time.monotonic() < deadline:
            app.processEvents()
            time.sleep(0.02)
        if engine.running:
            print("FAIL: 流程超时")
            return 1

        counts = {
            table: len(db.fetch(table))
            for table in ("vehicle_run", "radar_measure", "hik_photo",
                          "pallet_task", "verticality_check", "transfer_log")
        }
        runs = db.fetch("vehicle_run")
        pallets = db.fetch("pallet_task")
        transfers = db.fetch("transfer_log")
        print("数据库:", DB_LABEL)
        print("记录数:", counts)
        ok = (
            counts["vehicle_run"] == 2
            and counts["radar_measure"] == 2
            and counts["hik_photo"] == 16
            and counts["pallet_task"] == 4
            and counts["verticality_check"] == 4
            and counts["transfer_log"] == 2 + 16 + 4 * 3
            and all(t["ack_received"] == 1 for t in transfers)
            and all(r["status"] == "已完成" for r in runs)
            and all(p["pick_done"] == 1 and p["deviation_json"] for p in pallets)
        )
        print("ACK 全部收到:", all(t["ack_received"] == 1 for t in transfers))
        print("异常日志:", [m for m in logs if "异常" in m][:3])
        print("SELF-CHECK", "PASS" if ok else "FAIL")
        return 0 if ok else 1
    finally:
        db.close()


if __name__ == "__main__":
    raise SystemExit(main())
