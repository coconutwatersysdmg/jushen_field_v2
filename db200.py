# -*- coding: utf-8 -*-
"""DB200 模拟交换区。

现场资料不足，先把 DB200 抽象成四组 send/rev 变量：
  send.*.开始处理标志  -> 置 1 表示我方写完数据，请东华方取
  rev.*.处理完毕标志   -> 东华方"接收数据"后置 1，流程只认这个
解析结果只是旁路边栏（parse_status），永远不作为放行条件。

真实接入时：保留 write_send / acknowledge / wait_done 接口，
把内部读写换成 OPC UA（或 Web API）对 send/rev 变量的操作即可。
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any

from config import (DEFAULT_ACK_DELAY_MS, DEFAULT_PARSE_FAIL_RATE, GROUPS,
                    GROUP_LABELS, RUNTIME_MODE)
from storage import now_text


@dataclass
class PendingTransfer:
    group: str
    step_code: str
    payload: dict[str, Any]
    sent_at: str
    run_id: int | None = None
    pallet_id: int | None = None
    done: threading.Event = field(default_factory=threading.Event)
    ack_at: str | None = None
    parse_status: str = ""

    def summary(self) -> str:
        if not isinstance(self.payload, dict):
            return str(self.payload)[:60]
        keys = list(self.payload.keys())[:4]
        return " ".join(f"{k}={self.payload[k]}" for k in keys)


class SimulatedDB200:
    def __init__(self, auto_ack: bool = True,
                 delay_ms: int = DEFAULT_ACK_DELAY_MS,
                 parse_fail_rate: float = DEFAULT_PARSE_FAIL_RATE):
        self.auto_ack = auto_ack
        self.delay_ms = delay_ms
        self.parse_fail_rate = parse_fail_rate
        self._lock = threading.RLock()
        self.send_areas: dict[str, dict[str, Any]] = {g: {} for g in GROUPS}
        self.rev_areas: dict[str, dict[str, Any]] = {g: {} for g in GROUPS}
        self.start_flags: dict[str, int] = {g: 0 for g in GROUPS}
        self.done_flags: dict[str, int] = {g: 0 for g in GROUPS}
        self.pending: dict[str, PendingTransfer] = {}
        self.history: list[dict[str, Any]] = []
        self._counter = 0

    def set_mode(self, auto_ack: bool, delay_ms: int | None = None,
                 parse_fail_rate: float | None = None) -> None:
        with self._lock:
            self.auto_ack = auto_ack
            if delay_ms is not None:
                self.delay_ms = max(0, int(delay_ms))
            if parse_fail_rate is not None:
                self.parse_fail_rate = min(1.0, max(0.0, float(parse_fail_rate)))

    def write_send(self, group: str, step_code: str, payload: dict[str, Any],
                   run_id: int | None = None, pallet_id: int | None = None) -> PendingTransfer:
        """模拟写 send 区 + 置"开始处理标志"。"""
        with self._lock:
            self._counter += 1
            rec = PendingTransfer(group=group, step_code=step_code,
                                  payload=dict(payload), sent_at=now_text(),
                                  run_id=run_id, pallet_id=pallet_id)
            # 同组上一笔如果还在，先强制收尾，避免界面卡住（现场应为禁止覆盖，这里仅模拟兜底）
            old = self.pending.get(group)
            if old is not None and not old.done.is_set():
                old.done.set()
            self.pending[group] = rec
            self.send_areas[group] = dict(payload)
            self.start_flags[group] = 1
            self.done_flags[group] = 0
            self.rev_areas[group] = {}
            self.history.insert(0, {
                "time": rec.sent_at, "group": group, "step": step_code,
                "event": "写send/开始处理=1", "detail": rec.summary(),
                "run_id": run_id, "pallet_id": pallet_id,
            })
        if self.auto_ack:
            timer = threading.Timer(self.delay_ms / 1000.0,
                                    lambda: self.acknowledge(group, from_auto=True))
            timer.daemon = True
            timer.start()
        return rec

    def acknowledge(self, group: str, parse_status: str | None = None,
                    from_auto: bool = False) -> bool:
        """模拟东华方置 rev 区"处理完毕标志"。"""
        with self._lock:
            rec = self.pending.get(group)
            if rec is None or rec.done.is_set():
                return False
            if parse_status is None:
                import random
                parse_status = ("解析异常(不挡流程)" if random.random() < self.parse_fail_rate
                                else "OK")
            rec.ack_at = now_text()
            rec.parse_status = parse_status
            self.done_flags[group] = 1
            self.start_flags[group] = 0
            self.rev_areas[group] = {
                "接收数据": 1,
                "处理完毕标志": 1,
                "关联步骤": rec.step_code,
                "解析结果(仅记录)": parse_status,
            }
            rec.done.set()
            self.history.insert(0, {
                "time": rec.ack_at, "group": group, "step": rec.step_code,
                "event": "接收数据/处理完毕=1" + ("(自动)" if from_auto else "(手动)"),
                "detail": parse_status, "run_id": rec.run_id, "pallet_id": rec.pallet_id,
            })
            return True

    def wait_done(self, group: str, timeout_s: float,
                  stop_event: threading.Event | None = None) -> tuple[bool, PendingTransfer | None]:
        """等 rev 区"处理完毕"。不设硬失败：超时后继续等，直到手动 ACK 或停止。"""
        with self._lock:
            rec = self.pending.get(group)
        if rec is None:
            return False, None
        warned = False
        deadline = time.monotonic() + timeout_s
        while not rec.done.is_set():
            if stop_event is not None and stop_event.is_set():
                return False, rec
            if stop_event is None or not stop_event.wait(0.08):
                pass
            if not warned and time.monotonic() > deadline:
                warned = True
                return False, rec
            time.sleep(0.02)
        return True, rec

    def acknowledge_pending(self) -> str | None:
        """供界面"模拟接收数据"按钮调用：确认当前最早的一笔 pending。"""
        with self._lock:
            candidates = [r for r in self.pending.values() if not r.done.is_set()]
            if not candidates:
                return None
            rec = min(candidates, key=lambda r: r.sent_at)
            group = rec.group
        self.acknowledge(group, from_auto=False)
        return group

    def snapshot(self) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
        rows = []
        with self._lock:
            for group in GROUPS:
                rec = self.pending.get(group)
                rows.append({
                    "group": group,
                    "label": GROUP_LABELS[group],
                    "start_flag": self.start_flags[group],
                    "done_flag": self.done_flags[group],
                    "step": rec.step_code if rec and not rec.done.is_set() else "",
                    "payload": (f"{len(rec.payload)}项数据" if rec and not rec.done.is_set() else ""),
                    "parse_status": rec.parse_status if rec else "",
                    "pending": bool(rec and not rec.done.is_set()),
                })
            history = list(self.history[:80])
        return rows, history


class FieldDB200(SimulatedDB200):
    """现场 DB200 接入占位：接口与本机演练网关完全一致。

    拿到现场 OPC UA / Web API 地址和 send/rev 变量定义后，只改本类内部的
    write_send / acknowledge / snapshot 读写实现，flow.py 与 ui.py 不用动。
    """
    def __init__(self, *args, **kwargs):
        raise NotImplementedError(
            "现场 DB200 地址/协议尚未提供：请在 db200.py 的 FieldDB200 中实现 "
            "OPC UA/Web API 对 send/rev 区的读写，或切回 RUNTIME_MODE=simulation。"
        )


def create_gateway() -> SimulatedDB200:
    """按运行模式创建 DB200 网关；业务层只认公共接口。"""
    if RUNTIME_MODE == "field":
        return FieldDB200()
    return SimulatedDB200(
        auto_ack=True,
        delay_ms=DEFAULT_ACK_DELAY_MS,
        parse_fail_rate=DEFAULT_PARSE_FAIL_RATE,
    )
