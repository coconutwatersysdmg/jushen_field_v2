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
    """现场 OPC UA 网关（骨架）。

    方向按 DB200_东华大学_V2.pdf：send 区 PLC→东华（我方只读），rev 区 东华→PLC
    （我方只写"处理完毕标志=1"回复）。公共接口与 SimulatedDB200 一致，
    flow.py / ui.py 不用改。

    现场参数到位后，只需填下面 6 个 TODO：
      TODO 1  连接参数（SERVER_URL / 凭据 / 安全策略）
      TODO 2  NODE_IDS：四组 send、rev_done 的 OPC UA NodeId
      TODO 3  SEND_FIELDS：send 区字段与 PDF 变量名的对应
      TODO 4  read_send()：读 send 区
      TODO 5  _write_rev_done()：写 rev 处理完毕标志
      TODO 6  snapshot()：读实时标志供界面显示
    """

    # TODO 1: 现场 OPC UA 连接参数
    SERVER_URL = "opc.tcp://<PLC-IP>:<PORT>"
    USER = ""
    PASSWORD = ""
    SECURITY_POLICY = ""

    # TODO 2: NodeId。变量定义见 DB200_东华大学_V2.pdf，DB200 偏移 0/50/100/150
    NODE_IDS = {g: {"send": "TODO", "rev_done": "TODO"} for g in GROUPS}

    # TODO 3: send 区字段映射（PDF 变量名 → OPC UA 子节点）
    SEND_FIELDS = {
        "RADAR": {},         # 高低板车标志 / 有无垫木 / 长宽高 / 偏转 / 坐标X1~Z8
        "VISION_CORNER": {}, # 拍照位 / 拍照结果坐标 / 角点编号位
        "VISION_FORK": {},   # 拍照位 / 拍照结果坐标
        "VERTICALITY": {},   # 中心点_偏转0 / 中心点_偏转1
    }

    def __init__(self, *args, **kwargs):
        super().__init__(auto_ack=False)  # 现场不走模拟 ACK
        self.client = None
        # TODO 1: 建立 OPC UA 连接，例如
        #   from asyncua import Client
        #   self.client = Client(self.SERVER_URL)
        #   self.client.set_user(self.USER); self.client.set_password(self.PASSWORD)
        #   self.client.connect()

    def _require_client(self):
        if self.client is None:
            raise RuntimeError(
                "FieldDB200 未连接 OPC UA：请填 SERVER_URL / 凭据 / NODE_IDS 的 TODO，"
                "或改用 JUSHEN_RUNTIME_MODE=simulation 本机演练。"
            )

    def read_send(self, group: str) -> dict:
        """读 send 区（PLC→东华），供现场数据入口调用。"""
        self._require_client()
        # TODO 4: 按 NODE_IDS[group]['send'] 与 SEND_FIELDS[group] 读回字段
        raise NotImplementedError("TODO 4: 实现 OPC UA 读 send 区")

    def _write_rev_done(self, group: str) -> None:
        self._require_client()
        # TODO 5: self.client.get_node(self.NODE_IDS[group]['rev_done']).set_value(True)
        raise NotImplementedError("TODO 5: 实现 OPC UA 写 rev 处理完毕标志")

    def write_send(self, group, step_code, payload, run_id=None, pallet_id=None):
        """现场语义：不下传 send，只在 rev 回"处理完毕标志=1"。接口名保持不变。"""
        self._write_rev_done(group)
        rec = PendingTransfer(group=group, step_code=step_code,
                              payload=dict(payload), sent_at=now_text(),
                              run_id=run_id, pallet_id=pallet_id)
        rec.done.set()  # 写完 rev 即完成，不等对方 ACK
        rec.ack_at = rec.sent_at
        rec.parse_status = "已回复处理完毕标志"
        with self._lock:
            self.pending[group] = rec
            self.history.insert(0, {
                "time": rec.sent_at, "group": group, "step": step_code,
                "event": "写rev/处理完毕=1", "detail": rec.summary(),
                "run_id": run_id, "pallet_id": pallet_id,
            })
        return rec

    def acknowledge(self, group, parse_status=None, from_auto=False):
        """现场无"等对方 ACK"环节；保留接口供界面手动按钮调用。"""
        return False  # 若现场要求读 rev 回执，可在这里补 OPC UA 读取

    def snapshot(self):
        rows, history = super().snapshot()
        # TODO 6: 用 OPC UA 实时值覆盖 rows 的 start_flag/done_flag/step/pending
        return rows, history


def create_gateway() -> SimulatedDB200:
    """按运行模式创建 DB200 网关；业务层只认公共接口。"""
    if RUNTIME_MODE == "field":
        return FieldDB200()
    return SimulatedDB200(
        auto_ack=True,
        delay_ms=DEFAULT_ACK_DELAY_MS,
        parse_fail_rate=DEFAULT_PARSE_FAIL_RATE,
    )
