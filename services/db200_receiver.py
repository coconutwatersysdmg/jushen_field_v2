"""Read DB200 vehicle boundaries and archive the business signals from each poll."""
from __future__ import annotations

import asyncio
import logging
import threading
from contextlib import aclosing
from datetime import datetime
from ipaddress import IPv4Address, ip_address
from time import monotonic
from urllib.parse import urlsplit
from uuid import uuid4

from config import (GROUP_LABELS, OPCUA_ENDPOINT, OPCUA_PASSWORD, OPCUA_POLL_S,
                    OPCUA_ROOT_NODEID, OPCUA_SECURITY, OPCUA_USER, PLC_PROTOCOL,
                    S7_IP, S7_POLL_S, S7_PORT, S7_RACK, S7_SLOT)
from services.db200_layout import (AREAS, RADAR_PHOTO_FLAG, RADAR_SEND,
                                   RADAR_SERIAL_WORD, VEHICLE_END_FLAG)


_GROUP_PREFIX = {
    "RADAR": "雷达数据", "VISION_CORNER": "视觉角点",
    "VISION_FORK": "视觉引导叉取", "VERTICALITY": "视觉垂直度",
}


def _opcua_url(address: str) -> str:
    """Convert a PLC IP to a transport URL and preserve a configured server port/path."""
    if "://" not in address:
        try:
            ip = ip_address(address)
        except ValueError:
            raise ValueError("JUSHEN_OPCUA_ENDPOINT 应填写 PLC IP 或完整的 opc.tcp:// 地址") from None
        host = str(ip) if ip.version == 4 else f"[{ip}]"
        address = f"opc.tcp://{host}"
    url = urlsplit(address)
    if url.scheme != "opc.tcp" or not url.hostname or url.username is not None or url.password is not None:
        raise ValueError("OPC UA 端点应使用 opc.tcp://，凭据请单独设置")
    if url.port is None:
        # asyncua passes the parsed port directly to the socket, even when omitted.
        url = url._replace(netloc=url.netloc.rstrip(":") + ":4840")
    return url.geturl()


class FieldDB200:
    """根据雷达流水号登记车辆，按各组开始上升沿归档 send 和可读的 rev。"""

    def __init__(self, db, *, endpoint=None, poll_s=None, root_id=OPCUA_ROOT_NODEID,
                 protocol=None, on_signal=None):
        self.db = db
        # 写库成功后通知 UI（后台线程调用；UI 侧用 Qt 信号转到界面线程）。
        self.on_signal = on_signal
        self.on_vehicle_end = self.on_vehicle_resume = self.on_vehicle_unconfirmed = None
        # Keep explicit opc.tcp URLs usable by callers of the earlier receiver.
        self.protocol = protocol or ("opcua" if endpoint and endpoint.strip().startswith("opc.tcp://")
                                     else PLC_PROTOCOL)
        if self.protocol == "s7":
            self.address = str(IPv4Address(S7_IP if endpoint is None else endpoint.strip()))
            self.rack, self.slot, self.port = int(S7_RACK), int(S7_SLOT), int(S7_PORT)
            if not (0 <= self.rack <= 7 and 0 <= self.slot <= 31 and 1 <= self.port <= 65535):
                raise ValueError("S7 机架范围 0–7、槽范围 0–31、TCP 端口范围 1–65535")
            self.endpoint = f"s7://{self.address}:{self.port}/rack/{self.rack}/slot/{self.slot}/db/200"
            self.protocol_label = "S7"
            self.connection_info = f"{self.address} · Rack {self.rack} / Slot {self.slot} · DB200"
            if poll_s is None:
                poll_s = S7_POLL_S
        elif self.protocol == "opcua":
            self.address = (OPCUA_ENDPOINT if endpoint is None else endpoint).strip()
            self.endpoint = _opcua_url(self.address)
            self.protocol_label = "OPC UA"
            self.connection_info = self.address
            if poll_s is None:
                poll_s = OPCUA_POLL_S
        else:
            raise ValueError("DB200 采集协议须为 s7 或 opcua")
        self.poll_s = float(poll_s)
        if not 0 < self.poll_s <= 3600:
            raise ValueError("PLC 采集间隔应大于 0 秒且不超过 3600 秒")
        self.root_id = root_id
        self._lock = threading.Lock()
        self._closing = threading.Event()
        self._thread = None
        self._loop = self._task = None
        self._status = "等待连接"
        self._detail = ""
        self._values = {}
        self._saved_at = {}
        self._unconfirmed_vehicle = None

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._closing.clear()
        with self._lock:
            self._saved_at.clear()
            self._values = {}
            self._status, self._detail = "正在连接", ""
        self._thread = threading.Thread(target=self._run, name=f"db200-{self.protocol}", daemon=True)
        self._thread.start()

    def stop(self):
        """Request shutdown; the window may retry after an in-flight SQL write."""
        first_request = not self._closing.is_set()
        self._closing.set()
        with self._lock:
            if first_request and self._loop and self._task:
                self._loop.call_soon_threadsafe(self._task.cancel)
        if self._thread:
            self._thread.join(timeout=0.05)
        return not (self._thread and self._thread.is_alive())

    def _run(self):
        try:
            asyncio.run(self._receive())
        except asyncio.CancelledError:
            pass
        except Exception as exc:
            logging.getLogger(__name__).exception("DB200 采集停止")
            self._set_status("采集停止", self._error(exc), clear=True)

    @staticmethod
    def _error(exc):
        detail = str(exc).strip() or type(exc).__name__
        # Some library errors echo the security-string argument, including key material.
        for secret in (OPCUA_SECURITY, OPCUA_PASSWORD):
            if secret:
                detail = detail.replace(secret, "***")
        return detail

    def _set_status(self, status, detail="", *, clear=False):
        with self._lock:
            self._status, self._detail = status, detail
            if clear:
                self._values = {}

    async def _s7_samples(self):
        from services.db200_s7 import s7_session

        # This loop belongs to the receiver thread. Keep the native client on
        # that thread, including disconnect, even if the UI requests a stop.
        with s7_session(self.address, self.rack, self.slot, self.port) as read:
            self._set_status("正在读取 DB200")
            while not self._closing.is_set():
                yield read()

    async def _opcua_samples(self):
        from asyncua import Client
        from services.db200_opcua import read_areas, resolve_nodes

        client = Client(self.endpoint, timeout=4)
        if OPCUA_SECURITY:
            await client.set_security_string(OPCUA_SECURITY)
        if OPCUA_USER:
            client.set_user(OPCUA_USER)
            client.set_password(OPCUA_PASSWORD)
        async with client:
            self._set_status("正在查找 DB200")
            nodes = await resolve_nodes(client, self.root_id)
            next_browse = monotonic() + 30
            while not self._closing.is_set():
                values, errors = await read_areas(client, nodes)
                yield values, errors
                if errors and monotonic() >= next_browse:
                    nodes = await resolve_nodes(client, self.root_id)
                    next_browse = monotonic() + 30

    def _open_vehicle_state(self):
        from hashlib import sha256
        source = sha256(self.endpoint.encode('utf-8')).digest()
        rows = self.db._run_sql(
            "SELECT active_run_id,active_serial FROM plc_db200_vehicle_state "
            "WHERE source_hash=%s AND active_run_id IS NOT NULL", (source,), fetch=True)
        return rows[0] if rows else None

    async def _check_open_vehicle(self):
        # Keep this sampled edge until persistence can tell us who owned the last cycle.
        while True:
            try:
                return await asyncio.to_thread(self._open_vehicle_state)
            except Exception as exc:
                self._set_status("读取在途车次失败，正在重试", self._error(exc))
                await asyncio.sleep(3)

    async def _receive(self):
        open_samples = self._s7_samples if self.protocol == "s7" else self._opcua_samples
        with self._lock:
            self._loop, self._task = asyncio.get_running_loop(), asyncio.current_task()
        unconfirmed = self._unconfirmed_vehicle
        try:
            while not self._closing.is_set():
                try:
                    self._set_status("正在连接", clear=True)
                    async with aclosing(open_samples()) as samples:
                        previous_starts = {}
                        previous_control = None
                        async for values, errors in samples:
                            sampled_at = datetime.now()
                            with self._lock:
                                self._values = values
                            starts = {area: fields["开始处理标志"] for area, fields in values.items()
                                      if "开始处理标志" in fields}
                            radar = values.get(RADAR_SEND)
                            control = ((radar[RADAR_PHOTO_FLAG], radar[VEHICLE_END_FLAG],
                                        radar[RADAR_SERIAL_WORD]) if radar is not None else None)
                            control_changed = control is not None and control != previous_control
                            batch = {}
                            for send, high in starts.items():
                                if send == RADAR_SEND:
                                    continue
                                if high and previous_starts.get(send) is False:
                                    batch[send] = values[send]
                                    rev = send.removesuffix("send") + "rev"
                                    if rev in values:
                                        batch[rev] = values[rev]
                            resync = control is not None and previous_control is None
                            if resync and not unconfirmed and not control[1] and not (control[0] and 1 <= control[2] <= 30000):
                                unconfirmed = await self._check_open_vehicle()
                                self._unconfirmed_vehicle = unconfirmed
                                if unconfirmed and callable(self.on_vehicle_unconfirmed):
                                    try:
                                        self.on_vehicle_unconfirmed(sampled_at)
                                    except Exception:
                                        logging.getLogger(__name__).exception("DB200 待确认通知失败")
                            if unconfirmed and control:
                                old_serial = unconfirmed['active_serial']
                                different_vehicle = (control[0] and 1 <= control[2] <= 30000
                                                     and old_serial is not None and control[2] != old_serial)
                                if control[1] or different_vehicle:
                                    # Only a real end or a numbered scan can resolve a missed boundary.
                                    resync = True
                                    unconfirmed = None
                            if batch or (control_changed and not unconfirmed):
                                # Keep the first photo-complete frame even if 304 still
                                # holds zero or the previous serial. Storage recognizes
                                # an already-open cycle when its number arrives later.
                                radar_snapshot = {}
                                if control_changed and not unconfirmed and control[0] and not control[1]:
                                    radar_snapshot = {a: values[a] for a in (RADAR_SEND, "雷达数据rev")
                                                      if a in values}
                                owner_control = None if unconfirmed else control
                                saved = await self._save(batch, sampled_at, owner_control, radar_snapshot,
                                    resync=resync and not unconfirmed, notify=owner_control is not None)
                                self._unconfirmed_vehicle = unconfirmed
                                if control_changed and not unconfirmed and not self._closing.is_set():
                                    # Notify only after the unchanged PLC transaction has committed.
                                    try:
                                        if control[1] and (previous_control is None or not previous_control[1]):
                                            if callable(self.on_vehicle_end):
                                                self.on_vehicle_end(sampled_at)
                                        elif (resync and control[0] and not control[1] and 1 <= control[2] <= 30000
                                              and RADAR_SEND not in (saved or {}) and callable(self.on_vehicle_resume)):
                                            self.on_vehicle_resume(control[2], sampled_at)
                                    except Exception:
                                        logging.getLogger(__name__).exception("DB200 车次通知失败")
                            # A missing area or a new session must establish a fresh baseline.
                            previous_starts = starts
                            previous_control = control
                            detail = [f"{k}：{v}" for k, v in errors.items()]
                            if unconfirmed:
                                detail.append('重连后车次待确认。已归档原始信号，等待整车结束或雷达给出新的有效流水号。')
                            self._set_status(f"采集中 {len(values)}/{len(AREAS)} 组" if values
                                             else "等待可读数据",
                                             "\n".join(detail))
                            await asyncio.sleep(self.poll_s)
                except Exception as exc:
                    status, _ = self.status()
                    failure = f"{self.protocol_label} 连接失败" if status == "正在连接" else "DB200 读取失败"
                    self._set_status(f"{failure}，5 秒后重试", self._error(exc), clear=True)
                    await asyncio.sleep(5)
        finally:
            with self._lock:
                self._loop = self._task = None
                self._values = {}

    async def _save(self, values, sampled_at, radar_control, radar_snapshot, *, resync, notify=True):
        # This receipt only distinguishes retries of this poll. The PLC supplies
        # the vehicle identity; storage returns the committed event's lookup key.
        receipt_key = str(uuid4())
        while True:
            try:
                saved = await asyncio.to_thread(self.db.save_db200_vehicle_poll, values,
                                                self.endpoint, sampled_at, receipt_key,
                                                radar_control=radar_control, radar_snapshot=radar_snapshot,
                                                resync=resync)
            except Exception as exc:
                self._set_status("写库失败，正在重试", self._error(exc))
                await asyncio.sleep(3)
            else:
                with self._lock:
                    self._saved_at.update(dict.fromkeys(saved, sampled_at))
                if notify and callable(self.on_signal):
                    # 一个上升沿只按 send 区通知一次（rev 是同批镜像，不重复通知）；
                    # 回调只做入队/发信号，不做写库或界面操作。
                    for area, key in saved.items():
                        if area.endswith("rev"):
                            continue
                        try:
                            self.on_signal(area, key, sampled_at)
                        except Exception:
                            logging.getLogger(__name__).exception("DB200 信号通知失败")
                return saved

    def status(self):
        with self._lock:
            return self._status, self._detail

    def snapshot(self):
        with self._lock:
            rows = []
            for group, prefix in _GROUP_PREFIX.items():
                send, rev = prefix + "send", prefix + "rev"
                latest = max((self._saved_at[a] for a in (send, rev) if a in self._saved_at),
                             default=None)
                rows.append(dict(
                    label=GROUP_LABELS[group],
                    start_flag=self._values.get(send, {}).get("开始处理标志"),
                    done_flag=self._values.get(rev, {}).get("处理完毕标志"),
                    payload=latest.strftime("%H:%M:%S") if latest else "",
                ))
            return rows, []
