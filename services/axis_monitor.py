"""Read live gantry encoder values independently of DB200 event collection."""

from __future__ import annotations

from contextlib import contextmanager, suppress
from dataclasses import dataclass
from datetime import datetime
import math
import struct
import threading

from services.axis_settings import AxisSettings, load_axis_settings


_FORMATS = {"DINT": "i", "REAL": "f", "LREAL": "d"}
_RETRY_SECONDS = 2.0


@dataclass(frozen=True)
class AxisSnapshot:
    values: tuple[int | float, ...] | None
    status: str
    sampled_at: datetime | None


@contextmanager
def _s7_connection(settings):
    from snap7.client import Client
    from snap7.type import Parameter

    with Client() as client:
        for parameter in (Parameter.PingTimeout, Parameter.SendTimeout, Parameter.RecvTimeout):
            client.set_param(parameter, 1500)
        try:
            client.connect(settings.host, settings.rack, settings.slot, tcp_port=settings.port)
            yield client
        finally:
            with suppress(RuntimeError):
                client.disconnect()


def _read_blocks(axes):
    """Read adjacent axis coordinates together in one S7 request."""
    formats = [_FORMATS[axis.data_type] for axis in axes]
    contiguous = all(left.db == right.db and left.offset + struct.calcsize(">" + fmt) == right.offset
                     for left, right, fmt in zip(axes, axes[1:], formats))
    if contiguous:
        return [(axes[0].db, axes[0].offset, struct.Struct(">" + "".join(formats)))]
    return [(axis.db, axis.offset, struct.Struct(">" + fmt)) for axis, fmt in zip(axes, formats)]


def _read_values(client, blocks, cancelled):
    values = []
    for db, offset, decoder in blocks:
        if cancelled():
            raise InterruptedError("读取已停止")
        data = client.db_read(db, offset, decoder.size)
        if data is None or len(data) != decoder.size:
            raise ValueError(f"DB{db} 字节 {offset} 未返回完整的 {decoder.size} 字节")
        decoded = decoder.unpack(data)
        if not all(math.isfinite(value) for value in decoded):
            raise ValueError(f"DB{db} 字节 {offset} 读到无效坐标，请核对地址及类型")
        values.extend(decoded)
    return tuple(values)


class AxisMonitor:
    def __init__(self, settings: AxisSettings | None = None, *, connection=_s7_connection):
        self._settings = load_axis_settings() if settings is None else settings
        self._connection = connection
        self._lock = threading.Lock()
        self._thread = None
        self._interrupt = threading.Event()
        self._wanted = False
        self._snapshot = AxisSnapshot(None, "已停止", None)

    @property
    def settings(self):
        with self._lock:
            return self._settings

    def snapshot(self) -> AxisSnapshot:
        with self._lock:
            return self._snapshot

    def configure(self, settings: AxisSettings):
        with self._lock:
            if settings == self._settings:
                return
            self._settings = settings
            self._interrupt.set()
            self._snapshot = AxisSnapshot(None, "正在连接 PLC" if self._wanted else "已停止", None)

    def start(self):
        with self._lock:
            if self._wanted:
                return
            self._wanted = True
            self._snapshot = AxisSnapshot(None, "正在连接 PLC", self._snapshot.sampled_at)
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="s7-axis-monitor", daemon=True)
                self._thread.start()

    def stop(self, timeout: float = 0) -> bool:
        """Immediately invalidate the display; optionally wait for the native client to close."""
        with self._lock:
            self._wanted = False
            self._interrupt.set()
            self._snapshot = AxisSnapshot(None, "已停止", self._snapshot.sampled_at)
            thread = self._thread
        if thread is not None and timeout > 0:
            thread.join(timeout)
        return thread is None or not thread.is_alive()

    def _run(self):
        while True:
            with self._lock:
                if not self._wanted:
                    self._thread = None
                    return
                settings = self._settings
                interrupted = self._interrupt = threading.Event()
            try:
                blocks = _read_blocks(settings.axes)
                with self._connection(settings) as client:
                    while not interrupted.is_set():
                        values = _read_values(client, blocks, interrupted.is_set)
                        with self._lock:
                            if not interrupted.is_set():
                                self._snapshot = AxisSnapshot(values, "读取中", datetime.now().astimezone())
                        interrupted.wait(settings.interval_ms / 1000)
            except Exception as exc:
                with self._lock:
                    if not interrupted.is_set():
                        error = exc.args[0] if exc.args else type(exc).__name__
                        if isinstance(error, bytes):
                            error = error.decode("utf-8", errors="replace")
                        self._snapshot = AxisSnapshot(None, f"读取失败，2 秒后重试 · {error}",
                                                      self._snapshot.sampled_at)
                interrupted.wait(_RETRY_SECONDS)
