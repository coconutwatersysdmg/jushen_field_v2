"""Read the non-optimized DB200 layout with one Snap7 DB read per sample."""

from __future__ import annotations

from contextlib import contextmanager, suppress
import math
import struct

from snap7.client import Client
from snap7.error import client_errors
from snap7.type import Parameter

from services.db200_layout import AREAS


BLOCK_SIZE = 320
_FORMATS = {"Int": ">h", "DInt": ">i", "Real": ">f"}


def decode_block(data):
    if len(data) != BLOCK_SIZE:
        raise ValueError(f"DB200 应有 {BLOCK_SIZE} 字节，实际收到 {len(data)} 字节")
    readings, errors = {}, {}
    for area, fields in AREAS.items():
        row = {}
        for field in fields:
            byte, bit = map(int, field.offset.split("."))
            if field.plc_type == "Bool":
                value = bool(data[byte] & (1 << bit))
            else:
                value = struct.unpack_from(_FORMATS[field.plc_type], data, byte)[0]
                if field.plc_type == "Real" and not math.isfinite(value):
                    errors[area] = f"{field.name}（{field.offset}）包含非有限 REAL"
                    break
            row[field.name] = value
        else:
            readings[area] = row
    return readings, errors


def _error_text(exc):
    if exc.args and isinstance(exc.args[0], bytes):
        return exc.args[0].decode("utf-8", errors="replace")
    return str(exc)


def _read(client):
    try:
        data = client.db_read(200, 0, BLOCK_SIZE)
    except RuntimeError as exc:
        detail = _error_text(exc)
        # The high bits identify the Snap7 client error; the low bits carry
        # ISO/TCP errors. Native 2.0.2 exposes the code through get_last_error.
        code = client.get_last_error()
        reason = client_errors.get(code & 0xFFF00000)
        if reason in {"errCliNeedPassword", "errCliInvalidPassword", "errCliFunctionRefused"}:
            raise PermissionError(f"PLC 拒绝读取 DB200，请核对 S7 读取权限：{detail}") from exc
        if reason in {"errCliAddressOutOfRange", "errCliItemNotAvailable", "errCliPartialDataRead"}:
            raise ValueError(f"DB200 字节 0–319 不可读，请核对块号、长度及绝对地址访问：{detail}") from exc
        if code & 0x000FFFFF or reason == "errCliJobTimeout":
            raise ConnectionError(f"S7 读取 DB200 时连接失败：{detail}") from exc
        raise RuntimeError(f"S7 读取 DB200 失败：{detail}") from exc
    return decode_block(data)


@contextmanager
def s7_session(host, rack, slot, port):
    """Yield a synchronous read() returning (complete area readings, area errors)."""
    with Client() as client:
        for parameter in (Parameter.PingTimeout, Parameter.SendTimeout, Parameter.RecvTimeout):
            client.set_param(parameter, 2000)
        try:
            client.connect(host, rack, slot, tcp_port=port)
        except RuntimeError as exc:
            raise ConnectionError(f"无法连接 S7 {host}:{port}（机架 {rack}，槽 {slot}）：{_error_text(exc)}") from exc
        try:
            yield lambda: _read(client)
        finally:
            with suppress(RuntimeError):
                client.disconnect()
