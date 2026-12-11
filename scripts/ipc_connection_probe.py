# -*- coding: utf-8 -*-
"""One bounded, read-only IPC directory probe, launched in a child process.

The GUI passes only this device's source and credential in the child environment.
There is deliberately no ``net use /delete``: a health check must not break an
ongoing camera or radar transfer.
"""
from __future__ import annotations

import ctypes
import json
import os
import re
import socket
import sys


DEVICE_NAMES = {"radar": "雷达", "hik": "海康", "mech": "梅卡"}
WINDOWS_ERRORS = {
    5: "共享目录拒绝访问，请检查读取权限",
    53: "找不到工控机或共享路径，请检查网络和共享名",
    67: "找不到共享名，请检查工控机共享配置",
    1219: "Windows 已用另一套凭据连接该工控机；请检查现有 SMB 会话",
    1326: "共享账号或密码不正确",
}


def _unc_share(source: str) -> tuple[str, str] | None:
    normalized = source.replace("/", "\\")
    if not normalized.startswith("\\\\"):
        return None
    match = re.match(r"^\\\\([^\\]+)\\([^\\]+)(?:\\|$)", normalized)
    if not match:
        raise ValueError("共享路径格式不正确，应为 \\\\主机\\共享名\\目录")
    return match.group(1), f"\\\\{match.group(1)}\\{match.group(2)}"


def _read_directory(source: str) -> None:
    # Iterating once checks listing permission. An empty, readable folder is OK.
    with os.scandir(source) as entries:
        next(entries, None)


def _connect_share(share: str, user: str, password: str) -> int:
    if os.name != "nt":
        return 50  # Windows SMB authentication is unavailable on this host.

    class NetResource(ctypes.Structure):
        _fields_ = [
            ("scope", ctypes.c_ulong),
            ("type", ctypes.c_ulong),
            ("display_type", ctypes.c_ulong),
            ("usage", ctypes.c_ulong),
            ("local_name", ctypes.c_wchar_p),
            ("remote_name", ctypes.c_wchar_p),
            ("comment", ctypes.c_wchar_p),
            ("provider", ctypes.c_wchar_p),
        ]

    resource = NetResource()
    resource.type = 1  # RESOURCETYPE_DISK
    resource.remote_name = share
    connect = ctypes.windll.mpr.WNetAddConnection2W
    connect.argtypes = [ctypes.POINTER(NetResource), ctypes.c_wchar_p,
                        ctypes.c_wchar_p, ctypes.c_ulong]
    connect.restype = ctypes.c_ulong
    return int(connect(ctypes.byref(resource), password or None, user or None, 0))


def _error(exc: BaseException, password: str) -> str:
    code = getattr(exc, "winerror", None)
    if code in WINDOWS_ERRORS:
        return f"{WINDOWS_ERRORS[code]}（Windows 错误 {code}）"
    detail = str(exc)
    if password:
        detail = detail.replace(password, "******")
    if isinstance(exc, FileNotFoundError):
        return f"目标目录不存在：{detail}"
    if isinstance(exc, PermissionError):
        return f"没有读取权限：{detail}"
    return f"{type(exc).__name__}: {detail}"


def probe(source: str, user: str, password: str) -> tuple[bool, str]:
    if not source:
        return False, "未配置工控机源目录"
    try:
        remote = _unc_share(source)
    except ValueError as exc:
        return False, f"{source}：{exc}"
    if remote:
        host, share = remote
        try:
            with socket.create_connection((host, 445), timeout=2):
                pass
        except OSError as exc:
            return False, f"{source}：无法连接 {host}:445（SMB），{_error(exc, password)}"

    try:
        _read_directory(source)
        return True, f"已连接并可列出目录：{source}"
    except OSError as exc:
        if not remote:
            return False, f"{source}：{_error(exc, password)}"
        first_error = _error(exc, password)

    host, share = remote
    try:
        code = _connect_share(share, user, password)
    except OSError as exc:
        return False, f"{source}：共享认证调用失败，{_error(exc, password)}"
    if code != 0:
        reason = WINDOWS_ERRORS.get(code, f"共享认证失败，Windows 错误 {code}")
        return False, f"{source}：{reason}；原目录读取失败：{first_error}"
    try:
        _read_directory(source)
    except OSError as exc:
        return False, f"{source}：共享已连接，但目标目录仍无法列出：{_error(exc, password)}"
    return True, f"已连接并可列出目录：{source}"


def main() -> int:
    device = sys.argv[1] if len(sys.argv) == 2 else ""
    if device not in DEVICE_NAMES:
        return 2
    source = os.environ.get("JUSHEN_IPC_PROBE_SOURCE", "")
    user = os.environ.get("JUSHEN_IPC_PROBE_USER", "")
    password = os.environ.get("JUSHEN_IPC_PROBE_PASSWORD", "")
    try:
        ok, detail = probe(source, user, password)
    except Exception as exc:
        ok, detail = False, f"{source}：检测异常，{_error(exc, password)}"
    print(json.dumps({"device": device, "ok": ok, "detail": detail},
                     ensure_ascii=False), flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
