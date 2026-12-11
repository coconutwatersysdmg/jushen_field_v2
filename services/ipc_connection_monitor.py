"""Nonblocking read/list checks for the three field IPC file shares."""
from __future__ import annotations

import json
import sys
from pathlib import Path

from PySide6.QtCore import QObject, QProcess, QProcessEnvironment, QTimer, Signal

from config import (CAMERA_HIK_PASSWORD, CAMERA_HIK_SHARE, CAMERA_HIK_USER,
                    CAMERA_MECH_PASSWORD, CAMERA_MECH_SHARE, CAMERA_MECH_USER,
                    RADAR_SMB_PASSWORD, RADAR_SMB_USER)
from services.vehicle_archive import SOURCE_DEFAULTS


ROOT = Path(__file__).resolve().parents[1]
PROBE_SCRIPT = ROOT / "scripts" / "ipc_connection_probe.py"
DEVICES = ("radar", "hik", "mech")
_IPC_PASSWORD_ENV = (
    "RADAR_SMB_PASSWORD", "JUSHEN_RADAR_SMB_PASSWORD",
    "HIK_SMB_PASSWORD", "JUSHEN_HIK_SMB_PASSWORD", "JUSHEN_HIK_PASSWORD",
    "MECH_SMB_PASSWORD", "JUSHEN_MECH_SMB_PASSWORD", "JUSHEN_MECH_PASSWORD",
    "JUSHEN_IPC_PROBE_PASSWORD",
)


def _target(device: str) -> tuple[str, str, str]:
    """Use the same configured source and account as that device's transfer path."""
    if device == "radar":
        path = ROOT / "lidar_config" / "lidar_pipeline.json"
        try:
            config = json.loads(path.read_text(encoding="utf-8"))
            source = config["source_share"]
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise ValueError(f"雷达源目录配置 {path} 无法读取：{exc}") from exc
        user, password = RADAR_SMB_USER, RADAR_SMB_PASSWORD
    elif device == "hik":
        source = CAMERA_HIK_SHARE or SOURCE_DEFAULTS["hik"]
        user, password = CAMERA_HIK_USER, CAMERA_HIK_PASSWORD
    elif device == "mech":
        source = CAMERA_MECH_SHARE or SOURCE_DEFAULTS["mech"]
        user, password = CAMERA_MECH_USER, CAMERA_MECH_PASSWORD
    else:
        raise ValueError(f"未知工控机设备：{device}")
    if not isinstance(source, str) or not source.strip():
        raise ValueError(f"{device} 未配置工控机源目录")
    return source.strip(), user, password


class IpcConnectionMonitor(QObject):
    """Probe each IPC in its own bounded child; never touch UNC from the GUI."""

    statusChanged = Signal(str, bool, str)

    def __init__(self, parent=None, *, interval_ms: int = 30000,
                 timeout_ms: int = 15000):
        super().__init__(parent)
        self._interval_ms = interval_ms
        self._timeout_ms = timeout_ms
        self._active = False
        self._jobs: dict[str, dict] = {}
        self._periodic = QTimer(self)
        self._periodic.setInterval(interval_ms)
        self._periodic.timeout.connect(self.refresh)

    def start(self) -> None:
        if self._active:
            return
        self._active = True
        self._periodic.start()
        self.refresh()

    def refresh(self) -> None:
        if not self._active:
            return
        for device in DEVICES:
            if device not in self._jobs:
                self._launch(device)

    def stop(self) -> None:
        self._active = False
        self._periodic.stop()
        jobs = list(self._jobs.values())
        self._jobs.clear()
        for job in jobs:
            process, watchdog = job["process"], job["watchdog"]
            watchdog.stop()
            watchdog.deleteLater()
            if process.state() != QProcess.ProcessState.NotRunning:
                process.kill()
                process.waitForFinished(1000)
            process.deleteLater()

    def _launch(self, device: str) -> None:
        try:
            source, user, password = _target(device)
        except ValueError as exc:
            self.statusChanged.emit(device, False, str(exc))
            return
        if not PROBE_SCRIPT.is_file():
            self.statusChanged.emit(device, False, f"连接检测脚本不存在：{PROBE_SCRIPT}")
            return

        process = QProcess(self)
        process.setProgram(sys.executable)
        process.setArguments([str(PROBE_SCRIPT), device])
        process.setWorkingDirectory(str(ROOT))
        process.setProcessChannelMode(QProcess.ProcessChannelMode.SeparateChannels)
        env = QProcessEnvironment.systemEnvironment()
        for key in _IPC_PASSWORD_ENV:
            env.remove(key)
        env.insert("JUSHEN_IPC_PROBE_SOURCE", source)
        env.insert("JUSHEN_IPC_PROBE_USER", user)
        env.insert("JUSHEN_IPC_PROBE_PASSWORD", password)
        env.insert("PYTHONIOENCODING", "utf-8")
        process.setProcessEnvironment(env)

        watchdog = QTimer(self)
        watchdog.setSingleShot(True)
        watchdog.setInterval(self._timeout_ms)
        self._jobs[device] = dict(process=process, watchdog=watchdog,
                                  source=source, password=password, timed_out=False)
        process.finished.connect(lambda code, _status, d=device: self._finish(d, code))
        process.errorOccurred.connect(lambda error, d=device: self._process_error(d, error))
        watchdog.timeout.connect(lambda d=device: self._timeout(d))
        watchdog.start()
        process.start()

    def _timeout(self, device: str) -> None:
        job = self._jobs.get(device)
        if not job:
            return
        job["timed_out"] = True
        process = job["process"]
        if process.state() != QProcess.ProcessState.NotRunning:
            process.kill()
        else:
            self._finish(device, -1)

    def _process_error(self, device: str, error) -> None:
        job = self._jobs.get(device)
        if job and error == QProcess.ProcessError.FailedToStart:
            self._finish(device, -1, f"检测进程无法启动：{job['process'].errorString()}")

    def _finish(self, device: str, code: int, override: str = "") -> None:
        job = self._jobs.pop(device, None)
        if job is None:
            return
        process, watchdog = job["process"], job["watchdog"]
        watchdog.stop()
        watchdog.deleteLater()
        raw = bytes(process.readAllStandardOutput()).decode("utf-8", errors="replace")
        stderr = bytes(process.readAllStandardError()).decode("utf-8", errors="replace")
        process.deleteLater()
        if job["timed_out"]:
            ok, detail = False, f"{job['source']}：连接或目录读取超过 {self._timeout_ms // 1000} 秒"
        elif override:
            ok, detail = False, f"{job['source']}：{override}"
        else:
            try:
                payload = json.loads(next(line for line in reversed(raw.splitlines()) if line.strip()))
                if payload.get("device") != device:
                    raise ValueError("设备编号不符")
                ok = bool(payload["ok"]) and code == 0
                detail = str(payload["detail"])
            except (KeyError, StopIteration, ValueError, TypeError) as exc:
                ok = False
                diagnostic = stderr.strip() or raw.strip() or str(exc)
                detail = f"{job['source']}：检测进程异常（退出码 {code}）：{diagnostic[:500]}"
        password = job["password"]
        if password:
            detail = detail.replace(password, "******")
        if self._active:
            self.statusChanged.emit(device, ok, detail)
