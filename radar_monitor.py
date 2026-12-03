# -*- coding: utf-8 -*-
"""工控机文件夹监控 → 本机计算 → 界面自动跳 tab。

迁移自老现场程序 jushen_field_test：
  - scripts/radar_sync.ps1             SMB 拉取工控机共享目录（现场模式启动）
  - services/itl_conversion_service.py 本地 ITL → PCD 轮询
  - services/point_cloud_processing_service.py  PCD → 车板几何/角点（PointNet++）
  - utils/pcd_preview.py                PCD 俯视图

本机演练：不连 SMB，只扫本地目录；simulator.py 会把假 PCD / 假照片写进来，
监控发现后同样发信号，界面自动跳到对应 tab，跟现场行为一致。
"""
from __future__ import annotations

import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

from PySide6.QtCore import QObject, QTimer, Signal

from config import (AUTO_SWITCH_TAB, CAMERA_HIK_SHARE, CAMERA_MECH_SHARE,
                    CAMERA_SHARE_PASSWORD, CAMERA_SHARE_USER, CAMERA_SYNC_INTERVAL_S,
                    RADAR_AUTO_ALGORITHM, RADAR_ITL_DIR, RADAR_PCD_DIR,
                    RADAR_SYNC_ENABLED, MONITOR_IMAGE_DIRS, MONITOR_PCD_DIRS)
from storage import Database, dumps, now_text

RADAR_CONFIG = Path(__file__).resolve().parent / "radar_config" / "radar_pipeline.json"
RADAR_SCRIPT = Path(__file__).resolve().parent / "scripts" / "radar_sync.ps1"
FOLDER_SYNC_SCRIPT = Path(__file__).resolve().parent / "scripts" / "folder_sync.ps1"
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}


class RadarMonitor(QObject):
    """扫描本地目录，发现新数据发信号；现场模式额外拉 SMB 共享目录。"""

    radarPcdReady = Signal(str, dict)      # pcd 路径, 算法结果（可能为空）
    cameraImageReady = Signal(str, str)    # 图片路径, 'hik' / 'mech'
    monitorLog = Signal(str)

    def __init__(self, db: Database, parent=None):
        super().__init__(parent)
        self.db = db
        self._seen_pcd: set[str] = set()
        self._seen_images: set[str] = set()
        self._seen_itl: set[str] = set()
        self._processing: set[str] = set()
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="radar-alg")
        self._sync_process = None
        self._camera_sync_processes: list = []
        self._service = None
        self._itl_watcher = None
        self.timer = QTimer(self)
        self.timer.setInterval(700)
        self.timer.timeout.connect(self.poll)
        self._auto_switch = AUTO_SWITCH_TAB
        for folder in (RADAR_ITL_DIR, RADAR_PCD_DIR):
            folder.mkdir(parents=True, exist_ok=True)

    # ------------------------------------------------------------------ 生命周期
    def start(self) -> None:
        # 启动时已存在的文件不算"新到达"，避免一打开界面就乱跳 tab。
        self._seen_pcd = self._existing(MONITOR_PCD_DIRS, {".pcd"})
        self._seen_images = self._existing(MONITOR_IMAGE_DIRS, IMAGE_SUFFIXES)
        self._seen_itl = self._existing((RADAR_ITL_DIR,), {".itl"})
        if RADAR_SYNC_ENABLED:
            self._start_sync_script()
        self._start_camera_sync()
        self.timer.start()
        mode = "现场：已启动 SMB 共享拉取" if RADAR_SYNC_ENABLED else "本机演练：仅扫描本地目录"
        self.monitorLog.emit(f"[文件夹监控] {mode}；PCD/图像到达会自动跳到对应 tab")

    def stop(self) -> None:
        self.timer.stop()
        self._pool.shutdown(wait=False)
        processes = ([self._sync_process] if self._sync_process else []) + self._camera_sync_processes
        for proc in processes:
            if proc and proc.poll() is None:
                proc.terminate()

    def set_auto_switch(self, enabled: bool) -> None:
        self._auto_switch = bool(enabled)

    @property
    def auto_switch(self) -> bool:
        return self._auto_switch

    # ------------------------------------------------------------------ 扫描
    @staticmethod
    def _existing(dirs, suffixes: set[str]) -> set[str]:
        found: set[str] = set()
        for folder in dirs:
            path = Path(folder)
            if not path.is_dir():
                continue
            for file in path.iterdir():
                if file.is_file() and file.suffix.lower() in suffixes:
                    found.add(str(file.resolve()))
        return found

    def poll(self) -> None:
        try:
            self._poll_itl()
            self._poll_pcd()
            self._poll_images()
        except Exception as exc:  # 监控不能把主界面带崩
            self.monitorLog.emit(f"[文件夹监控] 扫描异常：{type(exc).__name__}: {exc}")

    def _poll_itl(self) -> None:
        if not RADAR_AUTO_ALGORITHM:
            return
        try:
            from radar.itl_conversion_service import ItlConversionWatcher
            for file in sorted(RADAR_ITL_DIR.glob("*.itl")):
                key = str(file.resolve())
                if key in self._seen_itl:
                    continue
                self._seen_itl.add(key)
                self.monitorLog.emit(f"[雷达] 发现 ITL：{file.name}，转 PCD…")
                if self._itl_watcher is None:
                    self._itl_watcher = ItlConversionWatcher.from_config(log=self._log)
                self._pool.submit(self._safe_itl_convert, file)
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] ITL 转换未启用：{exc}")

    def _safe_itl_convert(self, file: Path) -> None:
        try:
            if self._itl_watcher is not None:
                self._itl_watcher.scan_once()
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] ITL→PCD 失败：{file.name}：{exc}")

    def _poll_pcd(self) -> None:
        for folder in MONITOR_PCD_DIRS:
            path = Path(folder)
            if not path.is_dir():
                continue
            for file in sorted(path.glob("*.pcd")):
                key = str(file.resolve())
                if key in self._seen_pcd:
                    continue
                self._seen_pcd.add(key)
                self.monitorLog.emit(f"[雷达] 收到点云：{file.name}")
                if RADAR_AUTO_ALGORITHM:
                    self._pool.submit(self._safe_algorithm, file)
                else:
                    self.radarPcdReady.emit(key, {})
                break

    def _safe_algorithm(self, file: Path) -> None:
        try:
            if self._service is None:
                from radar.point_cloud_processing_service import PointCloudProcessingService
                self._service = PointCloudProcessingService()
            result = self._service.process_file(file, result_tag=file.stem)
            self._store_result(file, result)
            self.monitorLog.emit(
                f"[雷达] 算法完成：{file.name}，{len(result.get('corner_points_xyz_mm') or [])} 角点"
            )
            self.radarPcdReady.emit(str(file.resolve()), result)
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] 算法失败：{file.name}：{type(exc).__name__}: {exc}")
            # 算法失败也要让用户看到点云 tab
            self.radarPcdReady.emit(str(file.resolve()), {"error": str(exc)})

    def _poll_images(self) -> None:
        kinds = ("hik", "mech", "hik", "mech")
        for folder, kind in zip(MONITOR_IMAGE_DIRS, kinds):
            path = Path(folder)
            if not path.is_dir():
                continue
            for file in sorted(path.iterdir()):
                if not file.is_file() or file.suffix.lower() not in IMAGE_SUFFIXES:
                    continue
                key = str(file.resolve())
                if key in self._seen_images:
                    continue
                self._seen_images.add(key)
                self.monitorLog.emit(f"[相机] 收到{ '海康' if kind=='hik' else '梅卡' }图像：{file.name}")
                self.cameraImageReady.emit(key, kind)

    # ------------------------------------------------------------------ SMB
    def _start_camera_sync(self) -> None:
        """现场：两台相机照片也从工控机共享目录拉到本机；没配地址就只扫本地。"""
        tasks = []
        if CAMERA_HIK_SHARE:
            tasks.append((CAMERA_HIK_SHARE, MONITOR_IMAGE_DIRS[0]))
        if CAMERA_MECH_SHARE:
            tasks.append((CAMERA_MECH_SHARE, MONITOR_IMAGE_DIRS[1]))
        for source, destination in tasks:
            try:
                command = [
                    "powershell.exe", "-NoProfile", "-WindowStyle", "Hidden", "-ExecutionPolicy", "Bypass",
                    "-File", str(FOLDER_SYNC_SCRIPT), "-SourcePath", source,
                    "-DestinationPath", str(destination),
                    "-IntervalSeconds", str(max(1, int(CAMERA_SYNC_INTERVAL_S))),
                    "-Suffixes", ".jpg,.jpeg,.png,.bmp",
                ]
                if CAMERA_SHARE_USER:
                    command += ["-User", CAMERA_SHARE_USER, "-Password", CAMERA_SHARE_PASSWORD]
                proc = subprocess.Popen(
                    command, cwd=str(FOLDER_SYNC_SCRIPT.parent.parent),
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                )
                self._camera_sync_processes.append(proc)
                self.monitorLog.emit(f"[相机] 共享目录拉取已启动：{source} → {destination}")
            except Exception as exc:
                self.monitorLog.emit(f"[相机] 共享目录拉取启动失败：{source}：{exc}")

    def _start_sync_script(self) -> None:
        try:
            cfg = json.loads(RADAR_CONFIG.read_text(encoding="utf-8"))
            command = [
                "powershell.exe", "-NoProfile", "-WindowStyle", "Hidden", "-ExecutionPolicy", "Bypass",
                "-File", str(RADAR_SCRIPT), "-SourcePath", str(cfg["source_share"]),
                "-DestinationPath", str(RADAR_ITL_DIR),
                "-IntervalSeconds", str(max(1, int(cfg.get("poll_seconds", 10)))),
                "-StableSeconds", str(max(0, int(cfg.get("stable_seconds", 3)))),
            ]
            self._sync_process = subprocess.Popen(
                command, cwd=str(RADAR_SCRIPT.parent.parent),
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            self.monitorLog.emit(f"[雷达] 共享目录拉取已启动：{cfg['source_share']}")
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] 共享目录拉取启动失败：{exc}")

    # ------------------------------------------------------------------ 落库
    def _store_result(self, pcd: Path, result: dict[str, Any]) -> None:
        if not result or result.get("error"):
            return
        boards = result.get("boards") or []
        if not boards:
            return
        board = boards[0]
        runs = self.db.fetch("vehicle_run", order="run_id DESC", limit=1)
        run_id = runs[0]["run_id"] if runs else None
        try:
            row = {
                "run_id": run_id,
                "point_cloud_path": str(pcd.resolve()),
                "corners_json": dumps(result.get("corner_points_xyz_mm") or []),
                "rough_corners_json": dumps(result.get("corner_points_xyz_mm") or []),
                "hik_guide_json": "[]",
                "high_low_board_flag": 1 if result.get("is_high_low_board") else 0,
                "length": board.get("length_mm"),
                "width": board.get("width_mm"),
                "height": board.get("height_mean_mm"),
                "deflection_angle": (result.get("truck_rotation") or {}).get("angle_deg"),
                "scan_time": now_text(),
                "measured_at": now_text(),
            }
            self.db.insert("radar_measure", row)
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] 算法结果落库失败：{exc}")

    def _log(self, message: str) -> None:
        self.monitorLog.emit(message)
