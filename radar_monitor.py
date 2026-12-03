# -*- coding: utf-8 -*-
"""雷达链路：工控机 ITL → 本机转 PCD → PointNet++ 识别 → 界面自动跳 tab。

真实链路（现场模式）：
  1. 实时监控工控机共享文件夹（scripts/radar_sync.ps1，SMB 拉取新 ITL）
  2. services/itl_conversion_service.py 轮询新 ITL，本机转换成 PCD
  3. radar.point_cloud_processing_service.py 对 PCD 跑 PointNet++ 分割/角点
  4. 结果落 radar_measure，并发信号让界面显示三维视图

本机演练（simulation）：不连 SMB，不走 ITL，启动时直接用真实示例车板点云
（config.REAL_PCD_SOURCE）跑一次同样的算法，用户不需要也不能手动选 PCD。
流程里 simulator 生成的 PCD 只是素材，不会重复触发算法。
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
                    RADAR_SYNC_ENABLED, MONITOR_IMAGE_DIRS, MONITOR_PCD_DIRS,
                    REAL_PCD_SOURCE, RUNTIME_MODE, SIM_DATA_ROOT)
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
        # 与原程序一致：ITL→PCD 后台转换常驻，不受算法自动运行开关影响。
        try:
            from radar.itl_conversion_service import ItlConversionWatcher
            self._itl_watcher = ItlConversionWatcher.from_config(log=self._log)
            # 目录统一放到项目外的模拟数据目录，别往仓库里堆文件。
            self._itl_watcher.source_dir = RADAR_ITL_DIR
            self._itl_watcher.output_dir = RADAR_PCD_DIR
            self._itl_watcher.state_path = SIM_DATA_ROOT / "itl_conversion_state.json"
            self._itl_watcher.start()
            self.monitorLog.emit("[雷达] ITL→PCD 自动转换已启动（同原程序）")
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] ITL→PCD 自动转换启动失败：{exc}")
        if RUNTIME_MODE == "simulation" and REAL_PCD_SOURCE.is_file():
            # 本机演练不需要用户选 PCD：启动时直接用真实示例车板点云跑一次算法，
            # 结果照常落库并推给三维视图，跟现场"ITL→PCD→识别"的终点一致。
            self.monitorLog.emit(f"[雷达] 演练模式：自动用示例点云 {REAL_PCD_SOURCE.name} 计算")
            self._pool.submit(self._safe_algorithm, Path(REAL_PCD_SOURCE))
        if RADAR_SYNC_ENABLED:
            self._start_sync_script()
        self._start_camera_sync()
        self.timer.start()
        mode = "现场：已启动 SMB 共享拉取" if RADAR_SYNC_ENABLED else "本机演练：仅扫描本地目录"
        self.monitorLog.emit(f"[文件夹监控] {mode}；PCD/图像到达会自动跳到对应 tab")

    def stop(self) -> None:
        self.timer.stop()
        if self._itl_watcher is not None:
            self._itl_watcher.stop()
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
            self._poll_pcd()
            self._poll_images()
        except Exception as exc:  # 监控不能把主界面带崩
            self.monitorLog.emit(f"[文件夹监控] 扫描异常：{type(exc).__name__}: {exc}")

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
                elif RUNTIME_MODE != "simulation":
                    self.radarPcdReady.emit(key, {})
                # 演练模式：流程生成的 PCD 只是素材，示例点云计算结果已在启动时推送，
                # 不再让这些 PCD 覆盖三维视图，避免用户误以为要手动选文件。
                break

    def _safe_algorithm(self, file: Path) -> None:
        try:
            if self._service is None:
                # 用最新算法包（lidar_point_cloud_module），与 test 最终版一致
                from services.point_cloud_processing_service import PointCloudProcessingService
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
        # 海康引导坐标 = 雷达角点本身（老项目 build_capture_plan 用 world_points 作为
        # 角点附近的拍照搜索目标），不能写死空数组，否则表格“海康引导坐标”永远空白。
        corners = result.get("corner_points_xyz_mm") or []
        try:
            row = {
                "run_id": run_id,
                "point_cloud_path": str(pcd.resolve()),
                "corners_json": dumps(corners),
                "rough_corners_json": dumps(corners),
                "hik_guide_json": dumps(corners),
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
