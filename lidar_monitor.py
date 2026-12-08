# -*- coding: utf-8 -*-
"""Default automatic IPC-file intake plus manual processing, using one model.

Stable ITL -> atomic local PCD -> stable intake -> model -> immediate record.
Automatic work preempts disposable demos at pipeline checkpoints. Demo clouds
stay in RAM; only automatic measurements are persisted and bound to workflows.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
from pathlib import Path
from typing import Any

from PySide6.QtCore import QObject, QTimer, Signal

from config import (CAMERA_HIK_SHARE, CAMERA_MECH_SHARE,
                    CAMERA_SHARE_PASSWORD, CAMERA_SHARE_USER, CAMERA_SYNC_INTERVAL_S,
                    RADAR_AUTO_ALGORITHM, RADAR_ITL_DIR, RADAR_PCD_DIR,
                    RADAR_SYNC_ENABLED, MONITOR_IMAGE_DIRS, MONITOR_PCD_DIRS,
                    DATA_ROOT)
from storage import Database, dumps, now_text
from lidar.file_intake import StablePcdIntake
from lidar.records import LidarRecordStore, source_identity
from services.lidar_priority_queue import PriorityExecutor
from services.lidar_runtime import DemoPreempted

LIDAR_CONFIG = Path(__file__).resolve().parent / "lidar_config" / "lidar_pipeline.json"
LIDAR_SCRIPT = Path(__file__).resolve().parent / "scripts" / "lidar_sync.ps1"
SCRIPTS_DIR = Path(__file__).resolve().parent / "scripts"
# 相机同步脚本：现场实测可连通，替代原来只扫一层的 folder_sync.ps1
CAMERA_SYNC_SCRIPTS = {
    "hik": SCRIPTS_DIR / "camera_sync_hik.py",
    "mech": SCRIPTS_DIR / "camera_sync_mech.py",
}
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".hibag"}


class LidarMonitor(QObject):
    """扫描本地目录，发现新数据发信号；现场模式额外拉 SMB 共享目录。"""

    radarPcdReady = Signal(str, dict)      # pcd 路径, 算法结果（可能为空）
    manualPcdReady = Signal(str, dict)
    jobQueued = Signal(str, dict)
    algorithmProgress = Signal(str, int, str)
    processingProgress = Signal(str, str, int, str)  # source mode, path, percent, message
    cameraImageReady = Signal(str, str)    # 图片路径, 'hik' / 'mech'
    monitorLog = Signal(str)

    def __init__(self, db: Database, parent=None):
        super().__init__(parent)
        self.db = db
        self._seen_images: set[str] = set()
        self._pool = PriorityExecutor(thread_name_prefix="lidar-alg")
        self._sync_process = None
        self._camera_sync_processes: list = []
        self.records = LidarRecordStore(db)
        self.workflow_id_provider = None
        self._intake = StablePcdIntake(state_path=DATA_ROOT/'lidar_processing_state.json')
        self._stopping = threading.Event()
        self._futures = {}
        self._jobs_lock = threading.RLock()
        self._itl_watcher = None
        self.timer = QTimer(self)
        self.timer.setInterval(700)
        self.timer.timeout.connect(self.poll)
        for folder in (RADAR_ITL_DIR, RADAR_PCD_DIR):
            folder.mkdir(parents=True, exist_ok=True)

    # ------------------------------------------------------------------ 生命周期
    def start(self) -> None:
        # 启动时只考虑最新既有点云；其余历史文件留给手动选择。
        self._intake.prime(self._existing(MONITOR_PCD_DIRS, {".pcd"}))
        self._seen_images = self._existing(MONITOR_IMAGE_DIRS, IMAGE_SUFFIXES)
        # 与原程序一致：ITL→PCD 后台转换常驻，不受算法自动运行开关影响。
        try:
            from lidar.itl_conversion_service import ItlConversionWatcher
            self._itl_watcher = ItlConversionWatcher.from_config(log=self._log)
            # 目录统一放到项目外的模拟数据目录，别往仓库里堆文件。
            self._itl_watcher.source_dir = RADAR_ITL_DIR
            self._itl_watcher.output_dir = RADAR_PCD_DIR
            self._itl_watcher.state_path = DATA_ROOT / "itl_conversion_state.json"
            self._itl_watcher.start()
            self.monitorLog.emit("[雷达] ITL→PCD 自动转换已启动（同原程序）")
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] ITL→PCD 自动转换启动失败：{exc}")
        if RADAR_SYNC_ENABLED:
            self._start_sync_script()
        self._start_camera_sync()
        self.timer.start()
        mode = "自动：共享目录拉取及本地监听" if RADAR_SYNC_ENABLED else "本地监听：共享拉取已关闭"
        self.monitorLog.emit(f"[文件夹监控] {mode}；新数据后台接收、处理并更新对应页面")
        self.monitorLog.emit(f"[雷达] ITL 保存：{RADAR_ITL_DIR}；PCD 保存：{RADAR_PCD_DIR}")

    def stop(self) -> None:
        self._stopping.set()
        self.timer.stop()
        if self._itl_watcher is not None:
            self._itl_watcher.stop()
        with self._jobs_lock:
            pending = list(self._futures.items())
            for _, job in pending:
                if job.get('_cancel_event') is not None:job['_cancel_event'].set()
        for future, job in pending:
            if future.cancel():
                if job['source_mode']=='automatic':
                    self.records.fail(job, '软件关闭，任务尚未开始，可重新处理')
                    self._intake.finished(job['pcd_path'],success=False)
        self._pool.shutdown(wait=False,cancel_futures=True)
        processes = ([self._sync_process] if self._sync_process else []) + self._camera_sync_processes
        for proc in processes:
            if proc and proc.poll() is None:
                proc.terminate()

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
        paths=self._existing(MONITOR_PCD_DIRS,{'.pcd'})
        ready=self._intake.ready(paths)
        if RADAR_AUTO_ALGORITHM and not self._stopping.is_set():
            for file in ready:
                self._intake.started(file)
                try:self._submit(file,source_mode='automatic')
                except Exception:
                    self._intake.finished(file,success=False)
                    raise

    def submit_manual(self, path):
        """Disposable demonstration: no record and no retained result files."""
        return self._submit(Path(path),source_mode='manual')

    def _submit(self, file, *, source_mode):
        if self._stopping.is_set():raise RuntimeError('软件正在关闭')
        if source_mode not in ('automatic','manual'):raise ValueError('未知点云来源')
        automatic=source_mode=='automatic'
        run_id=(self.workflow_id_provider() if automatic and callable(self.workflow_id_provider) else None)
        job=(self.records.begin(file,source_mode=source_mode,run_id=run_id) if automatic else
             dict(source_identity(file),source_mode='manual',measure_id=None,run_id=None,
                  _cancel_event=threading.Event()))
        with self._jobs_lock:
            if automatic:
                for other in self._futures.values():
                    if other.get('_cancel_event') is not None:other['_cancel_event'].set()
            public_job={k:v for k,v in job.items() if not k.startswith('_')}
            self.jobQueued.emit(str(file),public_job)
            try:
                future=self._pool.submit(self._safe_algorithm,Path(file),job,priority=0 if automatic else 10)
            except Exception as exc:
                if automatic:self.records.fail(job,f'任务提交失败：{exc}')
                raise
            self._futures[future]=job
            def forget(done):
                with self._jobs_lock:self._futures.pop(done,None)
            future.add_done_callback(forget)
        return public_job

    def _safe_algorithm(self, file: Path, job: dict) -> None:
        consumed=False
        automatic=job['source_mode']=='automatic'
        signal=self.radarPcdReady if automatic else self.manualPcdReady
        try:
            from services.lidar_runtime import get_lidar_runtime
            def progress(value,message):
                if not automatic and (self._stopping.is_set() or job['_cancel_event'].is_set()):
                    raise DemoPreempted('自动新数据优先，手动演示已停止，可重新选择文件演示')
                if not self._stopping.is_set():
                    self.processingProgress.emit(job['source_mode'],str(file),value,message)
                    self.algorithmProgress.emit(str(file),value,message)
            progress(0,'等待模型处理…')
            runtime=get_lidar_runtime()
            if automatic:
                self.records.running(job)
                result=runtime.process_file(file,progress=progress,result_tag=f'automatic_{file.stem}')
            else:result=runtime.process_demo_file(file,progress=progress)
            result.update(lidar_measure_id=job['measure_id'],workflow_run_id=job['run_id'],
                          input_source=job['source_mode'],scan_time=job['scan_time'],measured_at=now_text(),
                          processing_status='completed' if result.get('success') else 'partial' if result.get('boards') else 'failed')
            if automatic:
                self.records.complete(job,result);consumed=True
                result['persisted']=True
            else:result['persisted']=False
            if not self._stopping.is_set():
                self.monitorLog.emit(f"[雷达] {'已保存记录 '+str(job['measure_id']) if automatic else '手动演示完成（未保存）'}：{file.name}，{len(result.get('corner_points_xyz_mm') or [])} 角点")
                signal.emit(str(file.resolve()),result)
        except DemoPreempted as exc:
            if not self._stopping.is_set():
                self.monitorLog.emit(f'[演示] {file.name}：{exc}')
                signal.emit(str(file.resolve()),dict(success=False,cancelled=True,processing_status='preempted',
                    pcd_path=str(file.resolve()),input_source='manual',persisted=False,message=str(exc)))
        except Exception as exc:
            message=f'{type(exc).__name__}: {exc}'
            if automatic:
                try:self.records.fail(job,message)
                except Exception as store_error:message+=f'；失败记录保存异常：{store_error}'
            if not self._stopping.is_set():
                self.monitorLog.emit(f"[雷达] 处理失败：{file.name}：{message}")
                signal.emit(str(file.resolve()),dict(success=False,error=message,message=message,
                    pcd_path=str(file.resolve()),input_source=job['source_mode'],
                    lidar_measure_id=job['measure_id'],workflow_run_id=job['run_id'],persisted=False))
        finally:
            if automatic:self._intake.finished(file,success=consumed)

    def _poll_images(self) -> None:
        kinds = ("hik", "mech", "hik", "mech")
        for folder, kind in zip(MONITOR_IMAGE_DIRS, kinds):
            path = Path(folder)
            if not path.is_dir():
                continue
            for file in sorted(path.iterdir()):
                if not file.is_file() or file.suffix.lower() not in IMAGE_SUFFIXES:
                    continue
                if kind!='hik' and file.suffix.lower()=='.hibag':continue
                key = str(file.resolve())
                if key in self._seen_images:
                    continue
                self._seen_images.add(key)
                self.monitorLog.emit(f"[相机] 收到{ '海康' if kind=='hik' else '梅卡' }图像：{file.name}")
                self.cameraImageReady.emit(key, kind)

    # ------------------------------------------------------------------ SMB
    def _start_camera_sync(self) -> None:
        """现场：两台相机照片也从工控机共享目录拉到本机；没配地址就只扫本地。

        像雷达共享拉取一样，各自起一个独立 Python 进程长期跑，子进程输出
        实时转发到界面日志（现场能看见扫到/拷到哪个文件）。脚本默认路径是
        现场实测过的；config 里配了 JUSHEN_HIK_SHARE / JUSHEN_MECH_SHARE 则覆盖。
        """
        tasks = [
            ("hik", CAMERA_HIK_SHARE, MONITOR_IMAGE_DIRS[0]),
            ("mech", CAMERA_MECH_SHARE, MONITOR_IMAGE_DIRS[1]),
        ]
        env = os.environ.copy()
        env["PYTHONIOENCODING"] = "utf-8"          # 子进程中文日志不乱码
        if CAMERA_SHARE_PASSWORD:
            env.setdefault("HIK_SMB_PASSWORD", CAMERA_SHARE_PASSWORD)
            env.setdefault("MECH_SMB_PASSWORD", CAMERA_SHARE_PASSWORD)
        for kind, share_override, destination in tasks:
            script = CAMERA_SYNC_SCRIPTS[kind]
            if not script.is_file():
                self.monitorLog.emit(f"[相机] 同步脚本缺失：{script}")
                continue
            command = [sys.executable, "-u", str(script),
                       "--dest", str(destination),
                       "--interval", str(max(0.5, CAMERA_SYNC_INTERVAL_S))]
            if share_override:                     # config 里显式配了就覆盖脚本默认
                command += ["--source", share_override]
            if CAMERA_SHARE_USER:
                command += ["--user", CAMERA_SHARE_USER]
            label = "海康" if kind == "hik" else "梅卡"
            try:
                proc = subprocess.Popen(
                    command, cwd=str(script.parent.parent), env=env,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, encoding="utf-8", errors="replace", bufsize=1,
                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                )
                self._camera_sync_processes.append(proc)

                def read_log(process=proc, name=label):
                    try:
                        for line in process.stdout:
                            if self._stopping.is_set():
                                break
                            self.monitorLog.emit(f"[{name}共享] {line.rstrip()}")
                    except Exception:
                        pass
                    finally:
                        try:
                            process.stdout.close()
                        except Exception:
                            pass

                threading.Thread(target=read_log, name=f"camera-sync-{kind}", daemon=True).start()
                self.monitorLog.emit(
                    f"[相机] {label}共享拉取已启动：{share_override or '脚本默认现场路径'} → {destination}")
            except Exception as exc:
                self.monitorLog.emit(f"[相机] {label}共享拉取启动失败：{exc}")

    def _start_sync_script(self) -> None:
        try:
            cfg = json.loads(LIDAR_CONFIG.read_text(encoding="utf-8"))
            if not cfg.get('enabled',True):
                self.monitorLog.emit('[雷达] 配置已关闭共享拉取；本地监听及手动处理仍可用')
                return
            command = [
                "powershell.exe", "-NoProfile", "-WindowStyle", "Hidden", "-ExecutionPolicy", "Bypass",
                "-File", str(LIDAR_SCRIPT), "-SourcePath", str(cfg["source_share"]),
                "-DestinationPath", str(RADAR_ITL_DIR),
                "-IntervalSeconds", str(max(1, int(cfg.get("poll_seconds", 10)))),
                "-StableSeconds", str(max(0, int(cfg.get("stable_seconds", 3)))),
            ]
            command += ['-SyncExisting'] if cfg.get('sync_existing',False) else ['-LatestOnlyOnStart']
            self._sync_process = subprocess.Popen(
                command, cwd=str(LIDAR_SCRIPT.parent.parent),
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding='utf-8', errors='replace',
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            process=self._sync_process
            def read_log():
                try:
                    for line in process.stdout:
                        if self._stopping.is_set():break
                        self.monitorLog.emit('[共享接收] '+line.rstrip())
                finally:process.stdout.close()
            threading.Thread(target=read_log,name='lidar-sync-output',daemon=True).start()
            self.monitorLog.emit(f"[雷达] 共享目录拉取已启动：{cfg['source_share']}")
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] 共享目录拉取启动失败：{exc}")

    # ------------------------------------------------------------------ 落库
    def _log(self, message: str) -> None:
        self.monitorLog.emit(message)
