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
from collections import deque
from pathlib import Path
from typing import Any

from PySide6.QtCore import QObject, QTimer, Signal

from config import (CAMERA_HIK_SHARE, CAMERA_HIK_USER, CAMERA_HIK_PASSWORD,
                    CAMERA_MECH_SHARE, CAMERA_MECH_USER, CAMERA_MECH_PASSWORD,
                    CAMERA_SYNC_INTERVAL_S,
                    RADAR_AUTO_ALGORITHM, RADAR_ITL_DIR, RADAR_PCD_DIR,
                    RADAR_SYNC_ENABLED, MONITOR_IMAGE_DIRS, MONITOR_PCD_DIRS,
                    DATA_ROOT, LEGACY_DATA_ROOT)
from storage import Database, dumps, now_text
from lidar.file_intake import StablePcdIntake
from lidar.records import LidarRecordStore, source_identity
from services.lidar_priority_queue import PriorityExecutor
from services.lidar_runtime import DemoPreempted
from services.radar_archive import RadarArchive

LIDAR_CONFIG = Path(__file__).resolve().parent / "lidar_config" / "lidar_pipeline.json"
LIDAR_SCRIPT = Path(__file__).resolve().parent / "scripts" / "lidar_sync.ps1"
SCRIPTS_DIR = Path(__file__).resolve().parent / "scripts"
# 相机同步脚本：现场实测可连通，替代原来只扫一层的 folder_sync.ps1
CAMERA_SYNC_SCRIPTS = {
    "hik": SCRIPTS_DIR / "camera_sync_hik.py",
    "mech": SCRIPTS_DIR / "camera_sync_mech.py",
}
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".hibag"}


def _iter_camera_images(folder, kind):
    """海康同步保留 YYYYMMDD/类别 相对路径，只把 intensity 里的图当角点图。

    Depth 也是 png，直接 rglob 会把深度预览当角点图预识别，反而错配。
    梅卡仍按原来的单层目录扫。
    """
    path = Path(folder)
    if not path.is_dir():
        return
    if kind == "hik":
        for file in path.rglob("*"):
            if not file.is_file() or file.suffix.lower() not in IMAGE_SUFFIXES:
                continue
            folders = {part.casefold() for part in file.relative_to(path).parts[:-1]}
            if "intensity" not in folders:
                continue
            yield file
    else:
        for file in path.iterdir():
            if file.is_file() and file.suffix.lower() in IMAGE_SUFFIXES:
                yield file


class LidarMonitor(QObject):
    """扫描本地目录，发现新数据发信号；现场模式额外拉 SMB 共享目录。"""

    radarPcdReady = Signal(str, dict)      # pcd 路径, 算法结果（可能为空）
    manualPcdReady = Signal(str, dict)
    jobQueued = Signal(str, dict)
    algorithmProgress = Signal(str, int, str)
    processingProgress = Signal(str, str, int, str)  # source mode, path, percent, message
    cameraImageReady = Signal(str, str)    # 图片路径, 'hik' / 'mech'
    monitorLog = Signal(str)

    # PLC 雷达信号到达：sample_key, received_at(文本)。接收线程只发信号，不碰界面。
    radarPlcSignal = Signal(str, str)
    radarFetched = Signal(str, str)    # PLC 事件、工控机本轮选中的源文件
    radarPrepared = Signal(str, object)  # 车目录中的 PCD、已固定的原始 PLC 事件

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
        # PLC 信号驱动：待处理信号队列 + 当前正在拉/算的信号（一次一辆车）
        self._radar_signal_queue: deque[tuple[str, str]] = deque()
        self._radar_active_key: str | None = None
        self._radar_fetch_process = None
        # 现场信号模式：只有信号触发拉到文件后才允许自动算法提交，
        # 避免把本地残留/别处来的 PCD 错绑到当前信号。
        self.radar_signal_mode = False
        self.mech_signal_mode = False
        self.hik_signal_mode = False
        self._radar_expect_pcd = False
        self._radar_files = {}  # 确认的 PCD 路径 -> (触发记录, 接收时间, 专属车次)
        self._radar_fetch_ambiguous = False
        self._field_suspended = False
        self._located_source = None
        self.radarPlcSignal.connect(self._queue_radar_signal)
        self.radarFetched.connect(self._on_radar_fetched)
        self.radarPrepared.connect(self._on_radar_prepared)
        self._radar_archive = RadarArchive(db, DATA_ROOT, LEGACY_DATA_ROOT,
                                           self.radarPrepared.emit, self.monitorLog.emit)
        self._archive_worker = None
        self.timer = QTimer(self)
        self.timer.setInterval(700)
        self.timer.timeout.connect(self.poll)
        for folder in (RADAR_ITL_DIR, RADAR_PCD_DIR):
            folder.mkdir(parents=True, exist_ok=True)

    # ------------------------------------------------------------------ 生命周期
    def start(self) -> None:
        if self.radar_signal_mode:
            from services.vehicle_archive import ArchiveWorker
            self._archive_worker = ArchiveWorker(self.db, log=self.monitorLog.emit,
                                                 prime_mech=not self.mech_signal_mode)
            self._archive_worker.start()
            self._radar_archive.start()
        # 启动时只考虑最新既有点云；其余历史文件留给手动选择。
        if not self.radar_signal_mode:
            self._intake.prime(self._existing(MONITOR_PCD_DIRS, {".pcd"}))
        if not self.hik_signal_mode or not self.mech_signal_mode:
            self._seen_images = (
                self._existing([MONITOR_IMAGE_DIRS[0]], IMAGE_SUFFIXES, camera_kind="hik")
                | self._existing([MONITOR_IMAGE_DIRS[1]], IMAGE_SUFFIXES, camera_kind="mech")
            )
        # File-only mode retains the standalone converter. Field jobs convert in their own archive.
        try:
            from lidar.itl_conversion_service import ItlConversionWatcher
            if not self.radar_signal_mode:
                self._itl_watcher = ItlConversionWatcher.from_config(log=self._log,
                    source_dir=RADAR_ITL_DIR, output_dir=RADAR_PCD_DIR,
                    state_path=DATA_ROOT / "itl_conversion_state.json")
                self._itl_watcher.start()
                self.monitorLog.emit("[雷达] 本地 ITL→PCD 自动转换已启动")
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] ITL→PCD 自动转换启动失败：{exc}")
        # 共享目录拉取改为 PLC 信号触发：收到雷达上升沿才拉一次最新 ITL，
        # 不再常驻轮询（原 _start_sync_script 停用）。
        self._start_camera_sync()
        self.timer.start()
        self.monitorLog.emit("[文件夹监控] 雷达及相机等待 PLC 分组信号" if self.radar_signal_mode
                             else "[文件夹监控] 相机同步与本地监听已启动")
        self.monitorLog.emit(f"[雷达] 现场归档目录：{DATA_ROOT}（按车保存）" if self.radar_signal_mode
                             else f"[雷达] ITL 保存：{RADAR_ITL_DIR}；PCD 保存：{RADAR_PCD_DIR}")

    def suspend_field(self):
        self._field_suspended = True
        if self._archive_worker:
            self._archive_worker.pause()
        self._radar_archive.pause()
        self.timer.stop()
        process = self._radar_fetch_process
        key = self._radar_active_key
        if key and self._located_source and self._located_source[0] is process and not self._radar_fetch_ambiguous:
            self._on_radar_fetched(key, self._located_source[1])
        elif key:
            self.monitorLog.emit(f'[雷达] 停止时事件 {key} 的源文件尚未确认，原 PLC 记录保留待核对')
        self._radar_signal_queue.clear()
        self._located_source = None
        self._radar_fetch_process = self._radar_active_key = None
        self._radar_fetch_ambiguous = False
        if process and process.poll() is None:
            process.terminate()

    def resume_field(self):
        if self._archive_worker:
            self._archive_worker.resume()
        self._radar_archive.resume()
        self._field_suspended = False
        self.timer.start()

    def stop(self) -> None:
        self._stopping.set()
        self._radar_archive.stop()
        if self._archive_worker:
            self._archive_worker.stop()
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
        processes = ([self._radar_fetch_process] if self._radar_fetch_process else []) + self._camera_sync_processes
        for proc in processes:
            if proc and proc.poll() is None:
                proc.terminate()

    # ------------------------------------------------------------------ 扫描
    @staticmethod
    def _existing(dirs, suffixes: set[str], *, camera_kind: str | None = None) -> set[str]:
        found: set[str] = set()
        for folder in dirs:
            path = Path(folder)
            if not path.is_dir():
                continue
            if camera_kind is not None:
                for file in _iter_camera_images(path, camera_kind):
                    found.add(str(file.resolve()))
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
        paths = list(self._radar_files) if self.radar_signal_mode else self._existing(MONITOR_PCD_DIRS,{'.pcd'})
        ready=self._intake.ready(paths)
        auto_allowed = RADAR_AUTO_ALGORITHM and not self._stopping.is_set()
        if auto_allowed:
            for file in ready:
                self._intake.started(file)
                try:
                    self._submit(file,source_mode='automatic')
                    self._radar_files.pop(file.resolve(), None)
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
        plc = self._radar_files.get(Path(file).resolve()) if automatic and self.radar_signal_mode else None
        if plc:
            run_id = plc[2]
        else:
            run_id=(self.workflow_id_provider() if automatic and callable(self.workflow_id_provider) else None)
        job=(self.records.begin(file,source_mode=source_mode,run_id=run_id,resume=bool(plc)) if automatic else
             dict(source_identity(file),source_mode='manual',measure_id=None,run_id=None,
                  _cancel_event=threading.Event()))
        with self._jobs_lock:
            if plc:
                job['_plc_event'] = plc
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
                options = {}
                result_tag = f'automatic_{file.stem}'
                if job.get('_plc_event'):
                    options['result_root'] = file.parent.parent / 'results'
                    result_tag = f"m{job['measure_id']}"
                result=runtime.process_file(file,progress=progress,result_tag=result_tag, **options)
            else:result=runtime.process_demo_file(file,progress=progress)
            result.update(lidar_measure_id=job['measure_id'],workflow_run_id=job['run_id'],
                          input_source=job['source_mode'],scan_time=job['scan_time'],measured_at=now_text(),
                          processing_status='completed' if result.get('success') else 'partial' if result.get('boards') else 'failed')
            if automatic:
                self.records.complete(job,result)
                consumed = not job.get('_plc_event')
                result['persisted']=True
            else:result['persisted']=False
            if job.get('_plc_event'):
                consumed = self._bind_radar_result(job['_plc_event'], result)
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
        for folder, kind in ((MONITOR_IMAGE_DIRS[0], "hik"), (MONITOR_IMAGE_DIRS[1], "mech")):
            if (kind == "hik" and self.hik_signal_mode) or (kind == "mech" and self.mech_signal_mode):
                continue
            for file in sorted(_iter_camera_images(folder, kind)):
                if kind != "hik" and file.suffix.lower() == ".hibag":
                    continue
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
        tasks = []
        # 现场两台相机都改由 PLC 信号触发单次拉取：常驻轮询会提前把文件搬过来，
        # 破坏"信号齐了才拉最新一组"的一一对应关系，所以现场模式都不启动。
        if not self.hik_signal_mode:
            tasks.append(("hik", CAMERA_HIK_SHARE, MONITOR_IMAGE_DIRS[0]))
        else:
            self.monitorLog.emit('[海康] 常驻照片轮询已关闭，等待整车角点信号触发拉取')
        if not self.mech_signal_mode:
            tasks.append(("mech", CAMERA_MECH_SHARE, MONITOR_IMAGE_DIRS[1]))
        else:
            self.monitorLog.emit('[梅卡] 正在清点彩色图；按 PLC 叉取事件认领，后台分批复制')
        base_env = os.environ.copy()
        base_env["PYTHONIOENCODING"] = "utf-8"     # 子进程中文日志不乱码
        for kind, share_override, destination in tasks:
            script = CAMERA_SYNC_SCRIPTS[kind]
            if not script.is_file():
                self.monitorLog.emit(f"[相机] 同步脚本缺失：{script}")
                continue
            # 每台工控机只传自己那套账号；绝不让海康凭据进梅卡进程，反之亦然。
            env = base_env.copy()
            if kind == "hik":
                user = CAMERA_HIK_USER
                env["HIK_SMB_PASSWORD"] = CAMERA_HIK_PASSWORD
                env.pop("MECH_SMB_PASSWORD", None)
            else:
                user = CAMERA_MECH_USER
                env["MECH_SMB_PASSWORD"] = CAMERA_MECH_PASSWORD
                env.pop("HIK_SMB_PASSWORD", None)
            command = [sys.executable, "-u", str(script),
                       "--dest", str(destination),
                       "--interval", str(max(0.5, CAMERA_SYNC_INTERVAL_S))]
            if share_override:                     # config 里显式配了就覆盖脚本默认
                command += ["--source", share_override]
            if user:
                command += ["--user", user]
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

    def on_plc_radar_signal(self, sample_key: str, received_at) -> None:
        """DB200 雷达上升沿写库成功后由界面线程调用：登记信号并排队处理。"""
        from services.radar_db200_link import _fmt, _dt
        at = _fmt(_dt(received_at)) if _dt(received_at) else str(received_at)
        self.radarPlcSignal.emit(str(sample_key), at)

    def _queue_radar_signal(self, sample_key: str, received_at: str) -> None:
        """信号入队（界面线程）；一次只处理一辆车，其余排队。"""
        if self._field_suspended or self._stopping.is_set():
            return
        if any(key == sample_key for key, _ in self._radar_signal_queue):
            return
        if self._radar_active_key == sample_key:
            return
        if any(event[0] == sample_key for event in self._radar_files.values()):
            return
        with self._jobs_lock:
            if any(job.get('_plc_event', (None,))[0] == sample_key for job in self._futures.values()):
                return
        if self._radar_fetch_process is not None:
            self._radar_fetch_ambiguous = True
            self.monitorLog.emit('[雷达] 两辆车的扫描信号在文件返回前重叠，现场数据已存，点云待匹配')
            return
        self._radar_signal_queue.append((sample_key, received_at))
        self.monitorLog.emit(
            f"[雷达] PLC 信号 {sample_key[:8]} 已登记，等待拉取最新 ITL（队列 {len(self._radar_signal_queue)}）")
        self._pump_radar_signals()

    def _pump_radar_signals(self) -> None:
        """空闲时取一个信号，触发一次最新 ITL 拉取。"""
        if self._field_suspended or self._stopping.is_set() or self._radar_active_key is not None or not self._radar_signal_queue:
            return
        if RADAR_AUTO_ALGORITHM is False:
            self.monitorLog.emit('[雷达] 自动算法已关闭，信号仅登记不拉取')
            return
        key, received = self._radar_signal_queue.popleft()
        self._radar_active_key = key
        try:
            cfg = json.loads(LIDAR_CONFIG.read_text(encoding="utf-8"))
            if not cfg.get('enabled', True):
                raise RuntimeError('lidar_pipeline.json 已关闭共享拉取')
            command = [
                "powershell.exe", "-NoProfile", "-WindowStyle", "Hidden", "-ExecutionPolicy", "Bypass",
                "-File", str(LIDAR_SCRIPT), "-SourcePath", str(cfg["source_share"]),
                "-DestinationPath", str(RADAR_ITL_DIR),
                "-MaxScans", "1", "-LatestOne", "-LocateOnly",
            ]
            process = subprocess.Popen(
                command, cwd=str(LIDAR_SCRIPT.parent.parent),
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding='utf-8', errors='replace',
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            self._radar_fetch_process = process
            self._located_source = None
            def read_log():
                pulled = ''
                try:
                    for line in process.stdout:
                        if self._stopping.is_set():
                            break
                        text = line.rstrip()
                        if text.startswith('PLC_SOURCE_READY:'):
                            pulled = text.removeprefix('PLC_SOURCE_READY:')
                            self._located_source = (process, pulled)
                        self.monitorLog.emit('[雷达共享] ' + text)
                except Exception as exc:
                    self.monitorLog.emit(f'[雷达共享] 日志读取异常：{exc}')
                finally:
                    try:
                        process.stdout.close()
                    except Exception:
                        pass
                    if self._radar_fetch_process is process:
                        self.radarFetched.emit(key, pulled)
            threading.Thread(target=read_log, name='radar-signal-pull', daemon=True).start()
            self.monitorLog.emit(
                f"[雷达] 信号 {key[:8]} → 工控机拉取最新 ITL（received {received}）")
        except Exception as exc:
            self.monitorLog.emit(f"[雷达] 信号 {key[:8]} 拉取启动失败：{exc}")
            self._radar_active_key = None
            self._pump_radar_signals()

    def _on_radar_fetched(self, sample_key: str, pulled: str) -> None:
        """在雷达点云异步转换和计算前固定该文件的车辆归属。"""
        if self._radar_active_key != sample_key:
            return
        try:
            if self._radar_fetch_ambiguous:
                return
            if not pulled:
                self.monitorLog.emit(f'[雷达] 触发记录 {sample_key} 尚无新 ITL/PCD')
                return
            rows = self.db.fetch('plc_db200_radar_send', where='sample_key=%s', params=(sample_key,), limit=1)
            if not rows or not rows[0].get('vehicle_cycle_id'):
                raise ValueError('雷达记录缺少已确认的现场车辆')
            share = json.loads(LIDAR_CONFIG.read_text(encoding='utf-8'))['source_share']
            self._radar_archive.register(sample_key, rows[0], pulled, share)
            self.monitorLog.emit(f'[雷达] 流水号 {rows[0]["vehicle_serial"]} 已锁定源文件 {Path(pulled).name}')
        except Exception as exc:
            self.monitorLog.emit(f'[雷达] 文件与车辆关联失败：{exc}')
        finally:
            self._located_source = None
            self._radar_active_key = None
            self._radar_fetch_process = None
            self._radar_fetch_ambiguous = False
            self._pump_radar_signals()

    def _on_radar_prepared(self, path, event):
        if not self._stopping.is_set():
            # A crash between saving a measurement and binding it only requires
            # the missing link, even when the point intake marked this file done.
            rows = self.db.fetch('radar_measure',
                where="run_id=%s AND point_cloud_path=%s AND processing_status IN ('completed','partial')",
                params=(event[2], str(path)), order='measure_id DESC', limit=1)
            if rows:
                row = rows[0]
                if self._bind_radar_result(event, dict(workflow_run_id=event[2],
                        lidar_measure_id=row['measure_id'], scan_time=row.get('scan_time'))):
                    return
            self._radar_files[Path(path).resolve()] = event

    def _bind_radar_result(self, event, result: dict) -> bool:
        key, received, run_id = event
        if run_id != result.get('workflow_run_id') or not result.get('lidar_measure_id'):
            return False
        from services.radar_db200_link import bind
        stats = bind(
            self.db, sample_key=key, received_at=received,
            measure_id=result['lidar_measure_id'], run_id=run_id,
            scan_time=result.get('scan_time'))
        if stats.get('inserted'):
            self.monitorLog.emit(f"[雷达] 信号 {key[:8]} 与测量 {result['lidar_measure_id']} 已绑定")
        elif stats.get('error'):
            self.monitorLog.emit(f"[雷达] 对应关系写入失败：{stats['error']}")
        # 同一信号：把本机角点与 DB200 现场角点逐条写入对比表（平板4条/高低板8条）
        try:
            from services.radar_db200_compare import bind as bind_compare
            cmp_stats = bind_compare(self.db, sample_key=key)
            if cmp_stats.get('inserted'):
                self.monitorLog.emit(f"[雷达] 角点对比已写入 {cmp_stats['inserted']} 条")
            elif cmp_stats.get('error'):
                self.monitorLog.emit(f"[雷达] 角点对比未写入：{cmp_stats['error']}")
        except Exception as exc:
            self.monitorLog.emit(f'[雷达] 角点对比异常：{type(exc).__name__}: {exc}')
        return bool(stats.get('inserted') or (stats.get('skipped') and not stats.get('error')))

    # ------------------------------------------------------------------ 落库
    def _log(self, message: str) -> None:
        self.monitorLog.emit(message)
