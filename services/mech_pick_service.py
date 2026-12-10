"""Field Mech picks. Inventory, RGB transfers and calculation inputs advance independently."""
import json
import os
from pathlib import Path
from queue import Empty, Queue
import subprocess
import sys
from threading import Event, Thread
from time import monotonic
from datetime import datetime

from services import mech_db200_compare
from services.mech_capture_store import MechCaptureStore, saved_prediction
from services.mech_pick_queue import MechPickQueue
from services.mech_pick_transfer import (archive_manual_preview, archive_state, mech_input_bundle,
                                        pick_stage, queue_mech_review)
from services.mech_source_index import scan_mech_index
from services.vehicle_archive import archive_camera_capture


class PickConflict(ValueError):
    """A recorded identity conflicts with the original claim and needs a person to review it."""


def _transfer(source, stage, job, phase, cancelled):
    command = [sys.executable, '-u', '-m', 'services.mech_pick_transfer',
               '--source', str(source), '--stage', str(stage), '--primary', job['rgb'],
               '--stamp', job['stamp'], '--phase', phase]
    process = subprocess.Popen(command, cwd=Path(__file__).resolve().parents[1],
        env=dict(os.environ, PYTHONIOENCODING='utf-8'), stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8',
        errors='replace', creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    lines = Queue()

    def drain():
        try:
            with process.stdout as stream:
                for line in stream:
                    lines.put(line.rstrip())
        finally:
            lines.put(None)

    reader = Thread(target=drain, name='mech-copy-output', daemon=True)
    reader.start()
    last_progress = monotonic()
    result = None
    detail = ''
    try:
        while not cancelled.is_set():
            if monotonic() - last_progress > 60:
                raise TimeoutError('共享文件连续 60 秒无传输进展，将续拷原文件')
            try:
                line = lines.get(timeout=0.2)
            except Empty:
                continue
            if line is None:
                if process.wait() == 0 and result:
                    return result
                raise OSError(detail or '传输进程未返回文件清单')
            if line.startswith('MECH_COPY_PROGRESS:'):
                last_progress = monotonic()
            elif line.startswith('MECH_COPY_READY:'):
                result = json.loads(line.partition(':')[2])
            elif line.startswith('MECH_COPY_ERROR:'):
                error = json.loads(line.partition(':')[2])
                if error.get('review'):
                    raise PickConflict(error['reason'])
                detail = error['reason']
            elif line:
                detail = line
        raise InterruptedError('已停止监听')
    finally:
        if process.poll() is None:
            process.kill()
        process.wait()
        reader.join()


class MechPickService:
    def __init__(self, db, source, stage, data_root, log, ready):
        self.db = db
        self.source, self.stage, self.root = Path(source), Path(stage), Path(data_root)
        self.log, self.ready = log, ready
        self.queue = MechPickQueue(self.stage, self.source)
        self.store = MechCaptureStore(db)
        self._threads = []
        self._scan_now = Event()
        self._full_scan = Event()
        self.cancel = Event()
        self.cancel.set()
        self._scheduled = set()

    def start(self, generation):
        if self.busy():
            raise RuntimeError('上一轮梅卡文件任务仍在停止')
        self.queue.begin_session()
        self._scheduled.clear()
        self.cancel = Event()
        self._scan_now.clear()
        self._full_scan.set()
        self._threads = [Thread(target=self._inventory, name='mech-inventory', daemon=True)]
        for phase in ('preview', 'inputs', 'register', 'manual'):
            self._threads.append(Thread(target=self._process_jobs, args=(phase, generation),
                                        name='mech-' + phase, daemon=True))
        for thread in self._threads:
            thread.start()

    def stop(self):
        self.cancel.set()
        self._scan_now.set()
        self.queue.end_session(wait_for=self._threads)

    def busy(self):
        return any(thread.is_alive() for thread in self._threads)

    def wake(self, *, full=False):
        if full:
            self._full_scan.set()
        self._scan_now.set()

    def _inventory(self):
        gap = False
        while not self.cancel.is_set():
            self._scan_now.clear()
            token = None
            try:
                token = self.queue.scan_token()
                full = self._full_scan.is_set() or gap or self.queue.needs_full_scan()
                if full:
                    self._full_scan.clear()
                photos = scan_mech_index(self.source, self.stage, self.cancel, self.log, full=full)
                if self.cancel.is_set():
                    return
                self.queue.observe(token, photos, full=full)
                if gap:
                    self.log('[梅卡] 彩色图目录已恢复读取，已重新核对断档期间的照片')
                gap = False
            except Exception as exc:
                if self.cancel.is_set():
                    return
                try:
                    self.queue.scan_gap(token)
                except Exception as store_error:
                    self.log(f'[梅卡] 目录中断状态尚未写入本机名单：{store_error}')
                if not gap:
                    self.log(f'[梅卡] 照片目录清点中断，保留已有归属：{exc}')
                gap = True
            self._scan_now.wait(5)

    def _process_jobs(self, phase, generation):
        retry = {}
        restore_manual = phase == 'manual'
        while not self.cancel.is_set():
            try:
                manual = phase == 'manual'
                jobs = self.queue.placements() if manual else self.queue.transfers()
                if restore_manual:
                    self._restore_saved_observations(jobs)
                    restore_manual = False
                for job in jobs:
                    key = job['key']
                    if self.cancel.is_set():
                        return
                    if job['state'] != ('preview' if manual else phase) or retry.get(key, 0) > monotonic():
                        continue
                    if phase == 'register' and key in self._scheduled:
                        continue
                    try:
                        if manual:
                            _transfer(self.source, self.stage, job, 'preview', self.cancel)
                            if self.cancel.is_set():
                                return
                            try:
                                path = archive_manual_preview(self.db, self.source, self.stage, job['rgb'],
                                    job['stamp'], job['run_id'], job['pallet_seq'], root=self.root)
                            except ValueError as exc:
                                raise PickConflict(str(exc)) from exc
                            self.queue.place_preview_done(key, str(path))
                            retry.pop(key, None)
                            self.log(f"[梅卡] 流程 {job['run_id']} 第 {job['pallet_seq']} 托动态监测照片已到")
                        elif phase == 'register':
                            path, computed = self._register(job)
                            if self.cancel.is_set():
                                return
                            if computed:
                                self.queue.complete(key)
                            else:
                                self.ready(generation, key, job['run_id'], job['pallet_seq'], str(path))
                                retry[key] = monotonic() + 10
                        else:
                            files = _transfer(self.source, self.stage, job, phase, self.cancel)
                            if self.cancel.is_set():
                                return
                            if phase == 'preview':
                                self.queue.preview_done(key)
                            else:
                                self.queue.inputs_done(key, files)
                            retry.pop(key, None)
                        if phase in ('preview', 'inputs'):
                            label = '彩色图已到' if phase == 'preview' else '计算文件已到'
                            self.log(f"[梅卡] 流程 {job['run_id']} 第 {job['pallet_seq']} 托{label}")
                    except PickConflict as exc:
                        if manual:
                            self.queue.reject_place(key, str(exc))
                        else:
                            self.queue.reject(key, str(exc))
                        self.log(f'[梅卡] 信号 {key[:8]} 待核对：{exc}')
                    except Exception as exc:
                        if not self.cancel.is_set():
                            if key not in retry:
                                self.log(f'[梅卡] 信号 {key[:8]} 等待重试原文件：{exc}')
                            retry[key] = monotonic() + 8
                if phase == 'register':
                    for item in self.queue.reviews():
                        if self.cancel.is_set():
                            return
                        queue_mech_review(self.source, self.stage, item['rgb'], item['reason'])
                        self.queue.review_done(item['rgb'])
            except Exception as exc:
                self.log(f'[梅卡] 文件队列暂时不可用：{exc}')
                if self.cancel.wait(5):
                    return
            self.cancel.wait(1)

    def _restore_saved_observations(self, jobs):
        # MySQL may have committed a manual record just before the application stopped.
        for job in jobs:
            if self.cancel.is_set():
                return
            if job['state'] != 'available' or not job.get('local_path'):
                continue
            rows = self.db.fetch('pallet_task', where='run_id=%s AND round_no=%s',
                                 params=(job['run_id'], job['pallet_seq']), limit=2)
            if len(rows) == 1 and rows[0].get('manual_recorded_at') and rows[0].get('place_photo_path'):
                if Path(rows[0]['place_photo_path']) == Path(job['local_path']):
                    self.queue.place_complete(job['key'])

    def _register(self, job):
        key, run, number = job['key'], job['run_id'], job['pallet_seq']
        plc = mech_db200_compare.fetch_signal(self.db, key)
        if not plc or not plc.get('vehicle_cycle_id') or not plc.get('pallet_seq'):
            raise OSError('原始叉取记录尚未就绪')
        if (plc['vehicle_cycle_id'], plc['pallet_seq']) != (run, number):
            raise PickConflict('文件清单和原始 PLC 记录的车次或托盘号不符')
        stage = pick_stage(self.stage, self.source, job['rgb'])
        inputs = [(stage / rel).resolve() for rel in job['paths']]
        try:
            mapped = archive_camera_capture(self.db, run_id=run, device='mech', event_key=key,
                stamp=job['stamp'], files=inputs, stage_root=stage, source_root=self.source,
                pallet_seq=number, phase='pick', shared_source=True)
            photo = mapped[str((stage / job['rgb']).resolve())]
            previous = mech_db200_compare.lookup_photo_signal(self.db, photo_path=str(photo))
            if previous and previous['sample_key'] != key:
                raise PickConflict('已有照片属于另一个叉取信号')
            bundle = mech_input_bundle([mapped[str(path)] for path in inputs])
            row = self.store.register(str(photo), 'pick', run_id=run, row_no=(number + 1) // 2,
                side='right' if number % 2 else 'left',
                captured_at=datetime.strptime(job['stamp'], '%Y%m%d_%H%M%S_%f'),
                capture_meta=bundle, match_status='按叉取事件匹配')
        except ValueError as exc:
            raise PickConflict(str(exc)) from exc
        result = mech_db200_compare.bind_result(self.db, sample_key=key, pallet_id=row['pallet_id'],
                                                 photo_path=str(photo))
        if result.get('error'):
            raise PickConflict(result['error'])
        return photo, bool(saved_prediction(row, 'pick'))

    def scheduled(self, key):
        # Only the current listening session has an in-memory inference job. On
        # restart, replay the fixed capture until its calculation has been saved.
        self._scheduled.add(key)

    def display_rows(self, run_id, records):
        """Attach local transfer progress to this run's cards without creating business rows."""
        rows = {row['round_no']: dict(row) for row in records}
        for job in self.queue.status(run_id):
            number, phase = job['pallet_seq'], job['state']
            row = rows.setdefault(number, dict(run_id=run_id, round_no=number))
            label = {'waiting': '等照片', 'preview': '已认领，等彩色图', 'inputs': '图片已到，等计算文件',
                     'register': '计算文件已到', 'review': '待核对', 'complete': '计算文件已到'}[phase]
            if phase == 'complete':
                calculated = bool(row.get('pick_algorithm_result_json'))
                archived = archive_state(self.root, self.source, job['rgb']) == 'complete'
                label = ('计算完成' if calculated else '等待计算') + (' · 归档完成' if archived else ' · 后台归档中')
            row['_pick_transfer'] = label
            row['_pick_event_key'] = job['key']
            row['_pick_review_reason'] = job.get('reason', '')
            if phase in ('inputs', 'register') and not row.get('pick_photo_path'):
                row['pick_photo_path'] = str(pick_stage(self.stage, self.source, job['rgb']) / job['rgb'])
                row['pick_capture_meta_json'] = '{}'
                row['_pick_preview_only'] = True
        for shot in self.queue.placements(run_id):
            number = shot['pallet_seq']
            row = rows.setdefault(number, dict(run_id=run_id, round_no=number))
            row.update(_manual_capture_state=shot['state'], _manual_capture_reason=shot.get('reason'),
                       _manual_capture_path=shot.get('local_path'), _manual_capture_key=shot['key'])
        return list(rows.values())
