"""Resume a radar transfer against the exact source selected for its PLC event."""
from __future__ import annotations

import hashlib
import json
import os
import threading
import time
from datetime import datetime
from pathlib import Path
from uuid import uuid4

from lidar.records import capture_time_from_name
from utils.itl_to_pcd import convert_itl_to_pcd, open_finished_source


class RadarArchive:
    def __init__(self, db, root, legacy_root, ready, log):
        self.db = db
        self.root = Path(root)
        self.legacy_root = Path(legacy_root)
        self.journal = self.root / '_接收' / 'radar_tasks'
        self.ready = ready
        self.log = log
        self._stop = threading.Event()
        self._enabled = threading.Event()
        self._enabled.set()
        self._wake = threading.Event()
        self._lock = threading.RLock()
        self._next = {}
        self._announced = set()
        self._thread = None

    def start(self):
        self.journal.mkdir(parents=True, exist_ok=True)
        self._thread = threading.Thread(target=self._run, name='radar-archive', daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._enabled.set()
        self._wake.set()
        if self._thread:
            self._thread.join(timeout=1)

    def pause(self):
        self._enabled.clear()

    def resume(self):
        self._enabled.set()
        self._wake.set()

    @staticmethod
    def _write(path, job):
        temp = path.with_suffix('.' + uuid4().hex + '.tmp')
        try:
            temp.write_text(json.dumps(job, ensure_ascii=False), encoding='utf-8')
            os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)

    def register(self, key, row, source, share):
        source = Path(os.path.abspath(source))
        if source.parent != Path(os.path.abspath(share)) or source.suffix.lower() not in ('.itl', '.pcd'):
            raise ValueError(f'选定的雷达源文件不属于该共享目录：{source}')
        self.journal.mkdir(parents=True, exist_ok=True)
        path = self.journal / (hashlib.sha256(key.encode()).hexdigest() + '.json')
        with self._lock:
            previous = json.loads(path.read_text(encoding='utf-8')) if path.exists() else None
            if previous and previous.get('state') != 'conflict':
                if previous['run_id'] != row['vehicle_cycle_id']:
                    raise ValueError('同一雷达信号出现两个车次')
            else:
                self._write(path, dict(event=key, run_id=row['vehicle_cycle_id'],
                                       received=str(row['received_at']), source=str(source), state='new'))
            self._next.pop(path, None)
            self._announced.discard(key)
        self._wake.set()

    def _run(self):
        while not self._stop.is_set():
            self._enabled.wait()
            if self._stop.is_set():
                return
            self._wake.clear()
            # New signals take priority over the periodic scan for late sidecars.
            for path in sorted(self.journal.glob('*.json'), key=lambda p: self._next.get(p, 0)):
                if self._stop.is_set():
                    return
                if not self._enabled.is_set():
                    break
                if self._next.get(path, 0) > time.monotonic():
                    continue
                try:
                    job = json.loads(path.read_text(encoding='utf-8'))
                    delay = self._sync(path, job)
                except Exception as exc:
                    delay = 30
                    self.log(f'[雷达归档] {exc}，稍后按原任务重试')
                self._next[path] = time.monotonic() + delay
            self._wake.wait(5)

    def _sync(self, path, job):
        from services.vehicle_archive import archive_file, archive_run_dir
        if not self._enabled.is_set() or self._stop.is_set():
            return 0
        if job['state'] == 'conflict':
            return float('inf')
        source = Path(job['source'])
        run_id = job['run_id']
        if job['state'] == 'new':
            # A file already present in the installation's old receiver has no
            # evidence that it belongs to a new vehicle.
            for old_root in {self.legacy_root, self.root}:
                if any((old_root / kind / source.name).is_file() for kind in ('itl', 'pcd')):
                    self._conflict(path, job, '源文件已经出现在历史接收目录')
                    return float('inf')
        run_dir = archive_run_dir(self.db, run_id, root=self.root)
        if not run_dir:
            return 5
        folder = Path(run_dir) / 'radar'
        device_stamp = capture_time_from_name(source)
        # The original ITL and a PCD with the same stem belong to one scan.
        source_key = hashlib.sha256(str(source.with_suffix('')).casefold().encode()).hexdigest()
        def record(status, files):
            self.db.sync_capture_archive(run_id=run_id, channel='radar', source_key=source_key,
                captured_at=device_stamp, event_key=job['event'], corner_no=None, pallet_seq=None,
                phase='radar', archive_status=status, files=files)
        if job['state'] == 'new':
            try:
                record('queued', [])
            except ValueError as exc:
                self._conflict(path, job, str(exc))
                return float('inf')
            job['state'] = 'claimed'
            self._write(path, job)
        raw = folder / source.suffix[1:].lower() / source.name
        pcd = folder / 'pcd' / (source.stem + '.pcd')
        if not raw.is_file() or job['state'] == 'claimed':
            self._copy(source, raw, archive_file)
        if not self._enabled.is_set() or self._stop.is_set():
            return 0
        if not pcd.is_file():
            pcd.parent.mkdir(parents=True, exist_ok=True)
            convert_itl_to_pcd(raw, pcd)
        if job['event'] not in self._announced:
            links = self.db.fetch('radar_db200_link', where='sample_key=%s', params=(job['event'],), limit=1)
            if not links:
                self.ready(str(pcd), (job['event'], job['received'], run_id))
            self._announced.add(job['event'])
        # Only members with this scan's exact stem are attributable on the flat
        # radar share. Preserve other extensions and nested per-scan material.
        members = [(source, raw)]
        for member in source.parent.iterdir():
            if member == source or member.is_symlink() or member.name.startswith(('.', '~$')):
                continue
            if member.is_file() and member.stem == source.stem:
                members.append((member, folder / 'source' / member.name))
            elif member.is_dir() and member.name == source.stem:
                members.extend((p, folder / 'source' / p.relative_to(source.parent))
                               for p in member.rglob('*') if p.is_file() and not p.is_symlink())
        files = []
        for member, destination in members:
            if self._stop.is_set() or not self._enabled.is_set():
                return 0
            if member != source:
                self._copy(member, destination, archive_file)
            stat = destination.stat()
            source_stat = member.stat()
            if stat.st_size != source_stat.st_size or source_stat.st_mtime_ns != stat.st_mtime_ns:
                raise ValueError(f'归档源版本发生变化，保留已收文件等待核对：{member.name}')
            files.append(dict(source_relpath=str(member.relative_to(source.parent)),
                              archive_relpath=str(destination.relative_to(self.root)),
                              size_bytes=stat.st_size, archived_at=datetime.fromtimestamp(stat.st_ctime)))
        signature = sorted((f['source_relpath'], f['size_bytes']) for f in files)
        if job.get('files') != [list(item) for item in signature]:
            record('complete', files)
            job.update(state='complete', files=signature)
            self._write(path, job)
        return 300

    @staticmethod
    def _copy(source, dest, copier):
        if dest.is_file():
            copier(source, dest)  # Verify the exact version if a previous attempt published it.
            return
        with open_finished_source(source):
            copier(source, dest)

    def _conflict(self, path, job, reason):
        job.update(state='conflict', reason=reason)
        self._write(path, job)
        self.log(f'[雷达归档] {job["event"]} 待核对：{reason}')
