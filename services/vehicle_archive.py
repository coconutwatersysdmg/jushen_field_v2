"""Per-run result directories and recoverable, source-relative camera archives."""
from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from datetime import datetime, timedelta, timezone
from pathlib import Path
from tempfile import NamedTemporaryFile
from uuid import uuid4

from config import (CAMERA_HIK_DIR, CAMERA_HIK_SHARE, CAMERA_HIK_USER, CAMERA_HIK_PASSWORD,
                    CAMERA_MECH_DIR, CAMERA_MECH_SHARE, CAMERA_MECH_USER, CAMERA_MECH_PASSWORD,
                    DATA_ROOT)


LOCAL_ZONE = timezone(timedelta(hours=8))
SOURCE_DEFAULTS = {
    "hik": r"\\10.11.207.114\D$\1QSJ\release20251021\Image",
    "mech": r"\\10.11.207.111\深度学习图片采集",
}
SECOND_STAMP = re.compile(r"(?<!\d)\d{8}_\d{6}(?!\d)")
MECH_STAMP = re.compile(r"(?<!\d)\d{8}_\d{6}_\d{3}(?!\d)")
MECH_CAMERA_DIR = re.compile(r"^(.+?)-(?:color|depth|flange_pose|EyeInHand-.+)$", re.I)
DATE_DIR = re.compile(r"^\d{4}[-_]?\d{2}[-_]?\d{2}$")


def _digest(text):
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _file_digest(path):
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(chunk)
    return value.hexdigest()


def _load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = None
    try:
        with NamedTemporaryFile("w", dir=path.parent, prefix=".write-", suffix=".tmp",
                                encoding="utf-8", delete=False) as stream:
            tmp = Path(stream.name)
            json.dump(data, stream, ensure_ascii=False, indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)


def _lock_dir(root):
    return Path(root) / "_归档索引"


@contextmanager
def _lock(path):
    """One byte range, also respected by another process using this data root."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+b") as stream:
        stream.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(stream.fileno(), msvcrt.LK_LOCK, 1)
            try:
                yield
            finally:
                stream.seek(0)
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
        else:
            import fcntl
            fcntl.flock(stream.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(stream.fileno(), fcntl.LOCK_UN)


def _safe_join(root, rel):
    root = Path(root).resolve()
    rel = Path(rel)
    if rel.is_absolute() or rel.drive or ".." in rel.parts:
        raise ValueError(f"无效的归档相对路径 {rel}")
    target = (root / rel).resolve()
    if not target.is_relative_to(root):
        raise ValueError(f"归档路径超出数据目录 {rel}")
    return target


def archive_run_dir(db, run_id, root=None):
    """An unnumbered run keeps its inbox references until the PLC assigns a serial."""
    root = Path(DATA_ROOT if root is None else root)
    run_id = int(run_id)
    if run_id < 1:
        raise ValueError("缺少归档车次")
    index = _lock_dir(root) / "车辆" / f"{run_id}.json"
    if index.is_file():
        return _safe_join(root, _load(index)["directory"])
    rows = db.fetch("vehicle_run", where="run_id=%s", params=(run_id,), limit=1)
    if not rows or rows[0].get("vehicle_serial") is None:
        return None
    row = rows[0]
    number = int(row["vehicle_serial"])
    if not 1 <= number <= 30000 or not row.get("start_time"):
        raise ValueError("车辆流水号或开始时间无效")
    start = row["start_time"]
    if not isinstance(start, datetime):
        start = datetime.fromisoformat(str(start))
    if start.tzinfo:
        start = start.astimezone(LOCAL_ZONE)
    base = f"{start:%Y_%m_%d}+{number}"
    with _lock(_lock_dir(root) / "车辆.lock"):
        if index.exists():
            return _safe_join(root, _load(index)["directory"])
        for name in (base, base + f"__run_{run_id}"):
            directory = root / name
            marker = directory / "车次记录.json"
            if directory.exists():
                if not marker.is_file() or _load(marker).get("run_id") != run_id:
                    continue
            else:
                directory.mkdir(parents=True)
                _save(marker, {"run_id": run_id, "vehicle_serial": number, "start_time": start.isoformat()})
            _save(index, {"directory": name})
            return directory
    raise ValueError(f"归档目录已被占用，需核对 {base} / {run_id}")


def archive_file(source, dest, *, link=False, refresh=False):
    """Publish only complete files; repeated copies verify an existing target."""
    source, dest = Path(source).resolve(), Path(dest).resolve()
    stat = source.stat()
    if source == dest:
        return dest
    dest.parent.mkdir(parents=True, exist_ok=True)
    if dest.is_file():
        existing = dest.stat()
        if (existing.st_size, existing.st_mtime_ns) == (stat.st_size, stat.st_mtime_ns):
            return dest
        if existing.st_size == stat.st_size and _file_digest(source) == _file_digest(dest):
            return dest
        if not refresh:
            raise ValueError(f"归档文件与源文件冲突 {dest}")
    tmp = dest.parent / f".archive-{uuid4().hex}.part"
    try:
        if link:
            try:
                os.link(source, tmp)
            except OSError:
                shutil.copy2(source, tmp)
        else:
            shutil.copy2(source, tmp)
        after = source.stat()
        if (stat.st_size, stat.st_mtime_ns) != (after.st_size, after.st_mtime_ns) or tmp.stat().st_size != after.st_size:
            raise OSError(f"源文件正在写入，稍后再试 {source.name}")
        if refresh:
            os.replace(tmp, dest)
        else:
            try:
                if os.name == "nt":
                    os.rename(tmp, dest)  # Win32 fails if a competing writer already published.
                else:
                    os.link(tmp, dest)
            except FileExistsError:
                existing = dest.stat()
                if (existing.st_size, existing.st_mtime_ns) != (stat.st_size, stat.st_mtime_ns):
                    raise ValueError(f"并发归档文件冲突 {dest}") from None
    finally:
        tmp.unlink(missing_ok=True)
    return dest


def _source_root(device, supplied):
    configured = CAMERA_HIK_SHARE if device == "hik" else CAMERA_MECH_SHARE
    # Always lexical for a remote path: constructing an SMB request must never
    # probe the network on the GUI thread.
    raw = Path(supplied or configured or SOURCE_DEFAULTS[device]).expanduser()
    return Path(os.path.abspath(raw))


def _capture_scope(primary, device):
    directory = primary.parent
    if device == "mech":
        camera = next((p for p in primary.parents if p.name.lower().endswith("-color")), None)
        return (camera.parent, camera.name[:-6]) if camera else (directory, "")
    kind = next((p for p in primary.parents if p.name.lower() == "intensity"), None)
    return (kind.parent if kind else directory), ""


def archived_mech_photo(photo, root=None):
    """Resolve a local primary back to its original job, also before a serial is assigned."""
    root = Path(DATA_ROOT if root is None else root).resolve()
    selected = Path(photo).resolve()
    if not selected.is_relative_to(root):
        return None
    for path in (_lock_dir(root) / "采集").glob("*.json"):
        job = _load(path)
        if job["device"] != "mech":
            continue
        local_stage = Path(job["stage"])
        # A manual import can have a remote stage. Inspect only local archive paths here.
        staged = local_stage / job["primary"]
        if staged.is_relative_to(root) and staged == selected:
            return job
        index = _lock_dir(root) / "车辆" / f'{job["run_id"]}.json'
        if index.is_file():
            archived = root / _load(index)["directory"] / job["folder"] / job["primary"]
            if archived == selected:
                return job
    return None


def archive_camera_capture(db, *, run_id, device, event_key, stamp, files, stage_root,
                           source_root=None, corner_no=None, pallet_seq=None, phase="pick",
                           exclusive_source=False, shared_source=False, root=None):
    """Bind a selected source group before publishing its paths to inference."""
    root = Path(DATA_ROOT if root is None else root).resolve()
    if device not in ("hik", "mech"):
        raise ValueError("不支持的相机类型")
    stage = Path(stage_root).resolve()
    source = _source_root(device, source_root)
    incoming = [Path(p).resolve() for p in files if p]
    if not incoming or any(not p.is_relative_to(stage) for p in incoming):
        raise ValueError("相机文件不属于本次收件根目录")
    rels = [p.relative_to(stage) for p in incoming]
    if device == "hik":
        primary = next((r for r in rels if "intensity" in [s.lower() for s in r.parts]), rels[0])
        if int(corner_no or 0) not in range(1, 9):
            raise ValueError("缺少实际角点号")
        folder = Path("hik", f"P{int(corner_no):02d}")
        phase = "hik_corner"
    else:
        if int(pallet_seq or 0) <= 0 or phase not in ("pick", "place"):
            raise ValueError("缺少托盘序号或采集阶段")
        primary = next((r for r in rels if r.name.lower().startswith("rgb_image_")), rels[0])
        folder = Path("mech", f"托盘{int(pallet_seq):02d}")
        if phase == "place":
            folder = folder / "放置后监测"
    scope, camera = _capture_scope(primary, device)
    if device == "mech" and camera and not shared_source:
        for cal in _safe_join(stage, scope).glob(camera + "-EyeInHand-*"):
            rels.extend(p.relative_to(stage) for p in cal.glob("*") if p.is_file() and p.suffix.lower() in (".json", ".txt"))
    key = _digest(f"{device}|{str(source / primary).casefold()}")
    jobs = _lock_dir(root) / "采集"
    if phase == "place":
        selected = _safe_join(stage, primary)
        previous = archived_mech_photo(selected, root)
        if previous and (previous["phase"], previous["run_id"], previous["pallet_seq"]) != ("place", int(run_id), int(pallet_seq)):
            raise ValueError("选中照片已经属于叉取或其他托盘")
    path = jobs / (key + ".json")
    run = archive_run_dir(db, run_id, root)
    with _lock(jobs / (key + ".lock")):
        old = _load(path) if path.is_file() else {}
        owner = (int(run_id), str(event_key) if event_key else None, folder.as_posix())
        if old and tuple(old["owner"]) != owner:
            raise ValueError("此源采集组已被其他车次、托盘或角点领取")
        job = dict(old, owner=owner, source_key=key, device=device, phase=phase, run_id=int(run_id),
                   event_key=event_key or None, corner_no=corner_no, pallet_seq=pallet_seq,
                   stamp=str(stamp or ""), primary=primary.as_posix(), stage=str(stage), source=str(source),
                   scope=scope.as_posix(), camera=camera, exclusive=bool(exclusive_source),
                   folder=folder.as_posix())
        job.setdefault("use_inbox_paths", run is None)
        if shared_source:
            job["shared_source"] = True
        job["inputs"] = sorted(set(old.get("inputs", ())) | {r.as_posix() for r in rels})
        if phase == "place":
            from scripts.camera_sync_core import reserve_manual_image
            share = _source_root(device, None)
            actual = source / primary
            if actual.is_relative_to(share):
                reserve_manual_image(share, root / "_接收" / "mech", actual)
        _save(path, job)
        mapping = {}
        for rel in rels:
            srcfile = _safe_join(stage, rel)
            destination = _safe_join(run / folder, rel) if run else srcfile
            if run and srcfile.is_file():
                archive_file(srcfile, destination, link=stage != source)
            mapping[str(srcfile)] = srcfile if job["use_inbox_paths"] else destination
    return mapping


def _capture_time(name):
    match = (MECH_STAMP.search(name) or SECOND_STAMP.search(name))
    if not match:
        return None
    return datetime.strptime(match[0], "%Y%m%d_%H%M%S_%f" if len(match[0]) > 15 else "%Y%m%d_%H%M%S")


def _scan(folder, directories, day=None):
    """Propagate access errors: a partly enumerated directory cannot be complete."""
    with os.scandir(folder) as entries:
        for entry in entries:
            if entry.name.startswith(("~$", ".fetch-", ".archive-", ".write-")) or entry.name.endswith(".part"):
                continue
            if entry.is_symlink():
                continue
            if entry.is_dir(follow_symlinks=False):
                if day and DATE_DIR.fullmatch(entry.name) and re.sub(r"[-_]", "", entry.name) != day:
                    continue
                if getattr(os.path, "isjunction", lambda p: False)(entry.path):
                    continue
                directories.append(Path(entry.path))
                yield from _scan(entry.path, directories, day)
            elif entry.is_file(follow_symlinks=False):
                yield Path(entry.path)


def _discover(job, listings):
    if job["phase"] == "place" and not job["exclusive"] and not MECH_STAMP.search(job["primary"]):
        # An operator may attach a standalone photo from a personal folder.
        # Only explicitly selected files belong to this observation.
        return set(job["inputs"]), set(), set()
    source = Path(job["source"])
    scope = _safe_join(source, job["scope"])
    group_root = scope
    stamp = job["stamp"]
    # Typical independent trees include date/任意轮次名/... or 托盘001/日期/...
    # Select the named capture directory, and verify its complete contents expose
    # exactly one primary. A shared calendar day alone is never a round.
    round_dir = None
    parts = scope.relative_to(source).parts
    for i, part in enumerate(parts):
        date = bool(re.fullmatch(r"\d{4}[-_]?\d{2}[-_]?\d{2}", part)) or part.casefold() == "day"
        parent_is_date = i > 0 and bool(re.fullmatch(r"\d{4}[-_]?\d{2}[-_]?\d{2}", parts[i-1]))
        named = bool(re.fullmatch(r"(?:round|capture|pallet|托盘|拍摄)[-_ ]?\d+", part, re.I))
        if not date and (parent_is_date or named or (stamp and stamp in part) or i == 0):
            round_dir = source.joinpath(*parts[:i+1])
            if parent_is_date or named or (stamp and stamp in part):
                break
    if round_dir and not job.get("shared_source"):
        scope = round_dir
    if job["exclusive"]:
        scope = source
    primary = Path(job["primary"])
    day = None
    if job.get("shared_source"):
        # Limit scans of channel/date trees to the date actually containing the RGB.
        date = next((d for d in reversed(primary.parent.parts) if DATE_DIR.fullmatch(d)), None)
        day = re.sub(r"[-_]", "", date) if date else None
    key = (str(scope), day) if day else str(scope)
    if key not in listings:
        directories = []
        listings[key] = list(_scan(scope, directories, day)), directories
    files, directories = listings[key]
    # A directory explicitly named for a shot is a whole capture tree (including
    # arbitrary un-stamped vendor files). In daily/shared directories only members
    # carrying this shot identifier and its applicable calibration belong to it.
    dedicated = False
    if round_dir and not job.get("shared_source"):
        primaries = [p for p in files if (p.name.lower().startswith("rgb_image_") if job["device"] == "mech"
                                           else p.parent.name.casefold() == "intensity")]
        dedicated = len(primaries) == 1 and primaries[0].relative_to(source) == primary
    if dedicated or job["exclusive"]:
        return ({p.relative_to(source).as_posix() for p in files}, set(),
                {p.relative_to(source).as_posix() for p in directories})
    if scope != group_root:
        files = [p for p in files if p.is_relative_to(group_root)]
    if job["device"] == "mech":
        members, unresolved = set(), set()
        calibration_dirs = {Path(item).parent for item in job.get("inputs", ())
                            if Path(item).name in ("intri_param.json", "extri_param.json")}
        if job.get("shared_source") and not calibration_dirs and job["phase"] in ("place", "unmatched"):
            possible_cal = [p.relative_to(source) for p in directories if p.parent == group_root
                            and "-eyeinhand-" in p.name.casefold()
                            and (not job["camera"] or p.name.casefold().startswith(job["camera"].casefold() + "-eyeinhand-"))]
            if len(possible_cal) == 1:
                calibration_dirs.update(possible_cal)
        for path in files:
            rel = path.relative_to(source)
            if job.get("shared_source"):
                in_cal = any(folder in rel.parents for folder in calibration_dirs)
                cameras = [m[1].casefold() for folder in rel.parts[:-1]
                           if (m := MECH_CAMERA_DIR.fullmatch(folder))]
                if job["camera"] and any(c != job["camera"].casefold() for c in cameras):
                    continue
            else:
                in_cal = job["camera"] and any(part.startswith(job["camera"] + "-EyeInHand-") for part in rel.parts)
            if stamp in MECH_STAMP.findall(str(rel)) or in_cal:
                members.add(rel.as_posix())
            elif not MECH_STAMP.search(rel.as_posix()) and not any("-EyeInHand-" in s for s in rel.parts):
                unresolved.add(rel.as_posix())
        return members, unresolved, set()
    # Derive the actual stamp span including late PLYs. Re-grouping may reveal a
    # formerly ambiguous boundary, hence require exactly one intensity for this shot.
    from services.hik_corner_groups import group_captures
    groups = group_captures(files)
    matched = [g for g in groups if str(source / primary) in g["intensity"]]
    if len(matched) != 1 or len(matched[0]["intensity"]) != 1:
        raise ValueError("工控机海康原组已改变或有多个强度图，等待核对")
    group = matched[0]
    stamps = set(group["stamps"])
    other_times = [_capture_time(Path(p).name) for g in groups if g is not group for p in g["intensity"]]
    anchors = [_capture_time(s) for s in stamps]
    members, unresolved = set(), set()
    for path in files:
        rel = path.relative_to(source)
        times = SECOND_STAMP.findall(rel.as_posix())
        if stamps.intersection(times):
            members.add(rel.as_posix())
        elif times:
            value = _capture_time(times[-1])
            if any(abs((value - a).total_seconds()) <= 10 for a in anchors) and not any(
                    t is not None and abs((value - t).total_seconds()) <= 10 for t in other_times):
                members.add(rel.as_posix())
        else:
            unresolved.add(rel.as_posix())
    return members, unresolved, set()


class ArchiveWorker:
    """Complete source-relative groups off the UI thread and replay interrupted jobs."""
    def __init__(self, db, *, log=print, root=None, interval=10, prime_mech=True):
        self.db = db
        self.root = Path(DATA_ROOT if root is None else root).resolve()
        self.log = log
        self.interval = interval
        self.prime_mech = prime_mech
        self._stop = threading.Event()
        self._enabled = threading.Event()
        self._enabled.set()
        self._prime_cancel = threading.Event()
        self._thread = None
        self._prime_threads = []
        self._summary_due = {}

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self.resume()
        self._thread = threading.Thread(target=self._run, name="vehicle-archive", daemon=True)
        self._thread.start()

    def pause(self):
        self._enabled.clear()
        self._prime_cancel.set()

    def resume(self):
        from scripts.camera_sync_core import mark_prime_pending
        # New shutter events may only claim files arriving after this session.
        # A request with an existing receipt keeps its original source files.
        self._prime_cancel.set()
        self._prime_cancel = threading.Event()
        self._prime_threads = [thread for thread in self._prime_threads if thread.is_alive()]
        for device, stage in (("hik", CAMERA_HIK_DIR), ("mech", CAMERA_MECH_DIR)):
            if device == "mech" and not self.prime_mech:
                continue
            source = _source_root(device, None)
            session = uuid4().hex if device == "mech" else None
            mark_prime_pending(source, stage, session=session)
            thread = threading.Thread(target=self._prime_source, args=(device, source, stage, self._prime_cancel, session),
                                      name=f"archive-baseline-{device}", daemon=True)
            self._prime_threads.append(thread)
            thread.start()
        self._enabled.set()

    def stop(self):
        self._stop.set()
        self._prime_cancel.set()
        self._enabled.set()
        # On application exit, allow the supervisor to terminate its SMB scan child.
        deadline = time.monotonic() + 1
        for thread in self._prime_threads:
            if thread.name == "archive-baseline-mech" and thread.is_alive():
                thread.join(max(0, deadline - time.monotonic()))

    def _active(self):
        return self._enabled.is_set() and not self._stop.is_set()

    def _prime_mech(self, source, stage, cancelled, session):
        from scripts.camera_sync_core import commit_source_baseline
        from services.mech_fetch_process import MECH_SCAN_TIMEOUT_SECONDS, wait_for_mech_capture

        script = Path(__file__).resolve().parents[1] / "scripts" / "camera_sync_mech.py"
        command = [sys.executable, "-u", str(script), "--prime", "--source", str(source)]
        if CAMERA_MECH_USER:
            command += ["--user", CAMERA_MECH_USER]
        env = os.environ.copy()
        env.update(JUSHEN_MECH_SCAN_ACK="1", PYTHONIOENCODING="utf-8")
        env["MECH_SMB_PASSWORD"] = CAMERA_MECH_PASSWORD
        env.pop("HIK_SMB_PASSWORD", None)
        deadline = time.monotonic() + MECH_SCAN_TIMEOUT_SECONDS
        process = subprocess.Popen(command, cwd=str(script.parent.parent), env=env,
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, encoding="utf-8", errors="replace", bufsize=1,
                                   creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        outcome, stamp, _ = wait_for_mech_capture(
            process, None, lambda line: self.log("[归档] " + line), deadline, cancel_event=cancelled)
        if cancelled.is_set() or outcome == "cancelled":
            return False
        if outcome == "scan_timeout":
            raise TimeoutError(f"启动基线扫描超过 {MECH_SCAN_TIMEOUT_SECONDS} 秒")
        if outcome != "baseline_ready":
            raise OSError("启动基线扫描未返回结果")
        return commit_source_baseline(source, stage, stamp, cancelled=cancelled, session=session)

    def _prime_source(self, device, source, stage, cancelled, session):
        from scripts.camera_sync_core import auth, prime_source
        while not cancelled.is_set():
            try:
                if device == "mech":
                    if not self._prime_mech(source, stage, cancelled, session):
                        return
                else:
                    try:
                        prime_source(source, stage, device, cancelled=cancelled)
                    except OSError:
                        if cancelled.is_set():
                            return
                        if not str(source).startswith("\\\\"):
                            raise
                        from scripts import camera_sync_hik as driver
                        user = CAMERA_HIK_USER or driver.USER
                        password = os.getenv("HIK_SMB_PASSWORD", CAMERA_HIK_PASSWORD or driver.PASSWORD)
                        server = str(source).lstrip("\\").split("\\")[0]
                        if not auth(server, user, password, str(source)):
                            raise OSError("共享目录尚未就绪")
                        prime_source(source, stage, device, cancelled=cancelled)
                if not cancelled.is_set():
                    self.log(f"[归档] {device} 已登记启动时的源文件基线")
                return
            except Exception as exc:
                self.log(f"[归档] {device} 尚未建立采集基线：{exc}")
                cancelled.wait(max(10, self.interval))

    def _run(self):
        while not self._stop.is_set():
            self._enabled.wait()
            if self._stop.is_set():
                return
            try:
                self.sync_once()
            except Exception as exc:
                self.log(f"[归档] 本轮后台处理未完成：{exc}")
            self._stop.wait(self.interval)

    def sync_once(self, *, force=False):
        if not self._active():
            return
        listings = {}
        for path in (_lock_dir(self.root) / "采集").glob("*.json"):
            if not self._active():
                break
            try:
                job = _load(path)
                if not force and job.get("next_check", 0) > time.time():
                    continue
                self._sync_job(path, job, listings)
            except Exception as exc:
                self.log(f"[归档] {path.stem[:10]} 等待补拷：{exc}")
        for device in ("hik", "mech"):
            if not self._active():
                break
            source = _source_root(device, None)
            cursor = self.root / "_接收" / device / ".source-cursor" / (_digest(str(source).casefold()) + ".json")
            for recorded in (cursor.with_suffix("") / "unmatched").glob("*/*.json"):
                if not self._active():
                    return
                try:
                    self._quarantine_receipt(source, device, recorded.stem, _load(recorded), listings, force)
                except Exception as exc:
                    self.log(f"[待核对] {device} {recorded.stem[:8]} 将重试：{exc}")
        now = time.monotonic()
        for path in sorted((_lock_dir(self.root) / "车辆").glob("*.json"),
                           key=lambda item: int(item.stem), reverse=True):
            if not self._active():
                break
            run_id = int(path.stem)
            if force or self._summary_due.get(run_id, 0) <= now:
                try:
                    ended = self._summary(run_id, _safe_join(self.root, _load(path)["directory"]))
                    self._summary_due[run_id] = now + (300 if ended else 15)
                except Exception as exc:
                    self._summary_due[run_id] = now + 30
                    self.log(f"[归档] 车次 {run_id} 摘要稍后再更新：{exc}")

    def _summary(self, run_id, folder):
        owner = self.db.fetch("vehicle_run", where="run_id=%s", params=(run_id,), limit=1)
        if not owner:
            return False
        row = owner[0]
        data = {key: row.get(key) for key in ("run_id", "vehicle_serial", "start_time", "end_time", "status")}
        for label, view, key in (("雷达本机结果", "v_radar_result", "测量编号"),
                                 ("海康角点结果", "v_hik_result", "照片编号"),
                                 ("梅卡叉取结果", "v_mech_pick_result", "托盘编号")):
            rows = self.db.fetch(view, where="`车次编号`=%s", params=(run_id,))
            data[label] = sorted(rows, key=lambda r: r[key])
        pallet_fields = ("pallet_id", "round_no", "started_at", "finished_at", "pick_done",
                         "manual_observed_at", "manual_recorded_at", "manual_operator", "manual_note", "place_photo_path")
        pallets = self.db.fetch("pallet_task", where="run_id=%s", params=(run_id,), order="round_no")
        data["托盘"] = [{k: r.get(k) for k in pallet_fields} for r in pallets]
        data = json.loads(json.dumps(data, default=str, ensure_ascii=False))
        path = folder / "车次记录.json"
        if not path.is_file() or data != _load(path):
            _save(path, data)
        return bool(row.get("end_time"))

    def _quarantine_receipt(self, source, device, request, receipt, listings, force):
        """Retain every post-baseline candidate without assigning a vehicle or PLC result."""
        receipt_path = _lock_dir(self.root) / "待核对" / device / (request + ".json")
        previous = _load(receipt_path) if receipt_path.is_file() else {}
        if not force and previous.get("next_check", 0) > time.time():
            return
        known = set(previous.get("known", ()))
        files = {Path(item).as_posix() for item in receipt["files"]}
        for raw in receipt["files"]:
            if not self._active():
                return
            primary = Path(raw)
            scope, camera = _capture_scope(primary, device)
            match = MECH_STAMP.search(primary.name) or SECOND_STAMP.search(primary.name)
            if match:
                job = dict(source=str(source), scope=scope.as_posix(), primary=primary.as_posix(),
                           device=device, phase="unmatched", stamp=match[0], camera=camera, exclusive=False,
                           shared_source=receipt.get("shared_source", False))
                try:
                    members, others, _ = _discover(job, listings)
                    files.update(members | others)
                except ValueError:
                    # A merged Hik group cannot be split; all its source members
                    # belong in the same review area regardless of their point.
                    from services.hik_corner_groups import group_captures
                    local_listing = listings.get(str(_safe_join(source, scope)), ([], []))[0]
                    full = str(source / primary)
                    group = next((g for g in group_captures(local_listing) if full in g["intensity"]), None)
                    stamps = set(group["stamps"]) if group else {match[0]}
                    for p in local_listing:
                        if stamps.intersection(SECOND_STAMP.findall(p.name)):
                            files.add(p.relative_to(source).as_posix())
        files.update(known)
        target = self.root / "_待核对" / device / _digest(str(source).casefold())[:16]
        observed = {}
        copied = 0
        for item in sorted(files):
            if not self._active():
                return
            original = _safe_join(source, item)
            info = original.stat()
            value = [info.st_size, info.st_mtime_ns]
            observed[item] = value
            if previous.get("observed", {}).get(item) == value:
                archive_file(original, _safe_join(target, item), refresh=True)
                copied += 1
        _save(receipt_path, dict(reason=receipt["reason"], known=sorted(files), observed=observed,
                                 copied=copied, next_check=time.time() + (120 if copied == len(files) else self.interval)))

    def _sync_job(self, path, job, listings):
        run = archive_run_dir(self.db, job["run_id"], self.root)
        source, stage = Path(job["source"]), Path(job["stage"])
        online = True
        try:
            found, unresolved, directories = _discover(job, listings)
        except OSError:
            online = False
            found, unresolved, directories = set(), set(job.get("unresolved", ())), set()
        wanted = set(job["inputs"]) | found | set(job.get("known", ()))
        target = run / job["folder"] if run else None
        if target:
            for rel in directories:
                _safe_join(target, rel).mkdir(parents=True, exist_ok=True)
        archived = {}
        details = []
        observed = {}
        previous = job.get("observed", {})
        pending = set()
        quarantine = self.root / "_待核对" / job["device"] / _digest(str(source).casefold())[:16]
        for item in sorted(wanted | unresolved):
            if not self._active():
                return
            remote, local = _safe_join(source, item), _safe_join(stage, item)
            if online and remote.is_file():
                info = remote.stat()
                signature = [info.st_size, info.st_mtime_ns]
                observed[item] = signature
                if item in unresolved:
                    if previous.get(item) == signature:
                        archive_file(remote, _safe_join(quarantine, item), refresh=True)
                    else:
                        pending.add(item)
                    continue
                if item not in job["inputs"]:
                    if previous.get(item) != signature:
                        pending.add(item)
                        continue
                    archive_file(remote, local, refresh=True)
                elif not local.exists():
                    if previous.get(item) != signature:
                        pending.add(item)
                        continue
                    archive_file(remote, local)
                elif previous.get(item) != signature and remote != local:
                    # A fixed calibration name may be updated for later captures.
                    # A shared-day pick already has its own verified calibration snapshot.
                    local_info = local.stat()
                    if [local_info.st_size, local_info.st_mtime_ns] != signature:
                        fixed_cal = job.get("shared_source") and local.name in ("intri_param.json", "extri_param.json")
                        if not fixed_cal and (local_info.st_size != info.st_size or _file_digest(remote) != _file_digest(local)):
                            raise ValueError(f"源文件在计算用照片落地后发生变化，需核对 {item}")
            if item in unresolved:
                continue
            out = None
            if local.is_file() and target:
                out = archive_file(local, _safe_join(target, item), link=source != stage, refresh=item not in job["inputs"])
                archived[item] = out.stat().st_size
            details.append(dict(source_relpath=item, archive_relpath=out.relative_to(self.root).as_posix() if out else None,
                                size_bytes=archived.get(item), archived_at=None))
        prior = job.get("archived_files", {})
        now = datetime.now(LOCAL_ZONE).replace(tzinfo=None)
        times = dict(job.get("archive_times", {}))
        for f in details:
            item = f["source_relpath"]
            if item in archived:
                times.setdefault(item, now.isoformat(timespec="milliseconds"))
                f["archived_at"] = datetime.fromisoformat(times[item])
        stable = (online and not pending and (not unresolved or job.get("shared_source")) and len(archived) == len(wanted)
                  and bool(archived) and archived == prior)
        status = "complete" if stable else "copying" if run else "queued"
        save_sql = getattr(self.db, "sync_capture_archive", None)
        if save_sql and (archived != prior or status != job.get("status") or
                         sorted(wanted) != job.get("known") or not job.get("sql_synced")):
            save_sql(run_id=job["run_id"], channel=job["device"], source_key=job["source_key"],
                     captured_at=_capture_time(Path(job["primary"]).name),
                     event_key=None if job["phase"] == "place" else job["event_key"],
                     corner_no=job["corner_no"], pallet_seq=job["pallet_seq"], phase=job["phase"],
                     archive_status=status, files=details)
        with _lock(path.with_suffix(".lock")):
            latest = _load(path)
            if latest["inputs"] != job["inputs"]:
                return
            settled_passes = min(10, job.get("settled_passes", 0) + 1) if stable else 0
            delay = min(86400, 60 * 2**settled_passes) if stable else self.interval
            latest.update(known=sorted(wanted), unresolved=sorted(unresolved), observed=observed or previous,
                          archived_files=archived, archive_times=times,
                          settled_passes=settled_passes, status=status, sql_synced=bool(save_sql),
                          next_check=time.time() + delay)
            _save(path, latest)
