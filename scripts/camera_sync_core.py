# -*- coding: utf-8 -*-
"""相机共享目录同步公共逻辑：认证 + 递归扫描 + 边扫边拷 + 实时日志。

被 camera_sync_mech.py / camera_sync_hik.py 复用。
设计要点（现场踩过坑，别改回去）：
  1. 用 os.scandir 列目录，元数据随目录一起带出，不逐文件发 SMB 请求；
  2. 只拷修改时间晚于阈值的新文件，历史老文件一律不碰（新老一眼分开）；
  3. 边扫边拷，不先收集后排序（收集阶段零输出会像卡死）；
  4. 原子发布：先拷 .part 临时文件，校验签名没变再改名；同名不覆盖；
  5. 每一步都 print，主程序把子进程输出转发到界面日志，现场能看见在动。
"""
from __future__ import annotations

import os
import re
import hashlib
import shutil
import socket
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path


def log(msg: str) -> None:
    print(f"[{datetime.now():%H:%M:%S}] {msg}", flush=True)


def tcp_ok(host: str, port: int, timeout: float = 2.0) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def local_ip(host: str) -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((host, 445))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "未知"


def run(cmd: list[str], timeout: int = 12) -> tuple[int, str, str]:
    """stdin 接 DEVNULL：裸 net use 会弹交互密码框，在子进程里会卡到超时。"""
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=timeout,
                           stdin=subprocess.DEVNULL)
    except subprocess.TimeoutExpired:
        return -1, "", "TIMEOUT"
    dec = lambda b: (b or b"").decode("gbk", errors="replace")
    return r.returncode, dec(r.stdout), dec(r.stderr)


def auth(host: str, user: str, password: str, source: str) -> bool:
    """建 SMB 连接。所有候选都显式带 /user:，绝不发裸 net use。"""
    if not host or not str(source).startswith("\\\\"):
        return True                      # 本地路径（测试用）不需要认证
    if not tcp_ok(host, 445):
        log(f"× 连不上 {host} 的 445 端口（SMB 文件共享）。")
        log(f"  本机当前出口 IP：{local_ip(host)}；AnyDesk 能连 ≠ 文件共享能连。")
        log("  处理：① 先切到工控机内网；② 否则在工控机上确认「文件和打印机共享」已启用。")
        return False
    target = f"\\\\{host}\\IPC$"
    candidates: list[tuple[str, str]] = []
    if user.strip():
        candidates.append((user.strip(), password))
        candidates.append((user.strip(), ""))
    if user.strip() != "Administrator":
        candidates.append(("Administrator", password))
    seen: set[tuple[str, str]] = set()
    for u, pw in candidates:
        if (u, pw) in seen:
            continue
        seen.add((u, pw))
        run(["net.exe", "use", target, "/delete", "/y"], 10)
        cmd = ["net.exe", "use", target, pw, f"/user:{u}"]
        rc, _, err = run(cmd)
        if rc == 0:
            log(f"SMB 已连接：{u}/{('******' if pw else '空密码')}")
            try:
                if not Path(source).is_dir():
                    log(f"× 账号可用但源目录打不开：{source}（检查共享名和读取权限）")
                    return False
            except OSError:
                return False
            return True
        log(f"凭据不可用：{u}/{'******' if pw else '空密码'}（net use rc={rc}）")
    log("所有凭据都连不上。请核对 Windows 共享账号密码，以及文件共享是否开启。")
    return False


def signature(p: Path) -> tuple[int, int]:
    s = p.stat()
    return (s.st_size, s.st_mtime_ns)


def iter_new_files(root: Path, min_mtime: float, progress_every: int = 100):
    """边扫边产出修改时间 >= min_mtime 的文件。

    关键：用 scandir 的 DirEntry.stat()（Windows 下列目录时元数据已带出），
    不是对每个文件单独 Path.stat()——后者在 SMB 上一文件一次往返，几千个文件要几分钟。
    """
    count = 0
    skipped_old = 0

    def walk(dirpath: str):
        nonlocal count, skipped_old
        try:
            with os.scandir(dirpath) as it:
                entries = list(it)
        except OSError as exc:
            log(f"列目录失败：{exc}")
            return
        files_here: list[str] = []
        dirs: list[str] = []
        for e in entries:
            name = e.name
            if name.startswith("$") or name.startswith(".") or name.startswith("~$"):
                continue
            try:
                if e.is_dir():
                    dirs.append(e.path)
                elif e.stat().st_mtime >= min_mtime:
                    files_here.append(e.path)
                else:
                    skipped_old += 1
            except OSError:
                continue
        for p in sorted(files_here):
            count += 1
            if progress_every and count % progress_every == 0:
                log(f"  扫描进度：已扫 {count} 个新文件...")
            yield Path(p)
        for d in sorted(dirs):
            yield from walk(d)

    yield from walk(str(root))
    log(f"  历史文件跳过 {skipped_old} 个（修改时间早于阈值，不拷）")


def watch(*, host: str, user: str, password: str, source: str, dest: Path,
          interval: float, stable_s: float, hours: float, once: int | None = None) -> None:
    """长期监听：只拷最近修改过、且本地还没有的文件。"""
    root = Path(source)
    dest = Path(dest)
    dest.mkdir(parents=True, exist_ok=True)
    if not auth(host, user, password, source):
        log("认证没通过，已停止监听。")
        raise SystemExit(1)
    if not root.is_dir():
        log(f"源目录打不开：{source}")
        raise SystemExit(1)

    min_mtime = 0.0 if hours <= 0 else time.time() - hours * 3600
    log(f"监听根目录：{source}（递归，所有类型文件全收）")
    log(f"保存到：{dest}（保留相对路径）")
    log(f"时间阈值：只拷最近 {hours if hours > 0 else '不限'} 小时内修改的文件"
        + (f"（{datetime.fromtimestamp(min_mtime):%m-%d %H:%M} 之后）" if min_mtime else ""))
    log(f"每 {interval}s 扫一次，文件连续 {stable_s}s 不变才拷。>>> 现在开始监听。")

    done: set[str] = set()
    if dest.exists():
        for f in dest.rglob(".fetch-*.part"):       # 清上次卡死残留
            try:
                f.unlink()
                log(f"清理残留临时文件：{f.relative_to(dest)}")
            except OSError:
                pass
        for f in dest.rglob("*"):
            if f.is_file() and not f.name.startswith(".fetch-"):
                done.add(str(f.relative_to(dest)))

    pending: dict[str, tuple[float, tuple[int, int]]] = {}
    rounds = 0
    while once is None or rounds < once:
        rounds += 1
        t0 = time.time()
        copied = 0
        try:
            for p in iter_new_files(root, min_mtime):
                rel = str(p.relative_to(root))
                if rel in done:
                    continue
                sig = signature(p)
                entry = pending.get(rel)
                if entry is None or entry[1] != sig:
                    pending[rel] = (time.time(), sig)   # 发现/变化，等稳定
                    log(f"  发现新文件，等写完：{rel}（{sig[0]} 字节）")
                    continue
                if time.time() - entry[0] < stable_s:
                    continue
                log(f"  开始拷：{rel}")
                target = dest / rel
                target.parent.mkdir(parents=True, exist_ok=True)
                tmp = target.parent / f".fetch-{os.getpid()}-{target.name}.part"
                try:
                    shutil.copy2(p, tmp)
                    if signature(p) != sig:            # 拷的过程中还在写，下一轮重拷
                        tmp.unlink(missing_ok=True)
                        pending[rel] = (time.time(), signature(p))
                        continue
                    if target.exists():                # 同名不覆盖
                        target = target.with_name(f"{target.stem}__{datetime.now():%H%M%S}{target.suffix}")
                    os.replace(tmp, target)
                except OSError as exc:
                    tmp.unlink(missing_ok=True)
                    log(f"  拷失败：{rel}（{exc}）")
                    continue
                done.add(rel)
                del pending[rel]
                copied += 1
                mt = datetime.fromtimestamp(sig[1] / 1e9).strftime("%m-%d %H:%M:%S")
                log(f"已拉取：{rel}（工控机修改于 {mt}）")
        except OSError as exc:
            log(f"扫描失败：{exc}")
        log(f"第 {rounds} 轮完成，新拷 {copied} 个，用时 {time.time()-t0:.1f}s")
        if once is None:
            time.sleep(interval)


RGB_STAMP = re.compile(r'^rgb_image_(\d{8}_\d{6}_\d{3})\.(?:jpg|jpeg|png|bmp)$', re.I)


class MechScanProgress:
    """Report the last entered directory even while a Windows share call is blocked."""
    def __init__(self, root, label, report):
        self.folder = str(root)
        self.label = label
        self.report = report
        self.directories = self.files = 0
        self.stage = "正在打开共享目录"
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._heartbeat, name="mech-scan-progress", daemon=True)

    def __enter__(self):
        self.started = time.monotonic()
        self.write(self.stage)
        self._thread.start()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self._stop.set()
        self._thread.join()
        if exc is not None:
            self.write("访问中断")

    def write(self, stage):
        elapsed = time.monotonic() - self.started
        self.report(f"{self.label} {stage} {self.folder}，已扫完 {self.directories} 个目录，"
                    f"已发现 {self.files} 个文件，耗时 {elapsed:.1f} 秒")

    def _heartbeat(self):
        while not self._stop.wait(5):
            self.write(self.stage)


def scan_acknowledged():
    if os.environ.get("JUSHEN_MECH_SCAN_ACK") != "1":
        return True
    # The supervisor owns the deadline. Wait before selection, copying or publication.
    print("MECH_SCAN_COMPLETE", flush=True)
    return sys.stdin.readline().rstrip("\r\n") == "CONTINUE"


_DATE_DIR_HIK = re.compile(r'^\d{8}$')  # 海康日期文件夹，如 20261209（无横杠）


def latest_date_dir(root: Path, pattern: re.Pattern) -> Path | None:
    """按目录名挑出共享根下最新的日期文件夹；没有合法日期目录时返回 None。

    只认文件名整体匹配 pattern 的目录，并校验是真实日期。目录名定宽，
    字符串序即时间序。不依赖本机时钟或文件修改时间。
    """
    try:
        entries = list(os.scandir(root))
    except OSError:
        return None
    names = []
    for entry in entries:
        if not entry.is_dir(follow_symlinks=False) or entry.is_symlink():
            continue
        if not pattern.fullmatch(entry.name):
            continue
        try:
            datetime.strptime(entry.name, '%Y%m%d' if pattern is _DATE_DIR_HIK else '%Y-%m-%d')
        except ValueError:
            continue
        names.append(entry.name)
    return (Path(root) / max(names)) if names else None


def _all_files(root: Path, *, strict: bool = False, progress=None,
               only_dir: Path | None = None) -> list[Path]:
    """一次 scandir 递归列全，避免对每个文件单独发 SMB 请求。

    only_dir 指定共享根下的一个子目录（如当天日期文件夹）作为唯一递归入口；
    返回的文件仍是绝对路径，相对路径基准仍是 root，身份串不变。
    """
    found: list[Path] = []
    is_junction = getattr(os.path, "isjunction", None)

    def walk(folder: str) -> None:
        if progress:
            progress.folder = folder
        dirs: list[str] = []
        first_file = len(found)
        try:
            with os.scandir(folder) as it:
                for entry in it:
                    if entry.name.startswith(('$', '.', '~$')):
                        continue
                    try:
                        if entry.is_symlink():
                            continue
                        if entry.is_dir():
                            if is_junction is None or not is_junction(entry.path):
                                dirs.append(entry.path)
                        else:
                            found.append(Path(entry.path))
                            if progress:
                                progress.files = len(found)
                    except OSError:
                        if strict:
                            raise
            if progress:
                progress.directories += 1
        except OSError as exc:
            if strict:
                raise
            del found[first_file:]
            if progress:
                progress.files = len(found)
            log(f"列目录失败：{exc}")
            return
        for folder in dirs:
            walk(folder)

    start = str(only_dir) if only_dir is not None else str(root)
    if progress:
        progress.stage = "正在枚举目录"
        progress.folder = start
        progress.directories = progress.files = 0
        progress.write(progress.stage)
    walk(start)
    if progress:
        progress.write("目录枚举完成，最后访问")
        progress.stage = "正在整理扫描结果，最后访问"
    return found


def _archive_services():
    project = str(Path(__file__).resolve().parents[1])
    if project not in sys.path:
        sys.path.insert(0, project)
    from services import vehicle_archive
    return vehicle_archive


def _cursor_path(root, dest):
    identity = hashlib.sha256(os.path.abspath(root).casefold().encode("utf-8")).hexdigest()
    return Path(dest) / ".source-cursor" / (identity + ".json")


def _receipt_path(cursor, section, key):
    return cursor.with_suffix("") / section / key[:2] / (key + ".json")


def _owner_path(cursor, relative):
    key = hashlib.sha256(str(Path(relative)).casefold().encode("utf-8")).hexdigest()
    return _receipt_path(cursor, "owner", key)


def _finish_selection(cursor, state, store):
    # The small cursor and pending action are committed together. Recover a
    # killed process without rewriting the full history for every pallet.
    action = state.get("pending")
    if action:
        code, receipt = action["code"], action["receipt"]
        store._save(_receipt_path(cursor, "request", code), receipt)
        if receipt.get("quarantine"):
            store._save(_receipt_path(cursor, "unmatched", code), receipt)
        elif not receipt.get("reason"):
            for rel in receipt["files"]:
                store._save(_owner_path(cursor, rel), {"kind": receipt.get("kind", "automatic"), "request": code})
        state.pop("pending")
        store._save(cursor, state)


def _commit_selection(cursor, state, store, code, receipt):
    state["pending"] = {"code": code, "receipt": receipt}
    store._save(cursor, state)
    _finish_selection(cursor, state, store)


def hold_mech_requests(root, dest, keys):
    """Account for missed shutters locally before a later PLC request can claim their RGBs."""
    cursor = _cursor_path(root, dest)
    store = _archive_services()
    with store._lock(cursor.with_suffix(".lock")):
        state = store._load(cursor) if cursor.exists() else {"seen_through": "", "primed": False}
        _finish_selection(cursor, state, store)
        for key in keys:
            code = hashlib.sha256(str(key).encode("utf-8")).hexdigest()
            previous = _receipt_path(cursor, "request", code)
            if previous.is_file():
                receipt = store._load(previous)
                if not receipt.get("reason"):
                    # The scan already reserved this image. Preserve it for review
                    # without counting another missing shutter or replaying the bind.
                    receipt.update(reason="已选照片的叉取事件需核对", quarantine=True)
                    _commit_selection(cursor, state, store, code, receipt)
                continue
            state["mech_missing_groups"] = state.get("mech_missing_groups", 0) + 1
            receipt = {"files": [], "mech_hold": True, "reason": "叉取信号未取得可确认的照片组，待匹配"}
            _commit_selection(cursor, state, store, code, receipt)


def _primary_images(files, device):
    for path in files:
        if device == "mech":
            m = RGB_STAMP.fullmatch(path.name)
            if m:
                yield m[1], path
        elif path.parent.name.casefold() == "intensity" and path.suffix.lower() in (".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"):
            m = re.search(r"\d{8}_\d{6}(?:_\d{3})?", path.name)
            if m:
                yield m[0], path


def mark_prime_pending(root, dest, *, session=None):
    """Suspend new auto-matches while a new field session accounts for downtime."""
    path = _cursor_path(root, dest)
    store = _archive_services()
    with store._lock(path.with_suffix(".lock")):
        state = store._load(path) if path.exists() else {"seen_through": ""}
        _finish_selection(path, state, store)
        state["primed"] = False
        if session is not None:
            state["prime_session"] = session
        else:
            state.pop("prime_session", None)
        # The next successful baseline covers the previous listening session.
        # Receipts stay terminal. New missed shutters during priming accrue separately.
        state.pop("mech_missing_groups", None)
        store._save(path, state)


def source_baseline_stamp(root, device, *, progress=None):
    root = Path(root)
    if not root.is_dir():
        raise FileNotFoundError(root)
    # 海康共享按 YYYYMMDD 分日期文件夹，只进当天目录建基线；历史日期不递归。
    # 相对路径仍以 root 为基准（_all_files 传入 only_dir 只改递归起点）。
    only_dir = latest_date_dir(root, _DATE_DIR_HIK) if device == "hik" else None
    files = _all_files(root, strict=True, progress=progress, only_dir=only_dir)
    return max((s for s, _ in _primary_images(files, device)), default="")


def commit_source_baseline(root, dest, high, *, cancelled=None, session=None):
    path = _cursor_path(root, dest)
    store = _archive_services()
    with store._lock(path.with_suffix(".lock")):
        if cancelled is not None and cancelled.is_set():
            return False
        state = store._load(path) if path.is_file() else {"seen_through": ""}
        if state.get("prime_session") != session:
            return False
        _finish_selection(path, state, store)
        state.update(primed=True, seen_through=max(high, state["seen_through"]))
        store._save(path, state)
        return True


def prime_source(root, dest, device, *, cancelled=None):
    """Record what's already on the share before enabling new automatic matches."""
    path = _cursor_path(root, dest)
    state = _archive_services()._load(path) if path.is_file() else {"primed": False}
    if state.get("primed", True):
        return
    high = source_baseline_stamp(root, device)
    commit_source_baseline(root, dest, high, cancelled=cancelled, session=state.get("prime_session"))


def reserve_manual_image(root, dest, source_image):
    """A manually selected placement photo may never be automatically claimed as a pick."""
    path = _cursor_path(root, dest)
    store = _archive_services()
    with store._lock(path.with_suffix(".lock")):
        state = store._load(path) if path.exists() else {}
        _finish_selection(path, state, store)
        rel = str(Path(source_image).relative_to(root))
        owner = _owner_path(path, rel)
        if owner.exists():
            if store._load(owner)["kind"] != "manual":
                raise ValueError("该工控机照片已经被自动叉取事件领取")
            return  # A preselected placement keeps its original request identity.
        store._save(owner, {"kind": "manual"})


def mech_image_is_owned(root, dest, relative):
    """Look up ownership using only the local receipt store."""
    cursor = _cursor_path(root, dest)
    return _owner_path(cursor, relative).is_file()


def reserve_indexed_mech_image(root, dest, key, relative, *, boundary_reason=None):
    """Claim a fixed RGB identity. Manual, held or conflicting owners return False."""
    return _reserve_indexed_image(root, dest, key, relative, "automatic", boundary_reason)


def reserve_indexed_mech_manual(root, dest, manual_key, relative):
    """Fix one RGB identity to the selected manual observation before transferring it."""
    return _reserve_indexed_image(root, dest, "manual/" + str(manual_key), relative, "manual")


def _reserve_indexed_image(root, dest, key, relative, kind, boundary_reason=None):
    rel = Path(relative)
    primary = RGB_STAMP.fullmatch(rel.name)
    if rel.is_absolute() or rel.drive or '..' in rel.parts or not primary:
        raise ValueError(f'无效的梅卡彩色图相对路径：{rel}')
    cursor = _cursor_path(root, dest)
    store = _archive_services()
    code = hashlib.sha256(str(key).encode("utf-8")).hexdigest()
    with store._lock(cursor.with_suffix(".lock")):
        state = store._load(cursor) if cursor.exists() else {"seen_through": "", "primed": False}
        _finish_selection(cursor, state, store)
        owner = _owner_path(cursor, rel)
        if owner.exists():
            current = store._load(owner)
            if current.get("kind") != kind or current.get("request") != code:
                return False
        previous = _receipt_path(cursor, "request", code)
        boundary_manifest = None
        if boundary_reason:
            # Only the indexer's own single-photo boundary quarantine can be reclaimed.
            from services.mech_pick_transfer import _review_key

            boundary_code = _review_key(rel)
            path = _receipt_path(cursor, "unmatched", boundary_code)
            if path.exists():
                held = store._load(path)
                if (held.get("reason") != boundary_reason or not held.get("shared_source")
                        or [Path(item) for item in held.get("files", [])] != [rel]):
                    return False
                boundary_manifest = path
        if previous.exists():
            receipt = store._load(previous)
            if (receipt.get("reason") or receipt.get("kind", "automatic") != kind
                    or [Path(item) for item in receipt.get("files", [])] != [rel]):
                return False
            if not owner.exists():
                store._save(owner, {"kind": kind, "request": code})
            if boundary_manifest:
                boundary_manifest.unlink(missing_ok=True)
            return True
        if boundary_reason or primary[1] <= state.get("seen_through", ""):
            # Legacy quarantines recorded paths in a per-request manifest rather
            # than the owner index. A restored old file must stay in review.
            for manifest in (cursor.with_suffix("") / "unmatched").glob("*/*.json"):
                if manifest != boundary_manifest and any(Path(item) == rel for item in store._load(manifest)["files"]):
                    return False
        _commit_selection(cursor, state, store, code, {"files": [str(rel)], "kind": kind})
        if boundary_manifest:
            boundary_manifest.unlink(missing_ok=True)
        return True


def reserved_files(root, dest, request_id):
    """Read only the durable source selection for an interrupted PLC request."""
    cursor = _cursor_path(root, dest)
    code = hashlib.sha256(str(request_id).encode("utf-8")).hexdigest()
    store = _archive_services()
    with store._lock(cursor.with_suffix(".lock")):
        if cursor.is_file():
            _finish_selection(cursor, store._load(cursor), store)
        path = _receipt_path(cursor, "request", code)
        if path.is_file():
            receipt = store._load(path)
            if not receipt.get("reason"):
                return list(receipt["files"])
    return []


def _capture_paused():
    marker = os.environ.get("JUSHEN_CAPTURE_PAUSE_FILE")
    return bool(marker and Path(marker).is_file())


def _select_request(root, dest, request_id, items, count, *, accept_since=None,
                    require_baseline=False):
    """Persist this exact selection before copying, so retries cannot acquire a later group."""
    path = _cursor_path(root, dest)
    store = _archive_services()
    code = hashlib.sha256(str(request_id).encode("utf-8")).hexdigest()
    with store._lock(path.with_suffix(".lock")):
        state = store._load(path) if path.exists() else {"seen_through": "", "primed": False}
        _finish_selection(path, state, store)
        items = sorted(items, key=lambda pair: pair[0])
        previous = _receipt_path(path, "request", code)
        receipt = store._load(previous) if previous.is_file() else None
        held = bool(receipt and receipt.get("mech_hold"))
        baseline_ready = state.get("primed", False)
        missing_groups = state.get("mech_missing_groups", 0)
        if receipt is None and require_baseline and not baseline_ready:
            # The listening-session baseline is still scanning. Do not reserve a
            # partial batch or advance the cursor before its boundary is known.
            log("NOT_ENOUGH_GROUPS：等待海康启动基线完成")
            return None
        # A shutter may have been put on hold while its scan was in flight.
        # Its finished inventory can account for missed groups, but can never bind to this key.
        if receipt is None or (held and baseline_ready and missing_groups):
            fresh = [(s, p) for s, p in items if s > state["seen_through"] and
                     (not accept_since or s >= accept_since) and not _owner_path(path, p.relative_to(root)).is_file()]
            if not fresh or (baseline_ready and len(fresh) < count) or (missing_groups and not baseline_ready):
                if held:
                    log("AMBIGUOUS_CAPTURE:" + receipt["reason"])
                    return []
                if not baseline_ready:
                    store._save(path, state)
                return None
            receipt = {"files": [str(p.relative_to(root)) for s, p in fresh]}
            if missing_groups:
                # With no camera-side PLC key, even a single new image may belong to an older pallet.
                # Keep this entire batch for review, then count distinct shutters at this boundary.
                observed = len({stamp for stamp, _ in fresh})
                expected = missing_groups if held else missing_groups + 1
                remaining = max(0, expected - observed)
                state["mech_missing_groups"] = remaining
                receipt["reason"] = (f"待匹配的叉取信号共 {expected} 次，本次扫描发现 {observed} 个新拍摄时刻，"
                                     f"本批照片待匹配，仍缺 {remaining} 组")
                receipt["quarantine"] = True
            elif not baseline_ready or len(fresh) != count:
                receipt["reason"] = "源目录尚无启动基线" if not baseline_ready else f"期望 {count} 组，观察到 {len(fresh)} 组"
                receipt["quarantine"] = baseline_ready
            state["seen_through"] = fresh[-1][0]
            _commit_selection(path, state, store, code, receipt)
        if "reason" in receipt:
            log("AMBIGUOUS_CAPTURE:" + receipt["reason"])
            return []
        return [Path(root) / p for p in receipt["files"]]


def pull_latest_group(*, host: str, user: str, password: str, source: str,
                      dest: Path, stable_s: float = 1.0, request_id=None, since=None) -> None:
    """信号触发的单次拉取：只取最新一组完整梅卡照片，拷完打印 GROUP_READY。

    一组 = 同一个时间戳的 rgb / depth / flange_pose / property 四个文件。
    只检查工控机当前最新的拍摄。完整组不重复拉，缺件可重试，不回退去取历史照片。
    EyeInHand 标定文件是固定的，本地缺才补拷，不参与"最新"判定。
    """
    root = Path(source)
    dest = Path(dest)
    dest.mkdir(parents=True, exist_ok=True)
    with MechScanProgress(root, "梅卡叉取", log) as progress:
        if not auth(host, user, password, source):
            log("认证没通过，已停止拉取。")
            raise SystemExit(1)
        if not root.is_dir():
            log(f"源目录打不开：{source}")
            raise SystemExit(1)
        if _capture_paused():
            return
        files = _all_files(root, strict=bool(request_id), progress=progress)
    if not scan_acknowledged():
        return
    local = _all_files(dest) if dest.is_dir() and not request_id else []
    latest_local = max((m.group(1) for p in local for m in (RGB_STAMP.fullmatch(p.name),) if m),
                       default='')
    rgbs = sorted(((m.group(1), p) for p in files
                   for m in (RGB_STAMP.fullmatch(p.name),) if m), key=lambda item: item[0])
    if _capture_paused():
        return
    if request_id:
        selected = _select_request(root, dest, request_id, rgbs, 1, accept_since=since)
        if not selected:
            if selected is None:
                log("NO_NEW_GROUP：等待本次触发的新照片")
            return
        rgbs = [(s, p) for s, p in rgbs if p in selected]
    if not rgbs or (not request_id and rgbs[-1][0] < latest_local):
        log("NO_NEW_GROUP：工控机上没有本地尚未拉取的新照片组")
        return
    stamp, rgb = rgbs[-1]
    if len(rgbs) > 1 and rgbs[-2][0] == stamp:
        log(f"NO_NEW_GROUP：{stamp} 对应多个 RGB 文件，无法确定本次照片")
        return
    color_dir = next((p for p in rgb.parents if p.name.endswith('-color')), rgb.parent)
    serial = color_dir.name[:-6] if color_dir.name.endswith('-color') else ''
    bundle_root = color_dir.parent
    log(f"选定最新照片组：{stamp}（{color_dir.name}）")

    def siblings(name: str, suffixes: tuple[str, ...]) -> list[Path]:
        return [p for p in files if p.stem == name and p.suffix.lower() in suffixes
                and (p == rgb or _under(p, bundle_root))]

    depth = siblings(f'depth_image_{stamp}', ('.png', '.tiff', '.tif'))
    pose = siblings(f'flange_pose_{stamp}', ('.json',))
    prop = siblings(f'property_{stamp}', ('.json',))
    if (len(depth), len(pose), len(prop)) != (1, 1, 1):
        log(f"NO_NEW_GROUP：{stamp} 缺件或存在重名配套文件"
            f"（depth={len(depth)} pose={len(pose)} property={len(prop)}）")
        return
    group = [rgb, depth[0], pose[0], prop[0]]
    if not request_id and all((dest / p.relative_to(root)).is_file() for p in group):
        log(f"NO_NEW_GROUP：最新照片组 {stamp} 已在本地")
        return
    calibration = [p for p in files if 'EyeInHand' in p.parent.name
                   and p.suffix.lower() in ('.json', '.txt')]
    if serial:
        calibration = [p for p in calibration if serial in p.parent.name]

    for attempt in range(5):
        signatures = {p: signature(p) for p in group}
        if stable_s <= 0:
            break
        time.sleep(stable_s)
        if all(signature(p) == sig for p, sig in signatures.items()):
            break
        log("照片组还在写入，重新等待...")
    else:
        log("NO_NEW_GROUP：照片组持续变化，未拷贝")
        return

    copied: list[str] = []
    for source_file in group + calibration:
        if _capture_paused():
            return
        rel = str(source_file.relative_to(root))
        target_file = dest / rel
        if target_file.exists() and (not request_id or signature(target_file) == signature(source_file)):
            continue
        target_file.parent.mkdir(parents=True, exist_ok=True)
        tmp = target_file.parent / f'.fetch-{os.getpid()}-{target_file.name}.part'
        try:
            shutil.copy2(source_file, tmp)
            if signature(source_file) != signatures.get(source_file, signature(source_file)):
                tmp.unlink(missing_ok=True)
                log(f"拷贝过程中文件变化，跳过：{rel}")
                continue
            os.replace(tmp, target_file)
        except OSError as exc:
            tmp.unlink(missing_ok=True)
            log(f"拷贝失败：{rel}（{exc}）")
            continue
        copied.append(rel)
        log(f"已拉取：{rel}")
    if not all((dest / p.relative_to(root)).is_file() and
               (not request_id or signature(dest / p.relative_to(root)) == signatures[p]) for p in group):
        log("NO_NEW_GROUP：四件套未能全部落地")
        return
    log('GROUP_READY:' + stamp + '|' + '|'.join(str(p.relative_to(root)) for p in group))
    log(f"单次拉取完成，新拷 {len(copied)} 个文件")


def _under(path: Path, folder: Path) -> bool:
    try:
        path.relative_to(folder)
        return True
    except ValueError:
        return False


def _hik_group_modules():
    """延迟导入项目内的海康配组纯函数（只依赖标准库），保持单一真源。"""
    import sys
    root = Path(__file__).resolve().parents[1]
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from services import hik_corner_groups as hik
    return hik


def _hik_tiff_converter():
    """延迟导入 intensity TIFF→JPG 转换（依赖 cv2，失败不影响拉取主流程）。"""
    import sys
    root = Path(__file__).resolve().parents[1]
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from services import hik_tiff_converter
    return hik_tiff_converter


def _copy_one(source_file: Path, root: Path, dest: Path, sig=None) -> bool:
    """原子拷一个文件；本地已存在直接返回 True，失败返回 False。"""
    rel = str(source_file.relative_to(root))
    target = dest / rel
    if target.exists() and (sig is None or signature(target) == sig):
        return True
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.parent / f'.fetch-{os.getpid()}-{target.name}.part'
    try:
        shutil.copy2(source_file, tmp)
        if sig is not None and signature(source_file) != sig:
            tmp.unlink(missing_ok=True)
            return False
        os.replace(tmp, target)
    except OSError as exc:
        tmp.unlink(missing_ok=True)
        log(f"  拷贝失败：{rel}（{exc}）")
        return False
    log(f"  已拉取：{rel}")
    return True


def _metric_depth(group):
    # HIK exports some "Depth" files as colour/8-bit previews. These cannot
    # drive a 3D result; acquire the organised PLY before signalling ready.
    for value in group["depth"]:
        path = Path(value)
        if path.suffix.casefold() == ".png":
            with path.open("rb") as stream:
                header = stream.read(26)
            if len(header) == 26 and header[:8] == b"\x89PNG\r\n\x1a\n" and header[24:26] == bytes([16, 0]):
                return True
    return False


def pull_latest_groups_hik(*, host: str, user: str, password: str, source: str,
                           dest: Path, count: int, stable_s: float = 1.0,
                           gap_s: float = 10.0, request_id=None, since=None) -> None:
    """整车信号齐后单次拉取：取工控机上最新 count 组海康角点照片。

    一组 = 秒级 stamp 相近（间隔<=gap_s）的 intensity / Depth / PLY / XYZ。
    intensity+Depth+XYZ 先拷完就打印 HIK_GROUPS_READY，界面立即登记并开算；
    PLY（现场单个约 243MB）随后在同一进程后台继续拷，拉完打印 PLY_DONE，不挡主流程。
    本地已有的 stamp 组跳过，防止把上一车的照片重复绑到本车。
    """
    root = Path(source)
    dest = Path(dest)
    dest.mkdir(parents=True, exist_ok=True)
    if not auth(host, user, password, source):
        log("认证没通过，已停止拉取。")
        raise SystemExit(1)
    if not root.is_dir():
        log(f"源目录打不开：{source}")
        raise SystemExit(1)

    if _capture_paused():
        return
    hik = _hik_group_modules()
    # 只递归最新日期文件夹，避免整棵共享树逐个日期扫描；相对路径基准仍是 root。
    only_dir = latest_date_dir(root, _DATE_DIR_HIK)
    files = _all_files(root, strict=bool(request_id), only_dir=only_dir)
    groups = hik.group_captures(files, gap_s=gap_s)
    local = _all_files(dest) if dest.is_dir() and not request_id else []
    have = {str(p.relative_to(dest)) for p in local}

    fresh = []
    for group in groups:
        if not group['intensity']:
            continue
        rel = str(Path(group['intensity'][0]).relative_to(root))
        if rel in have:
            continue
        fresh.append(group)
    if _capture_paused():
        return
    if request_id:
        primary = dict((p, stamp) for stamp, p in _primary_images(files, "hik"))
        items = [(stamp, p) for p, stamp in primary.items()]
        selected_files = _select_request(root, dest, request_id, items, count,
                                         accept_since=since, require_baseline=True)
        if not selected_files:
            if selected_files is None:
                log(f"NOT_ENOUGH_GROUPS：等待本次 {count} 个角点")
            return
        chosen = set(selected_files)
        selected = [g for g in groups if any(Path(p) in chosen for p in g["intensity"])]
        if len(selected) != count or any(len(g["intensity"]) != 1 for g in selected):
            log("AMBIGUOUS_CAPTURE:角点组边界不唯一")
            return
    elif len(fresh) < count:
        log(f'NOT_ENOUGH_GROUPS：需要 {count} 组，工控机上只有 {len(fresh)} 组未拉过的新组')
        return
    else:
        selected = fresh[-count:]
    log(f"选定最新 {len(selected)} 组：{[g['stamp'] for g in selected]}")

    quick = [Path(p) for group in selected
             for kind in ('intensity', 'depth', 'xyz') for p in group[kind]]
    if request_id:
        for group in selected:
            xyz_map = any(Path(p).suffix.casefold() in (".json", ".txt") for p in group["xyz"])
            if group["ply"] and not xyz_map and not _metric_depth(group):
                quick.extend(Path(p) for p in group["ply"])
    signatures: dict[Path, tuple[int, int]] = {}
    for attempt in range(5):
        signatures = {p: signature(p) for p in quick}
        if stable_s <= 0:
            break
        time.sleep(stable_s)
        if all(signature(p) == sig for p, sig in signatures.items()):
            break
        log("照片组还在写入，重新等待...")
    else:
        log("NOT_ENOUGH_GROUPS：照片组持续变化，未拷贝")
        return
    if not all(not _capture_paused() and _copy_one(p, root, dest, signatures.get(p)) for p in quick):
        log("NOT_ENOUGH_GROUPS：快速三件套未能全部落地")
        return

    # intensity TIFF → JPG（仿雷达 ITL→PCD）：落地即转，回执里改用 jpg 路径，
    # 界面登记与算法读入就自动走 jpg，无需人工干预。只换编码、尺寸与像素位置不变，
    # 且逐图与同组 Depth 核对尺寸，保证二维角点像素坐标能一一对应到深度图。
    # 任何失败都回退到原 TIFF（算法本就支持 tiff），不挡主流程。
    converted: dict[str, str] = {}
    try:
        converter = _hik_tiff_converter()
        for group in selected:
            for landed, jpg in converter.convert_group(group, root=root, dest=dest).items():
                converted[landed] = str(Path(jpg).relative_to(dest))
        if converted:
            log(f'intensity TIFF→JPG 已转换 {len(converted)} 张（尺寸与 Depth 核对通过）')
    except Exception as exc:
        log(f'intensity TIFF→JPG 转换不可用，沿用原 TIFF：{type(exc).__name__}: {exc}')

    manifest = []
    for group in selected:
        # PLY 也带相对路径：后台落地后算法能找到；登记时若还没落地会按 Depth 降级。
        paths = []
        for kind in ('intensity', 'depth', 'xyz', 'ply'):
            for p in group[kind]:
                rel = str(Path(p).relative_to(root))
                if kind == 'intensity':
                    landed = str((dest / rel).resolve())
                    rel = converted.get(landed, rel)
                paths.append(rel)
        manifest.append(group['stamp'] + '|' + ','.join(paths))
    log('HIK_GROUPS_READY:' + str(len(selected)) + '|' + ';'.join(manifest))

    plies = [Path(p) for group in selected for p in group['ply'] if Path(p) not in quick]
    if not plies:
        log("PLY_DONE：本批无需后台补拷 PLY")
        return
    log(f"后台拉取 {len(plies)} 个 PLY（现场单个约 243MB），不挡登记与计算...")
    for p in plies:
        if _capture_paused():
            return
        _copy_one(p, root, dest)
    log('PLY_DONE')

