"""Read a Mech share's RGB names independently of preview and bulk file transfers."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic

from scripts.camera_sync_core import RGB_STAMP
from services.mech_fetch_process import MECH_SCAN_TIMEOUT_SECONDS, wait_for_mech_capture


def _cache_file(source, stage):
    identity = hashlib.sha256(os.path.abspath(source).casefold().encode('utf-8')).hexdigest()
    return Path(stage) / '.mech-index' / (identity + '.json')


def _read_index(path):
    with path.open(encoding='utf-8') as stream:
        return json.load(stream)


def _images(snapshot):
    names = dict(snapshot['branch_images'])
    for directory, leaf in snapshot['leaves'].items():
        for name, stamp in leaf['images'].items():
            names[(Path(directory) / name).as_posix()] = stamp
    return names


def write_mech_index(source, stage, result, *, full, progress):
    """Produce one complete directory inventory. An unreadable branch invalidates the pass."""
    root = Path(source)
    previous = {}
    if not full:
        try:
            previous = _read_index(_cache_file(root, stage))['leaves']
        except (FileNotFoundError, ValueError, KeyError, TypeError):
            # The cache is only a listing accelerator; absence requires a complete read.
            previous = {}
    # Enumerate current and previous camera days every pass, even on servers with
    # coarse directory timestamps. Date selection never uses the receiver's clock.
    dates = sorted({day for leaf in previous.values() for day in leaf['days']})
    active_days = set(dates[-2:])
    leaves = {}
    branch_images = {}
    progress.stage = '正在清点梅卡彩色图'

    def visit(folder, relative, directory_mtime=None):
        directory = relative.as_posix()
        progress.folder = str(folder)
        cached = previous.get(directory)
        if (cached is not None and cached['days'] and directory_mtime is not None
                and cached['mtime'] == directory_mtime and active_days.isdisjoint(cached['days'])):
            leaves[directory] = cached
            progress.files += len(cached['images'])
            progress.directories += 1
            return

        children = []
        images = {}
        with os.scandir(folder) as entries:
            for entry in entries:
                if entry.name.startswith(('$', '.', '~$')) or entry.is_symlink():
                    continue
                if entry.is_dir(follow_symlinks=False):
                    stat = entry.stat(follow_symlinks=False)
                    # Do not follow Windows junctions or other reparse directories.
                    if getattr(stat, 'st_file_attributes', 0) & 0x400:
                        continue
                    children.append((entry.path, relative / entry.name, stat.st_mtime_ns))
                else:
                    progress.files += 1
                    match = RGB_STAMP.fullmatch(entry.name)
                    if match and entry.is_file(follow_symlinks=False):
                        images[entry.name] = match[1]
        progress.directories += 1
        if children:
            branch_images.update({(relative / name).as_posix(): stamp for name, stamp in images.items()})
            cameras = {child.name.casefold()[:-6] for _, child, _ in children
                       if child.name.casefold().endswith('-color')}
            for child, path, mtime in children:
                # These are payload siblings of a positively identified Mech
                # color tree. Unknown/renamed directories and flat dumps are
                # still enumerated, including when there is no color sibling.
                label = path.name.casefold()
                if cameras and (label == 'properties' or any(
                        label in (camera + '-depth', camera + '-flange_pose')
                        or label.startswith(camera + '-eyeinhand-') for camera in cameras)):
                    continue
                visit(child, path, mtime)
        else:
            leaves[directory] = dict(mtime=directory_mtime, days=sorted({s[:8] for s in images.values()}),
                                     images=images)

    visit(root, Path('.'))
    snapshot = dict(branch_images=branch_images, leaves=leaves)
    with Path(result).open('w', encoding='utf-8') as stream:
        json.dump(snapshot, stream, ensure_ascii=False, separators=(',', ':'))


def scan_mech_index(source, stage, cancel_event, report, *, full=False):
    """Return {relative RGB path: camera timestamp} or raise without publishing a partial pass."""
    from config import CAMERA_SHARE_PASSWORD, CAMERA_SHARE_USER

    if cancel_event.is_set():
        raise InterruptedError('已停止监听')
    cache = _cache_file(source, stage)
    cache.parent.mkdir(parents=True, exist_ok=True)
    script = Path(__file__).resolve().parents[1] / 'scripts' / 'camera_sync_mech.py'
    env = os.environ.copy()
    env.update(JUSHEN_MECH_SCAN_ACK='1', PYTHONIOENCODING='utf-8')
    if CAMERA_SHARE_PASSWORD:
        env.setdefault('MECH_SMB_PASSWORD', CAMERA_SHARE_PASSWORD)

    with TemporaryDirectory(dir=cache.parent, prefix='scan-') as folder:
        result = Path(folder) / 'inventory.json'
        command = [sys.executable, '-u', str(script), '--index-mech', '--source', str(source),
                   '--dest', str(stage), '--index-result', str(result)]
        if full:
            command.append('--index-full')
        if CAMERA_SHARE_USER:
            command.extend(('--user', CAMERA_SHARE_USER))
        deadline = monotonic() + MECH_SCAN_TIMEOUT_SECONDS
        process = subprocess.Popen(command, cwd=script.parent.parent, env=env, stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                   encoding='utf-8', errors='replace', bufsize=1,
                                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        outcome, _, _ = wait_for_mech_capture(process, None, report, deadline, cancel_event=cancel_event,
                                              index_progress=True)
        if outcome in ('scan_timeout', 'cancelled'):
            # Windows releases a killed scan's open temporary file at process exit.
            process.wait(timeout=5)
        if outcome == 'cancelled' or cancel_event.is_set():
            raise InterruptedError('已停止监听')
        if outcome == 'scan_timeout':
            raise TimeoutError(f'梅卡目录清点连续 {MECH_SCAN_TIMEOUT_SECONDS} 秒没有进展，保留上次完整记录')
        if outcome != 'index_ready':
            raise OSError('梅卡目录清点未完整结束')
        images = _images(_read_index(result))
        os.replace(result, cache)
        return images
