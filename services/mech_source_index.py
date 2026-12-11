"""Read a Mech share's RGB names independently of preview and bulk file transfers."""
import hashlib
import json
import os
from pathlib import Path
import re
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


# 现场共享根目录形如 D:\深度学习图片采集\2026-12-10\相机目录\rgb_image_*.jpg。
# 只认 YYYY-MM-DD 的日期文件夹；按目录名排序，不使用接收端时钟。
_DATE_FOLDER = re.compile(r'^(\d{4})-(\d{2})-(\d{2})$')


def _active_date_folder(root):
    """返回按目录名排序的最新日期文件夹名；根目录不可读或没有日期目录时返回 None。"""
    try:
        entries = list(os.scandir(root))
    except OSError:
        return None
    dates = []
    for entry in entries:
        if not entry.is_dir(follow_symlinks=False) or entry.is_symlink():
            continue
        match = _DATE_FOLDER.fullmatch(entry.name)
        if not match:
            continue
        # 校验是合法日期，避免把类似 9999-99-99 的目录当成拍摄日期。
        try:
            from datetime import date
            date(int(match[1]), int(match[2]), int(match[3]))
        except ValueError:
            continue
        dates.append(entry.name)
    # YYYY-MM-DD 定宽，字符串序即时间序。
    return max(dates) if dates else None


def write_mech_index(source, stage, result, *, full, progress):
    """清点最新日期文件夹内的彩色图；历史日期与非日期目录一律不进。

    现场共享根目录按拍摄日期分成 YYYY-MM-DD 文件夹，程序按目录名挑最新的一个，
    只递归这一处。旧实现从根目录递归整棵树，几十上百个历史日期目录逐个 scandir，
    现场因此一直停在“正在清点”。照片相对路径仍以日期文件夹打头，与旧实现一致，
    绑定链路不受影响。日期选择只读目录名，不用接收端时钟。
    """
    root = Path(source)
    day = _active_date_folder(root)
    leaves = {}
    branch_images = {}
    progress.stage = '正在清点梅卡彩色图'

    def visit(folder, relative, directory_mtime=None):
        directory = relative.as_posix()
        progress.folder = str(folder)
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

    if day is not None:
        visit(root / day, Path(day))
    snapshot = dict(branch_images=branch_images, leaves=leaves)
    with Path(result).open('w', encoding='utf-8') as stream:
        json.dump(snapshot, stream, ensure_ascii=False, separators=(',', ':'))


def scan_mech_index(source, stage, cancel_event, report, *, full=False):
    """Return {relative RGB path: camera timestamp} or raise without publishing a partial pass."""
    from config import CAMERA_MECH_PASSWORD, CAMERA_MECH_USER

    if cancel_event.is_set():
        raise InterruptedError('已停止监听')
    cache = _cache_file(source, stage)
    cache.parent.mkdir(parents=True, exist_ok=True)
    script = Path(__file__).resolve().parents[1] / 'scripts' / 'camera_sync_mech.py'
    env = os.environ.copy()
    env.update(JUSHEN_MECH_SCAN_ACK='1', PYTHONIOENCODING='utf-8')
    # 梅卡只用自己的账号，绝不能被海康的全局配置覆盖。
    env['MECH_SMB_PASSWORD'] = CAMERA_MECH_PASSWORD
    env.pop('HIK_SMB_PASSWORD', None)

    with TemporaryDirectory(dir=cache.parent, prefix='scan-') as folder:
        result = Path(folder) / 'inventory.json'
        command = [sys.executable, '-u', str(script), '--index-mech', '--source', str(source),
                   '--dest', str(stage), '--index-result', str(result)]
        if full:
            command.append('--index-full')
        if CAMERA_MECH_USER:
            command.extend(('--user', CAMERA_MECH_USER))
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
