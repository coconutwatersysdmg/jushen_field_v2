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
import shutil
import socket
import subprocess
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
