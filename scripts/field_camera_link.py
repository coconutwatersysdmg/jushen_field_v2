# -*- coding: utf-8 -*-
"""现场相机工控机文件夹诊断与同步工具。

两台相机工控机（海康 10.11.207.114 / 梅卡 10.11.207.111）跟雷达一样，
拉照片走 SMB（445 端口），与远程桌面（3389）、AnyDesk 无关。AnyDesk 只用来
"进门"配置共享，不提供程序可读的文件通道。

子命令：
  probe  探测端口、SMB 认证、扫描共享目录下的照片文件夹（现场找路径用）
  sync   持续同步新照片到本地目录（稳定检测 + 原子发布，不覆盖同名）

密码不写进脚本和仓库：配置里给环境变量名，运行时从环境变量读。
用法见项目根目录《现场相机接入执行计划.md》。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = Path(__file__).resolve().with_name("field_camera_links.json")
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".hibag"}


def log(message: str) -> None:
    print(f"[{datetime.now():%Y-%m-%d %H:%M:%S}] {message}", flush=True)


def load_config(path: Path) -> dict:
    if not path.is_file():
        raise SystemExit(f"配置文件不存在：{path}\n请先复制 field_camera_links.example.json 并填写。")
    return json.loads(path.read_text(encoding="utf-8-sig"))


def resolve_password(device_cfg: dict) -> str:
    env_name = device_cfg.get("password_env") or ""
    password = os.getenv(env_name, "") if env_name else device_cfg.get("password", "")
    if not password:
        log(f"警告：{env_name or 'password'} 未设置，将尝试无凭据访问（大概率失败）。")
    return password


def test_port(host: str, port: int, timeout: float = 2.0) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def smb_authenticate(share_root: str, user: str, password: str, host: str = "") -> bool:
    """用 net use 建立 SMB 会话；凭据不打印到日志。host 为空时从 share_root 解析。"""
    if not share_root.startswith("\\\\"):
        return True  # 本地路径无需认证
    if not host:
        match = re.match(r"^\\\\([^\\]+)\\", share_root)
        host = match.group(1) if match else ""
    target = f"\\\\{host}\\IPC$" if host else share_root
    cmd = ["net.exe", "use", target, "/delete", "/y"]  # 先清旧会话避免账号冲突
    subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    if user:
        cmd = ["net.exe", "use", target, f"/user:{user}", password] if password else ["net.exe", "use", target, f"/user:{user}"]
    else:
        cmd = ["net.exe", "use", target]
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=25)
    if result.returncode == 0:
        log(f"SMB 认证成功：{target}")
        return True
    log(f"SMB 认证失败（net use exit={result.returncode}）：{result.stderr.strip()[:200]}")
    return False


def is_accessible(path: str) -> bool:
    try:
        return Path(path).is_dir()
    except OSError:
        return False


def scan_photo_dirs(root: str, max_depth: int, top: int) -> list[dict]:
    """递归找含照片的目录，按照片数量和最新时间排序；现场不知道存哪时用。"""
    found: list[dict] = []
    root_path = Path(root)
    if not root_path.is_dir():
        return found

    def walk(folder: Path, depth: int) -> None:
        if depth > max_depth:
            return
        try:
            entries = list(folder.iterdir())
        except OSError:
            return
        images = [p for p in entries if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES]
        if images:
            newest = max((p.stat().st_mtime for p in images), default=0)
            found.append({
                "path": str(folder),
                "image_count": len(images),
                "newest": datetime.fromtimestamp(newest).isoformat(timespec="seconds"),
                "sample": sorted(p.name for p in images)[-3:],
            })
        for child in entries:
            if child.is_dir() and not child.name.startswith("$"):
                walk(child, depth + 1)

    walk(root_path, 0)
    found.sort(key=lambda x: (x["image_count"], x["newest"]), reverse=True)
    return found[:top]


def cmd_probe(args: argparse.Namespace) -> None:
    cfg = load_config(args.config)
    devices = [args.device] if args.device else list(cfg)
    for name in devices:
        device_cfg = cfg.get(name)
        if not device_cfg:
            log(f"配置中没有设备 {name}，跳过")
            continue
        host = device_cfg.get("host", "")
        log(f"===== {name} ({host}) =====")
        for port, label in ((445, "SMB"), (3389, "RDP")):
            state = "通" if test_port(host, port) else "不通"
            log(f"{label} {port}：{state}")
        password = resolve_password(device_cfg)
        candidates = list(device_cfg.get("share_candidates") or [])
        if device_cfg.get("share"):
            candidates.insert(0, device_cfg["share"])
        reachable = []
        for share in candidates:
            ok = is_accessible(share)
            log(f"共享路径 {'可访问' if ok else '不可访问'}：{share}")
            if ok:
                reachable.append(share)
        if not reachable and candidates:
            smb_root = re.match(r"^(\\\\[^\\]+\\[^\\]+)", candidates[0])
            smb_authenticate(smb_root.group(1) if smb_root else candidates[0],
                             device_cfg.get("user", ""), password, host)
            reachable = [s for s in candidates if is_accessible(s)]
        for share in reachable:
            log(f"--- 扫描 {share}（深度 {args.depth}）---")
            for item in scan_photo_dirs(share, args.depth, args.top):
                log(f"  {item['path']}  照片={item['image_count']}  最新={item['newest']}  例：{', '.join(item['sample'])}")
        if not reachable:
            log("  未找到可访问共享：确认工控机已开启文件共享、防火墙放行 445，或先修正 share_candidates。")


def stable_signature(path: Path) -> tuple:
    stat = path.stat()
    return (stat.st_size, stat.st_mtime_ns)


def cmd_sync(args: argparse.Namespace) -> None:
    cfg = load_config(args.config)
    devices = [args.device] if args.device else list(cfg)
    for name in devices:
        device_cfg = cfg.get(name)
        if not device_cfg:
            continue
        source = device_cfg.get("share", "")
        dest = Path(device_cfg.get("dest", ""))
        if not source or not dest:
            log(f"{name}：share 或 dest 未配置，跳过")
            continue
        dest.mkdir(parents=True, exist_ok=True)
        host = device_cfg.get("host", "")
        password = resolve_password(device_cfg)
        if source.startswith("\\\\") and not is_accessible(source):
            smb_root = re.match(r"^(\\\\[^\\]+\\[^\\]+)", source)
            smb_authenticate(smb_root.group(1) if smb_root else source,
                             device_cfg.get("user", ""), password, host)
        if not is_accessible(source):
            log(f"{name}：源目录不可访问 {source}，本轮跳过")
            continue
        suffixes = {s.lower() for s in device_cfg.get("suffixes", sorted(IMAGE_SUFFIXES))}
        interval = float(device_cfg.get("interval_s", 5))
        stable_seconds = float(device_cfg.get("stable_s", 2))
        # pending[name] = [签名, 首次见到该签名的时刻]：签名持续 stable_s 不变才算写完
        # copied[name]  = 已发布文件的签名（签名变化说明同名被重拍）
        pending: dict[str, list] = {}
        copied: dict[str, list] = {}
        state_path = dest.parent / f".{name}_sync_state.json"
        if state_path.is_file():
            try:
                state = json.loads(state_path.read_text(encoding="utf-8"))
                pending = state.get("pending", {})
                copied = state.get("copied", {})
            except (ValueError, OSError):
                pass
        # 启动时把已有文件作为基线，不重新拉历史照片
        for existing in dest.iterdir():
            if existing.is_file() and existing.suffix.lower() in suffixes:
                copied.setdefault(existing.name, ["baseline", 0])
        log(f"{name}：开始同步 {source} -> {dest}（每 {interval}s，稳定 {stable_seconds}s，最多 {args.once or '无限'} 轮）")
        rounds = 0
        while args.once is None or rounds < args.once:
            rounds += 1
            now = time.time()
            try:
                for file in Path(source).iterdir():
                    if not file.is_file() or file.suffix.lower() not in suffixes:
                        continue
                    sig = list(stable_signature(file))
                    if copied.get(file.name) == sig:
                        continue  # 已同步且文件未变
                    entry = pending.get(file.name)
                    if not entry or entry[0] != sig:
                        pending[file.name] = [sig, now]  # 新文件或签名刚变，重新计时
                        continue
                    if now - float(entry[1]) < stable_seconds:
                        continue  # 还没稳定够
                    # 稳定足够：复制时再校验一次签名，防止复制途中又写
                    tmp = dest / f".sync-{os.getpid()}-{rounds}-{file.name}.tmp"
                    shutil.copy2(file, tmp)
                    if list(stable_signature(file)) != sig:
                        tmp.unlink(missing_ok=True)
                        pending[file.name] = [list(stable_signature(file)), now]
                        continue
                    target = dest / file.name
                    if target.exists():
                        tmp.unlink(missing_ok=True)  # 同名已存在不覆盖（现场需保证文件名唯一）
                    else:
                        os.replace(tmp, target)
                        log(f"{name}：已同步 {file.name}")
                    copied[file.name] = sig
                    pending.pop(file.name, None)
                state_path.write_text(json.dumps({"pending": pending, "copied": copied}, ensure_ascii=False), encoding="utf-8")
            except OSError as exc:
                log(f"{name}：扫描失败：{exc}")
            if args.once is None:
                time.sleep(interval)


def main() -> None:
    parser = argparse.ArgumentParser(description="现场相机工控机文件夹诊断与同步")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="配置文件路径")
    sub = parser.add_subparsers(dest="command", required=True)

    p_probe = sub.add_parser("probe", help="探测端口/认证/照片目录")
    p_probe.add_argument("--device", choices=("hik", "mech"), help="只测一台，默认全部")
    p_probe.add_argument("--depth", type=int, default=4, help="扫描目录深度")
    p_probe.add_argument("--top", type=int, default=8, help="最多显示几个照片目录")
    p_probe.set_defaults(func=cmd_probe)

    p_sync = sub.add_parser("sync", help="持续同步照片")
    p_sync.add_argument("--device", choices=("hik", "mech"), help="只同步一台，默认全部")
    p_sync.add_argument("--once", type=int, help="只跑 N 轮后退出（调试用）")
    p_sync.set_defaults(func=cmd_sync)

    args = parser.parse_args()
    try:
        args.func(args)
    except KeyboardInterrupt:
        log("已手动停止")
    except Exception as exc:
        log(f"错误：{type(exc).__name__}: {exc}")
        sys.exit(1)


if __name__ == "__main__":
    main()
