# -*- coding: utf-8 -*-
"""照片"取最新"对应的受控队列。

甲方口径：现场拍照后直接取最新图片对应角点/托盘。但"最新"必须可追溯，
否则一张照片被两个角点抢、或拍照顺序与流程顺序不一致就会错配。本模块只做
一件事：把本地目录里的照片按到达顺序（文件时间）排成队列，谁被取走留痕，
失败可放回。真正的绑定仍走 ui.receive_hik_capture / receive_mech_capture，
由那里写库、刷新界面、触发算法——核心流程一行不改。

梅卡照片自带时间戳配对（rgb_image_时间戳 + flange_pose/depth_image），
优先用 services.mech_field_samples.load_field_samples 读整套 bundle；
海康照片若无命名规则，才退化为"按到达顺序取最早未消费的一张"。
"""
from __future__ import annotations

import json
from pathlib import Path

from config import CAMERA_HIK_DIR, CAMERA_MECH_DIR, DATA_ROOT
from services.camera_pose_runtime import image_signature

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".hibag"}
STATE_PATH = DATA_ROOT / "camera_photo_binder_state.json"


class PhotoQueue:
    """按文件时间排序的照片队列，消费留痕、可回放。

    一致性保证：
    - 已消费的照片（含签名）不会再次发给第二个角点/托盘；
    - 文件被替换（签名变化）视为新照片，重新入队；
    - 绑定失败可 release，同一张照片可重新绑定。
    """

    def __init__(self, state_path: Path = STATE_PATH):
        self.state_path = state_path
        self._consumed: dict[str, list] = {}
        self._load()

    def _load(self) -> None:
        if self.state_path.is_file():
            try:
                self._consumed = json.loads(self.state_path.read_text(encoding="utf-8"))
            except (ValueError, OSError):
                self._consumed = {}

    def _save(self) -> None:
        self.state_path.parent.mkdir(parents=True, exist_ok=True)
        self.state_path.write_text(
            json.dumps(self._consumed, ensure_ascii=False, indent=2), encoding="utf-8")

    @staticmethod
    def _paths(folder: Path) -> list[Path]:
        if not folder.is_dir():
            return []
        files = [p for p in folder.iterdir()
                 if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES]
        return sorted(files, key=lambda p: (p.stat().st_mtime_ns, p.name))

    def pending(self, device: str) -> list[dict]:
        """列出尚未消费的照片（含签名），供现场核对拍照顺序。"""
        folder = CAMERA_HIK_DIR if device == "hik" else CAMERA_MECH_DIR
        result = []
        for path in self._paths(folder):
            key = str(path.resolve())
            try:
                sig = image_signature(path)
            except OSError:
                continue
            if self._consumed.get(key) != [sig]:
                result.append({"path": key, "name": path.name, "signature": sig,
                               "mtime_ns": path.stat().st_mtime_ns})
        return result

    def take(self, device: str) -> Path | None:
        """取最早一张未消费照片并标记；无照片返回 None。"""
        pending = self.pending(device)
        if not pending:
            return None
        chosen = pending[0]
        self._consumed[chosen["path"]] = [chosen["signature"]]
        self._save()
        return Path(chosen["path"])

    def release(self, path, device: str) -> None:
        """绑定失败时放回队列，下次仍可取到。"""
        key = str(Path(path).resolve())
        folder = CAMERA_HIK_DIR if device == "hik" else CAMERA_MECH_DIR
        if Path(key).parent.resolve() != folder.resolve():
            raise ValueError("只能放回该设备监控目录内的照片")
        self._consumed.pop(key, None)
        self._save()

    def reset(self, device: str | None = None) -> None:
        """现场重拍或顺序错乱时清空消费记录（不删除照片文件）。"""
        if device is None:
            self._consumed = {}
        else:
            folder = (CAMERA_HIK_DIR if device == "hik" else CAMERA_MECH_DIR).resolve()
            self._consumed = {k: v for k, v in self._consumed.items()
                              if Path(k).parent.resolve() != folder}
        self._save()


def mech_bundles(folder: Path | None = None):
    """梅卡整套采集（RGB+深度+拍照位+标定）按时间戳排序，天然配对。"""
    from services.mech_field_samples import load_field_samples
    return load_field_samples(folder or CAMERA_MECH_DIR)
