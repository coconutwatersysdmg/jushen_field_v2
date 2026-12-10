"""Transfer one already-claimed Mech RGB-D capture, preserving its vendor paths."""
from __future__ import annotations

import argparse
import json
import os
import time
from datetime import datetime
from pathlib import Path

from scripts.camera_sync_core import RGB_STAMP
from services.vehicle_archive import (
    _capture_scope, _digest, _load, _lock, _lock_dir, _safe_join, _save, archive_file,
)


def _relative_rgb(primary, stamp=None):
    rel = Path(primary)
    match = RGB_STAMP.fullmatch(rel.name)
    if rel.anchor or ".." in rel.parts or not match:
        raise ValueError(f"无效的梅卡原图相对路径 {primary}")
    if stamp is not None and match[1] != stamp:
        raise ValueError("认领的照片路径与拍摄时间戳不同")
    return rel


def _source_key(source, primary):
    return _digest(str(Path(os.path.abspath(source)) / primary).casefold())


def pick_stage(base_stage, source, primary):
    """Each capture has an immutable local calculation bundle, including calibration."""
    return Path(base_stage) / ".pick-files" / _source_key(source, _relative_rgb(primary))


def archive_state(root, source, primary):
    key = _digest("mech|" + str(Path(os.path.abspath(source)) / _relative_rgb(primary)).casefold())
    path = Path(root) / "_归档索引" / "采集" / (key + ".json")
    return _load(path).get("status", "queued") if path.is_file() else "queued"


def _review_key(primary):
    return _digest("mech-index-review|" + str(primary).casefold())


def queue_mech_review(source, stage, primary, reason):
    """Register a source-relative candidate for the existing background review archive."""
    from scripts.camera_sync_core import _cursor_path, _owner_path, _receipt_path
    rel = _relative_rgb(primary)
    cursor = _cursor_path(source, stage)
    key = _review_key(rel)
    path = _receipt_path(cursor, "unmatched", key)
    with _lock(cursor.with_suffix(".lock")):
        if not _owner_path(cursor, rel).is_file() and not path.is_file():
            _save(path, dict(files=[rel.as_posix()], reason=str(reason), shared_source=True))


def archive_manual_preview(db, source, base_stage, primary, stamp, run_id, pallet_seq, *, root=None):
    """Archive a confirmed placement capture; the operator records the observation separately."""
    from services.vehicle_archive import archive_camera_capture
    primary = _relative_rgb(primary, stamp)
    stage = pick_stage(base_stage, source, primary)
    photo = _safe_join(stage, primary)
    if not photo.is_file():
        raise FileNotFoundError("已指定的放置照片尚未传输完毕")
    mapping = archive_camera_capture(
        db, run_id=run_id, device="mech", phase="place",
        event_key=f"manual-place-{run_id}-{pallet_seq}", stamp=stamp, files=[photo],
        stage_root=stage, source_root=source, pallet_seq=pallet_seq, shared_source=True, root=root,
    )
    return Path(mapping[str(photo)])


def _unique(paths, label):
    paths = list(dict.fromkeys(paths))
    if not paths:
        raise FileNotFoundError(f"尚缺本次拍摄的{label}")
    if len(paths) > 1:
        raise ValueError(f"同次拍摄发现多份{label}，需核对：" + "、".join(str(p) for p in paths))
    return paths[0]


def _channel_file(source, folders, names, label, report):
    # Most exports mirror the color leaf under each channel, or store metadata
    # directly in the sibling root. Probe exact names before walking a channel.
    channel = folders[0]
    matches = [folder / name for folder in dict.fromkeys(folders) for name in names
               if (source / folder / name).is_file()]
    if not matches and (source / channel).is_dir() and channel.name:
        expected = {name.casefold() for name in names}
        def scan_error(exc):
            raise exc
        for here, dirs, files in os.walk(source / channel, onerror=scan_error):
            report("查找配套文件", str(here), 0, 0)
            dirs[:] = [d for d in dirs if not d.startswith((".", "$"))
                       and not (Path(here) / d).is_symlink()
                       and not getattr(os.path, "isjunction", lambda _: False)(Path(here) / d)]
            matches.extend((Path(here) / name).relative_to(source)
                           for name in files if name.casefold() in expected)
    return _unique(matches, label)


def _input_files(source, primary, stamp, report):
    scope, serial = _capture_scope(primary, "mech")
    leaf = primary.parent.relative_to(scope / (serial + "-color")) if serial else Path()
    files = [primary]
    missing = []
    for channel, basename, exts in (
        ("depth", "depth_image_", (".png", ".tif", ".tiff")),
        ("flange_pose", "flange_pose_", (".json",)),
        ("properties", "property_", (".json",)),
    ):
        name = serial + "-" + channel if serial and channel != "properties" else channel
        base = scope / name
        names = [basename + stamp + ext for ext in exts]
        folders = [base, base / leaf, primary.parent]
        report("查找配套文件", str(base), 0, 0)
        try:
            files.append(_channel_file(source, folders, names, channel, report))
        except FileNotFoundError as exc:
            missing.append(str(exc))

    # A versioned calibration belongs to this acquisition scope and camera.
    # A flat export can use its sole explicitly named camera calibration.
    cal_prefix = (serial + "-EyeInHand-").casefold() if serial else None
    # A date/round can contain camera channels while the shared calibration
    # stays in their parent's root. Only search outside the round for a known camera.
    scopes = (scope, *scope.parents) if serial else (scope,)
    for folder in scopes:
        report("查找本相机标定", str(folder), 0, 0)
        with os.scandir(source / folder) as entries:
            dirs = [folder / e.name for e in entries if
                    (e.name.casefold().startswith(cal_prefix) if cal_prefix else "-eyeinhand-" in e.name.casefold())
                    and e.is_dir(follow_symlinks=False)]
        if dirs:
            break
    if not dirs:
        missing.append("手眼标定目录")
    else:
        cal = _unique(dirs, "手眼标定目录")
        for name in ("intri_param.json", "extri_param.json"):
            if (source / cal / name).is_file():
                files.append(cal / name)
            else:
                missing.append(str(cal / name))
    return files, missing


def _signature(path):
    info = path.stat()
    if not info.st_size:
        raise OSError(f"源文件尚未写完 {path.name}")
    return (info.st_size, info.st_mtime_ns)


def restore_review_files(root, source, stage, primary, stamp, phase):
    """Reuse this exact exposure's verified local review copy, retaining its original share identity."""
    rel = _relative_rgb(primary, stamp)
    receipt = _lock_dir(root) / '待核对' / 'mech' / (_review_key(rel) + '.json')
    if not receipt.is_file():
        return None
    review = Path(root) / '_待核对' / 'mech' / _digest(str(source).casefold())[:16]
    index = _load(receipt)
    versions = index.get('observed', {})
    if rel.as_posix() not in versions or not _safe_join(review, rel).is_file():
        return None
    files = [rel]
    if phase == 'inputs':
        files, missing = _input_files(review, rel, stamp, lambda *_: None)
        if missing:
            return None
    bundle = pick_stage(stage, source, rel)
    for path in files:
        local = _safe_join(review, path)
        if not local.is_file() or list(_signature(local)) != versions.get(path.as_posix()):
            return None
    for path in files:
        archive_file(_safe_join(review, path), _safe_join(bundle, path), link=True)
    if phase == 'inputs':
        mech_input_bundle([bundle / path for path in files])
    return [path.as_posix() for path in files]


def _check_cancelled(cancelled):
    if cancelled is not None and cancelled.is_set():
        raise InterruptedError("已停止梅卡文件传输")


def _copy_version(source, target, sig, lock, report, cancelled):
    with _lock(lock):
        if target.is_file():
            if _signature(target) == sig:
                return
            raise ValueError(f"已接收文件的版本与工控机不一致，待核对 {source.name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        # Reopen a partial file only for the same remote path, size and write time.
        prefix = ".fetch-" + _digest(str(source).casefold())[:24] + "-"
        part = target.with_name(f"{prefix}{sig[0]}-{sig[1]}.part")
        for obsolete in target.parent.glob(prefix + "*.part"):
            if obsolete != part:
                obsolete.unlink(missing_ok=True)
        size = part.stat().st_size if part.is_file() else 0
        if size > sig[0]:
            part.unlink()
            size = 0
        report("复制", str(source), size, sig[0])
        with source.open("rb") as incoming, part.open("ab") as outgoing:
            incoming.seek(size)
            while size < sig[0]:
                _check_cancelled(cancelled)
                block = incoming.read(min(1024 * 1024, sig[0] - size))
                if not block:
                    raise OSError(f"工控机文件提前结束 {source.name}")
                outgoing.write(block)
                size += len(block)
                report("复制", str(source), size, sig[0])
            outgoing.flush()
            os.fsync(outgoing.fileno())
        _check_cancelled(cancelled)
        if _signature(source) != sig or part.stat().st_size != sig[0]:
            part.unlink(missing_ok=True)
            raise OSError(f"传输期间源文件发生变化 {source.name}")
        os.utime(part, ns=(sig[1], sig[1]))
        os.replace(part, target)


def copy_mech_pick(source, stage, primary, stamp, phase, *, cancelled=None, expected_rgb=None, progress=None):
    source = Path(source)
    primary = _relative_rgb(primary, stamp)
    if phase not in ("preview", "inputs"):
        raise ValueError("未知的梅卡传输阶段")
    storage = Path(stage)
    bundle = pick_stage(storage, source, primary)
    report = progress or (lambda *args: None)
    _check_cancelled(cancelled)
    report("打开原图", primary.as_posix(), 0, 0)
    files, missing = ([primary], []) if phase == "preview" else _input_files(source, primary, stamp, report)
    paths = [_safe_join(source, rel) for rel in files]
    versions = [_signature(path) for path in paths]
    if expected_rgb is not None and tuple(expected_rgb) != versions[0]:
        raise ValueError("已锁定的彩色图版本发生变化，待核对")
    if cancelled is not None:
        if cancelled.wait(1):
            raise InterruptedError("已停止梅卡文件传输")
    else:
        time.sleep(1)
    for rel, path, sig in zip(files, paths, versions):
        _check_cancelled(cancelled)
        if _signature(path) != sig:
            raise OSError(f"源文件仍在写入 {rel}")
        target = _safe_join(bundle, rel)
        if rel.name in ("intri_param.json", "extri_param.json"):
            # A later in-place recalibration cannot mutate an earlier pallet's
            # inputs. Cache identical vendor file versions across pallet folders.
            cache_key = _digest(str(path).casefold() + repr(sig))
            cached = storage / ".pick-calibration" / cache_key / rel.name
            _copy_version(path, cached, sig, cached.with_suffix(".lock"), report, cancelled)
            archive_file(cached, target, link=True)
        else:
            lock = bundle / ".transfer-locks" / (_digest(rel.as_posix().casefold()) + ".lock")
            _copy_version(path, target, sig, lock, report, cancelled)
    if any(_signature(p) != sig for p, sig in zip(paths, versions)):
        raise OSError("传输过程中工控机更新了本组文件，等待核对版本")
    if missing:
        raise FileNotFoundError("已接收本组现有文件，仍待补齐：" + "、".join(missing))
    return [rel.as_posix() for rel in files]


def mech_input_bundle(paths):
    """Build the solver metadata from the six archived paths, without rediscovery."""
    from services.mech_field_samples import _capture_pose, _json
    paths = list(map(Path, paths))
    photo = _unique((p for p in paths if RGB_STAMP.fullmatch(p.name)), "原图")
    depth = _unique((p for p in paths if p.stem.startswith("depth_image_")), "深度图")
    pose = _unique((p for p in paths if p.stem.startswith("flange_pose_")), "法兰位姿")
    prop = _unique((p for p in paths if p.stem.startswith("property_")), "拍摄属性")
    intri = _unique((p for p in paths if p.name == "intri_param.json"), "相机内参")
    extri = _unique((p for p in paths if p.name == "extri_param.json"), "手眼外参")
    rgb = RGB_STAMP.fullmatch(photo.name)
    if not rgb or (pose.stem, prop.stem, depth.stem) != (
        "flange_pose_" + rgb[1], "property_" + rgb[1], "depth_image_" + rgb[1]
    ):
        raise ValueError("计算文件的拍摄时间戳与原图不一致")
    if intri.parent != extri.parent or "-eyeinhand-" not in intri.parent.name.casefold():
        raise ValueError("梅卡内参与外参属于不同标定")
    serial = intri.parent.name.casefold().partition("-eyeinhand-")[0]
    _, camera = _capture_scope(photo, "mech")
    intrinsics = _json(intri)
    camera = camera or intrinsics.get("camera_id") or serial
    if camera.casefold() != serial or str(intrinsics.get("camera_id") or camera).casefold() != serial:
        raise ValueError("手眼标定与认领的相机编号不一致")
    raw = _json(pose)
    return dict(photo_path=str(photo), timestamp=rgb[1], camera_id=camera,
                captured_at=datetime.strptime(rgb[1], "%Y%m%d_%H%M%S_%f").isoformat(timespec="milliseconds"),
                depth_path=str(depth), flange_path=str(pose), flange_pose_xyz_wxyz_m=raw,
                capture_xyzr_mm_deg=_capture_pose(raw), property_path=str(prop), properties=_json(prop),
                intri_path=str(intri), intri_param=intrinsics, extri_path=str(extri), extri_param=_json(extri))


def main():
    parser = argparse.ArgumentParser(description="拷贝已认领的梅卡拍摄文件")
    for arg in ("source", "stage", "primary", "stamp"):
        parser.add_argument("--" + arg, required=True)
    parser.add_argument("--phase", required=True, choices=("preview", "inputs"))
    parser.add_argument("--rgb-size", type=int)
    parser.add_argument("--rgb-mtime-ns", type=int)
    args = parser.parse_args()
    expected = None
    if args.rgb_size is not None or args.rgb_mtime_ns is not None:
        if None in (args.rgb_size, args.rgb_mtime_ns):
            parser.error("需同时提供文件大小和修改时间")
        expected = args.rgb_size, args.rgb_mtime_ns
    last_report = 0.0
    def progress(action, path, size, total):
        nonlocal last_report
        now = time.monotonic()
        if now - last_report >= 1 or (total and size == total):
            print("MECH_COPY_PROGRESS:" + json.dumps(dict(action=action, path=path, bytes=size, total=total),
                                                      ensure_ascii=False), flush=True)
            last_report = now
    try:
        files = copy_mech_pick(args.source, args.stage, args.primary, args.stamp, args.phase,
                               expected_rgb=expected, progress=progress)
        if args.phase == "inputs":
            root = pick_stage(args.stage, args.source, args.primary)
            mech_input_bundle([root / rel for rel in files])
    except (ValueError, OSError, TypeError, KeyError) as exc:
        print("MECH_COPY_ERROR:" + json.dumps(dict(reason=str(exc), review=not isinstance(exc, OSError)),
                                              ensure_ascii=False), flush=True)
        return 1
    print("MECH_COPY_READY:" + json.dumps(files, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
