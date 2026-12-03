# -*- coding: utf-8 -*-
"""现场系统的数据源适配层（本机演练实现）。

本机演练：雷达 / 海康 / 梅卡 / 垂直度用本地假数据；
现场部署：把各函数内部换成真实算法调用，返回字段名保持不变，flow.py 不用动。
所有输出字段按《PLC数据需求清单》和 DB200 地址版建表字段命名。
"""
from __future__ import annotations

import json
import os
import random
import shutil
from datetime import datetime
from pathlib import Path
from typing import Any

from config import (REAL_PCD_SOURCE, SIM_HIK_DIR, SIM_MECH_DIR, SIM_PCD_DIR)
from storage import dumps, now_text


def _stamp() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]


def _load_real_template() -> dict[str, Any]:
    path = REAL_PCD_SOURCE.with_name("template_result.json")
    return json.loads(path.read_text(encoding="utf-8"))


def _copy_real_pcd(path: Path) -> None:
    """把用户提供的真实车板点云复制/硬链接为本次演练的 PCD。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    if not REAL_PCD_SOURCE.is_file():
        raise FileNotFoundError(f"演练点云素材不存在：{REAL_PCD_SOURCE}")
    try:
        os.link(REAL_PCD_SOURCE, path)  # 同盘硬链接，不重复占 55MB
    except OSError:
        shutil.copyfile(REAL_PCD_SOURCE, path)


def _write_image(path: Path, label: str, color=(235, 230, 218)) -> None:
    """生成带标注的占位图，让相机 tab 能看到图像（现场替换为真实照片）。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        import cv2
        import numpy as np
        img = np.full((320, 480, 3), color, dtype=np.uint8)
        cv2.putText(img, label, (16, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (40, 44, 50), 2, cv2.LINE_AA)
        cv2.putText(img, "SIMULATED / LOCAL DEMO", (16, 92), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (90, 96, 104), 1, cv2.LINE_AA)
        # cv2.imwrite 在中文路径上会静默失败，改为 imencode + 二进制写入。
        ok, buf = cv2.imencode(path.suffix, img)
        if ok:
            path.write_bytes(buf.tobytes())
        else:
            raise RuntimeError("cv2.imencode failed")
    except Exception:
        try:
            path.write_bytes(b"\xff\xd8\xff\xd9")
        except OSError:
            pass


def fake_radar(vehicle_type: str, corner_count: int) -> dict[str, Any]:
    """用用户已有的真实车板点云做演练素材，几何/角点取自算法实测结果。"""
    rnd = random.Random()
    template = _load_real_template()
    high_low = 1 if template.get("is_high_low_board") else 0
    length = template["length_mm"]
    width = template["width_mm"]
    height = template["height_mm"]
    upper = [list(c) for c in template["corners_xyz_mm"]]
    # 8 个角点：算法给出的上车板 4 点 + 对应下平面 4 点，单位 mm。
    corners = upper + [[c[0] + rnd.randint(-2, 2), c[1] + rnd.randint(-2, 2), 0]
                       for c in upper]
    guide = [[c[0] - 350, c[1] + 180, c[2] + 900] for c in corners[:corner_count]]
    path = SIM_PCD_DIR / f"radar_{_stamp()}.pcd"
    _copy_real_pcd(path)
    return {
        "high_low_board_flag": high_low,
        "has_dunnage": 1,
        "has_front_baffle": 2,
        "length": length,
        "width": width,
        "height": height,
        "deflection_angle": template.get("truck_rotation_deg", rnd.randint(-20, 20)),
        "front_board_length": 4200 if high_low else None,
        "front_board_width": width,
        "front_board_height": 1350 if high_low else None,
        "rear_board_length": 4300 if high_low else None,
        "rear_board_width": width,
        "rear_board_height": 1400 if high_low else None,
        "corners_json": dumps(corners),
        "comp_axe1": rnd.randint(-10, 10),
        "comp_axe2": rnd.randint(-10, 10),
        "comp_ay": rnd.randint(-10, 10),
        "point_cloud_path": str(path),
        "scan_time": now_text(),
        "measured_at": now_text(),
        "rough_corners_json": dumps(corners[:corner_count]),
        "hik_guide_json": dumps(guide),
        "manual_compensation_json": dumps({"AxE1": 0, "AxE2": 0, "Ay": 0}),
        "_corners": corners,
        "_guide": guide,
    }


def fake_hik_corner(run_id: int, corner_no: int, guide_xyz: list[float]) -> dict[str, Any]:
    rnd = random.Random(corner_no * 7 + run_id)
    gx, gy, gz = guide_xyz
    capture = [round(gx, 1), round(gy, 1), round(gz, 1), float(rnd.randint(-30, 30))]
    result = [round(gx + rnd.uniform(-2, 2), 2),
              round(gy + rnd.uniform(-2, 2), 2),
              round(gz + rnd.uniform(-1, 1), 2),
              float(rnd.randint(-5, 5))]
    path = SIM_HIK_DIR / f"run{run_id}_corner{corner_no}_{_stamp()}.jpg"
    _write_image(path, f"HIK corner {corner_no}")
    return {
        "run_id": run_id,
        "corner_no": corner_no,
        "photo_path": str(path),
        "capture_x": capture[0], "capture_y": capture[1],
        "capture_z": capture[2], "capture_r": capture[3],
        "result_x": result[0], "result_y": result[1],
        "result_z": result[2], "result_r": result[3],
        "captured_at": now_text(),
    }


def fake_mech_pick(run_id: int, round_no: int) -> dict[str, Any]:
    rnd = random.Random(1000 + round_no * 13 + run_id)
    capture = [4200.0 + round_no * 1200, 1200.0 + rnd.randint(-20, 20), 320.0, 0.0]
    result = [capture[0] + rnd.uniform(-3, 3), capture[1] + rnd.uniform(-3, 3),
              capture[2] + rnd.uniform(-1, 1), float(rnd.randint(-2, 2))]
    path = SIM_MECH_DIR / f"run{run_id}_pick{round_no}_{_stamp()}.png"
    _write_image(path, f"MECH pick {round_no}", (222, 230, 238))
    return {
        "round_no": round_no,
        "pick_photo_path": str(path),
        "pick_capture_x": capture[0], "pick_capture_y": capture[1],
        "pick_capture_z": capture[2], "pick_capture_r": capture[3],
        "pick_result_x": result[0], "pick_result_y": result[1],
        "pick_result_z": result[2], "pick_result_r": result[3],
        "started_at": now_text(),
    }


def fake_mech_place(run_id: int, round_no: int) -> dict[str, Any]:
    rnd = random.Random(2000 + round_no * 17 + run_id)
    place = [5200.0 + round_no * 900, 1800.0, 700.0, 90.0]
    bottom = [place[0] + rnd.uniform(-15, 15), place[1] + rnd.uniform(-12, 12), 700.0]
    deviation = [round(bottom[0] - place[0], 2), round(bottom[1] - place[1], 2), 0.0]
    path = SIM_MECH_DIR / f"run{run_id}_place{round_no}_{_stamp()}.png"
    _write_image(path, f"MECH place {round_no}", (222, 230, 238))
    return {
        "place_capture_x": place[0], "place_capture_y": place[1],
        "place_capture_z": place[2], "place_capture_r": place[3],
        "place_photo_path": str(path),
        "place_plc_json": dumps({"放货位": place, "单位": "mm"}),
        "actual_pose_json": dumps({"货物实际位置": bottom, "单位": "mm"}),
        "deviation_json": dumps({"X": deviation[0], "Y": deviation[1], "Z": 0.0, "单位": "mm"}),
        "center_deflect_0": rnd.randint(-8, 8),
        "center_deflect_1": rnd.randint(-8, 8),
        "_deviation": deviation,
    }
