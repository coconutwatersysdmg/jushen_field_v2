# -*- coding: utf-8 -*-
"""现场系统的数据源适配层（本机演练实现）。

本机演练：雷达 / 海康 / 梅卡 / 垂直度用本地假数据；
现场部署：把各函数内部换成真实算法调用，返回字段名保持不变，flow.py 不用动。
所有输出字段按《PLC数据需求清单》和 DB200 地址版建表字段命名。
"""
from __future__ import annotations

import random
from datetime import datetime
from pathlib import Path
from typing import Any

from config import DATA_DIR
from storage import dumps, now_text


def _stamp() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]


def _write_pcd(path: Path, length: int, width: int) -> None:
    """写一个可被 pcd_preview 读取的 ASCII PCD（车板矩形点云）。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    rnd = random.Random(7)
    points = []
    for i in range(600):
        x = rnd.uniform(0, length)
        y = rnd.uniform(0, width)
        z = rnd.uniform(0, 40)
        points.append(f"{x:.3f} {y:.3f} {z:.3f}")
    head = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA ascii\n"
    )
    path.write_text(head + "\n".join(points) + "\n", encoding="utf-8")


def _write_image(path: Path, label: str, color=(235, 230, 218)) -> None:
    """生成带标注的占位图，让相机 tab 能看到图像（现场替换为真实照片）。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        import cv2
        import numpy as np
        img = np.full((320, 480, 3), color, dtype=np.uint8)
        cv2.putText(img, label, (16, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (40, 44, 50), 2, cv2.LINE_AA)
        cv2.putText(img, "SIMULATED / 本机演练", (16, 92), cv2.FONT_HERSHEY_SIMPLEX,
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
    rnd = random.Random()
    high_low = 1 if vehicle_type == "高低板车" else 0
    length = 12000 if high_low else 13000
    width = 2500
    height = 1500 if high_low else 1400
    # 8 个角点：下平面 4 点 + 上平面 4 点，单位 mm
    corners = []
    for z in (0, height):
        for x, y in ((0, 0), (length, 0), (length, width), (0, width)):
            corners.append([x + rnd.randint(-3, 3), y + rnd.randint(-3, 3), z + rnd.randint(-2, 2)])
    guide = [[c[0] - 350, c[1] + 180, c[2] + 900] for c in corners[:corner_count]]
    path = DATA_DIR / "point_clouds" / f"radar_{_stamp()}.pcd"
    _write_pcd(path, length, width)
    return {
        "high_low_board_flag": high_low,
        "has_dunnage": 1,
        "has_front_baffle": 2,
        "length": length,
        "width": width,
        "height": height,
        "deflection_angle": rnd.randint(-20, 20),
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
    path = DATA_DIR / "photos" / "hik" / f"run{run_id}_corner{corner_no}_{_stamp()}.jpg"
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
    path = DATA_DIR / "photos" / "mech" / f"run{run_id}_pick{round_no}_{_stamp()}.png"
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
    path = DATA_DIR / "photos" / "mech" / f"run{run_id}_place{round_no}_{_stamp()}.png"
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
