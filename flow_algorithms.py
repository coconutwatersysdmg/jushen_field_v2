# -*- coding: utf-8 -*-
"""现场模式算法适配层（flow.py 的 real 分支）。

与 simulator.fake_* 同签名、同返回结构；config.FLOW_USE_REAL_ALGORITHM=True
时 flow.py 改用本模块，False 时仍用 simulator（本机演练，默认）。

每条链路现场输入从哪来（去现场前需按 TODO 逐条确认）：
  - 雷达 S2：ITL→PCD 后的真实点云，真跑 PointNet++（PointCloudProcessingService）。
  - 海康角点 S4/S5：现场照片真跑 YOLO Pose（truck_corner_yolo_module）。
    TODO(现场/模拟开关)：WORLD 坐标需接入相机标定+深度，未接通前明确报错，
    不返回假 XYZR。
  - 梅卡插孔 S6/S7：现场 RGB+对齐深度图，真跑传统 OpenCV（fork_hole_locator）。
    TODO(现场/模拟开关)：现场深度图未接入前明确报错，不返回假插取坐标。
  - 放货 S8~S10：PLC 动作坐标，不是视觉算法，仍用 simulator.fake_mech_place。
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from storage import dumps, now_text


# ---------------------------------------------------------------- 公共工具
def _latest_pcd() -> Path:
    """现场取最新 ITL→PCD 产物；没有则用示例车板点云（同雷达监控的演练素材）。

    排除 test/fake/legacy 等测试产物（如早期 itl_converted_test.pcd，几何不完整），
    否则本机演练打开开关时会误挑到它们而报“几何未通过”。
    """
    from config import RADAR_PCD_DIR, REAL_PCD_SOURCE

    ignore = ("test", "fake", "legacy")
    folder = Path(RADAR_PCD_DIR)
    candidates = [p for p in folder.glob("*.pcd")
                  if p.is_file() and not any(t in p.name.lower() for t in ignore)] if folder.is_dir() else []
    if candidates:
        return max(candidates, key=lambda p: p.stat().st_mtime)
    if Path(REAL_PCD_SOURCE).is_file():
        return Path(REAL_PCD_SOURCE)
    raise RuntimeError(
        "现场模式：RADAR_PCD_DIR 下没有 ITL→PCD 产物，且示例点云不存在；"
        "请先启动雷达监控等 ITL 转换完成。"
    )


def _latest_image(folder_key: str, hint: str = "") -> Path:
    from config import CAMERA_HIK_DIR, CAMERA_MECH_DIR

    folder = Path(CAMERA_HIK_DIR if folder_key == "hik" else CAMERA_MECH_DIR)
    suffix = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
    files = [p for p in folder.iterdir() if p.is_file() and p.suffix.lower() in suffix] if folder.is_dir() else []
    if hint:
        matched = [p for p in files if hint in p.name]
        if matched:
            files = matched
    if not files:
        raise RuntimeError(
            f"现场模式：{folder} 下没有可用图像（hint={hint or '任意'}）；"
            "请先接入现场相机照片。"
        )
    return max(files, key=lambda p: p.stat().st_mtime)


# ---------------------------------------------------------------- S2 雷达
def fake_radar(vehicle_type: str, corner_count: int) -> dict[str, Any]:
    """真跑 PointNet++，返回与 simulator.fake_radar 相同的字段。"""
    from services.point_cloud_processing_service import PointCloudProcessingService

    pcd = _latest_pcd()
    result = PointCloudProcessingService().process_file(pcd, result_tag=f"flow_field_{pcd.stem}")
    if not result.get("success") or not result.get("boards"):
        raise RuntimeError(
            "现场模式：雷达 PointNet++ 未成功提取车板几何："
            f"{result.get('message') or '无车板结果'}"
        )

    board = result["boards"][0]
    corners = result.get("corner_points_xyz_mm") or []
    if not corners:
        raise RuntimeError("现场模式：雷达结果里没有 3D 角点，无法生成海康引导坐标。")
    guide = [list(c) for c in corners]
    # 现场角点数量可能与演练默认值不同；不足时循环补齐，避免 S4 按 corner_count 取越界。
    while len(guide) < corner_count:
        guide.append(list(guide[len(guide) % len(corners)]))
    guide = guide[:corner_count]

    rotation = result.get("truck_rotation") or {}
    high_low = 1 if result.get("is_high_low_board") else 0
    return {
        "high_low_board_flag": high_low,
        "has_dunnage": result.get("has_dunnage", 0),
        "has_front_baffle": result.get("has_front_baffle", 0),
        "length": board.get("length_mm"),
        "width": board.get("width_mm"),
        "height": board.get("height_mean_mm"),
        "deflection_angle": rotation.get("angle_deg"),
        "front_board_length": None,
        "front_board_width": None,
        "front_board_height": None,
        "rear_board_length": None,
        "rear_board_width": None,
        "rear_board_height": None,
        "corners_json": dumps(corners),
        "comp_axe1": 0, "comp_axe2": 0, "comp_ay": 0,
        "point_cloud_path": str(pcd),
        "scan_time": now_text(),
        "measured_at": now_text(),
        "rough_corners_json": dumps(corners),
        "hik_guide_json": dumps(guide),
        "manual_compensation_json": dumps({"AxE1": 0, "AxE2": 0, "Ay": 0}),
        "_corners": corners,
        "_guide": guide,
    }


# ---------------------------------------------------------------- S4/S5 海康角点
def fake_hik_corner(run_id: int, corner_no: int, guide_xyz: list[float]) -> dict[str, Any]:
    """真跑 YOLO Pose 识别现场照片。

    TODO(现场/模拟开关)：YOLO Pose 目前只给角点像素，WORLD 坐标需接入
    相机外参+深度转换（truck_corner_yolo_module/workflow.py 的 guided 流程），
    未接通前明确报错，绝不把引导坐标当成算法结果返回。
    """
    from algorithm_modules.truck_corner_yolo_module.service import TruckCornerRecognitionService

    photo = _latest_image("hik", hint=f"corner{corner_no}")
    service = TruckCornerRecognitionService()
    # 角点服务要求一次提交 4/6/8 个不重复 Pn；现场每个角点拍照时，
    # 只有本角点照片是实拍，其余用同批照片占位，取回目标 P1 的 WORLD 坐标。
    pids = ["P1", "P2", "P3", "P4"]
    try:
        recognized = service.recognize_visual_only(
            image_source={pid: str(photo) for pid in pids}, expected_corner_ids=pids,
            result_tag=f"flow_field_r{run_id}_c{corner_no}",
        )
    except Exception as exc:
        raise RuntimeError(
            f"现场模式：海康角点 YOLO Pose 识别失败（{type(exc).__name__}: {exc}）；"
            "请确认现场照片有效。未下发假角点坐标。"
        ) from exc
    if not recognized.get("final_world_ready") or not recognized.get("camera_world_points"):
        raise RuntimeError(
            "现场模式：海康角点 YOLO Pose 已识别到像素，但 WORLD 坐标尚未接通"
            "（需相机外参+深度，见 truck_corner_yolo_module/workflow.py）；"
            f"识别结果={recognized.get('message')}。未下发假角点坐标。"
        )
    world = recognized["camera_world_points"]["P1"]
    return {
        "run_id": run_id,
        "corner_no": corner_no,
        "photo_path": str(photo),
        "capture_x": guide_xyz[0], "capture_y": guide_xyz[1],
        "capture_z": guide_xyz[2], "capture_r": 0.0,
        "result_x": world["x"], "result_y": world["y"], "result_z": world["z"],
        "result_r": 0.0,
        "captured_at": now_text(),
    }


# ---------------------------------------------------------------- S6/S7 梅卡插孔
def fake_mech_pick(run_id: int, round_no: int) -> dict[str, Any]:
    """真跑传统 OpenCV 插孔识别。

    TODO(现场/模拟开关)：现场需提供 RGB + 对齐深度图（或相机内参/深度比例），
    本机演练图像为模拟图、无深度，未接通前明确报错，不返回假插取坐标。
    """
    from services.traditional_fork_hole_service import TraditionalForkHoleService

    rgb = _latest_image("mech", hint=f"pick{round_no}")
    depth = rgb.with_name(rgb.stem.replace("pick", "depth") + rgb.suffix)
    if not depth.is_file():
        raise RuntimeError(
            f"现场模式：梅卡插孔需要对齐深度图，未找到 {depth.name}；"
            "请接入现场 RGB-D 图像（见 traditional_fork_hole_service.py）。未下发假插取坐标。"
        )
    recognized = TraditionalForkHoleService().recognize_capture({
        "rgb_path": str(rgb), "depth_path": str(depth), "depth_scale_mm": 1.0,
    })
    if not recognized.get("success") or not recognized.get("left_xyz_mm"):
        raise RuntimeError(
            f"现场模式：传统 OpenCV 插孔识别失败：{recognized.get('message')}。未下发假插取坐标。"
        )
    left = recognized["left_xyz_mm"]
    return {
        "round_no": round_no,
        "pick_photo_path": recognized.get("result_image_path") or str(rgb),
        "pick_capture_x": 0.0, "pick_capture_y": 0.0,
        "pick_capture_z": 0.0, "pick_capture_r": 0.0,
        "pick_result_x": left[0], "pick_result_y": left[1],
        "pick_result_z": left[2], "pick_result_r": 0.0,
        "started_at": now_text(),
    }


# ---------------------------------------------------------------- S8~S10 放货（PLC 动作，非视觉算法）
def fake_mech_place(run_id: int, round_no: int) -> dict[str, Any]:
    """放货坐标来自 PLC 到位反馈，不是视觉算法；现场对接前仍用 simulator。"""
    import simulator
    return simulator.fake_mech_place(run_id, round_no)
