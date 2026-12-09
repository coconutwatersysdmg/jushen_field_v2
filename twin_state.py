# -*- coding: utf-8 -*-
"""把 MySQL 里的流程记录映射成原项目 TwinScene.qml 需要的状态 JSON。

状态结构、坐标语义、设备/相机初始位姿、货物摆位规则全部照搬原项目：
  - 原项目 QML: jushen_field_test/ui/qml/TwinScene.qml（本项目 twin/qml/ 是它的副本）
  - 原项目状态模板: jushen_field_test/workdir/twin_state.json（本项目 twin/twin_state_template.json）

WORLD 约定（原项目 core/geometry.py Pose6D）:
  x_mm=右向, y_mm=车长方向, z_mm=竖直向上（单位 mm）。
  QML 场景: 场景X=WORLD x, 场景Y(竖直)=WORLD z, 场景Z=WORLD y。

货物 pose.z_mm 是「托盘底面」的世界高度，不是货物中心，QML 不帮忙加板高。
板面参数化顶面 = 卡车节点Y + 1.28 + 0.18/2 = 1.37 m；原项目无角点时
truck.pose.z_mm=0，所以放到车板上的货物 z_mm 应为 1370 mm。
"""
from __future__ import annotations

import json
from copy import deepcopy
from pathlib import Path
from typing import Any

from storage import Database, now_text

_TEMPLATE_FILE = Path(__file__).resolve().parent / "twin" / "twin_state_template.json"
_BOARD_TOP_MM = 1370.0          # 原项目 QML deckTopY(1.28)+板厚0.18/2，单位 mm
_STAGING_Z_MM = 0.0             # 原项目 set_plan 待装区地面高度
_STAGING_X_MM = -2400.0         # 原项目 set_plan 待装区横向位置
_CARGO_LENGTH_MM = 1200.0       # 原项目 resolve_pallet_specs 默认值
_CARGO_WIDTH_MM = 1000.0
_CARGO_HEIGHT_MM = 900.0
_CARGO_PITCH_MM = 1450.0        # 原项目 set_plan 货物纵向间距 max(1450, width+350)


def _loads(text: str | None, default):
    try:
        return json.loads(text) if text else default
    except (TypeError, ValueError):
        return default


def _pose(x: float, y: float, z: float, yaw: float = -90.0) -> dict[str, float]:
    """按原项目 Pose6D 字段顺序构造位姿。"""
    return {
        "x_mm": round(float(x), 2), "y_mm": round(float(y), 2), "z_mm": round(float(z), 2),
        "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": float(yaw),
    }


def _template() -> dict[str, Any]:
    return json.loads(_TEMPLATE_FILE.read_text(encoding="utf-8"))


_USE_ENGINE = object()


def build_state(db: Database, engine=None, *, field_run_id=_USE_ENGINE, field_board=None) -> dict[str, Any]:
    state = _template()
    state["updated_at"] = now_text()

    field = field_run_id is not _USE_ENGINE
    active_run = field_run_id if field else getattr(engine, "current_run_id", None)
    if active_run is not None:
        run = db.fetch("vehicle_run", where="run_id=%s", params=(active_run,), limit=1)
        run = [row for row in run if row.get("run_id") == active_run]
    else:
        run = [] if field else db.fetch("vehicle_run", order="run_id DESC", limit=1)
    run_row = run[0] if run else {}
    current_run = active_run if active_run is not None else run_row.get("run_id")
    def for_run(table, order, limit=0):
        if current_run is None:
            return []
        rows = db.fetch(table, where="run_id=%s", params=(current_run,), order=order, limit=limit)
        return [row for row in rows if row.get("run_id") == current_run]
    if field and current_run is not None:
        radar = db.fetch('radar_measure', where='run_id=%s AND source_mode=%s',
                         params=(current_run, 'automatic'), order='measure_id DESC', limit=1)
        radar = [row for row in radar if row.get('run_id') == current_run]
    else:
        radar = for_run("radar_measure", "measure_id DESC", 1)
    hiks = for_run("hik_photo", "photo_id")
    pallets = for_run("pallet_task", "pallet_id")
    radar_row = radar[0] if radar else {}

    status = getattr(engine, "step_status", {}) or {}
    # 会话是否真的跑过流程。没跑过时（刚打开界面/清空后）货物一律待装区，
    # 不能拿 MySQL 里的历史 finished_at 直接把货画到车上。
    has_session_activity = current_run is not None if field else any(v != "等待" for v in status.values())
    running_steps = [k for k, v in status.items() if v == "进行中"]
    current_step = running_steps[-1] if running_steps else ""
    if field:
        from services.field_workflow_results import field_step_status
        reference = radar_row.get('reference_result_json') or {}
        if not isinstance(reference, dict):
            reference = _loads(reference, {})
        status = field_step_status(current_run, field_board, radar_row, hiks, pallets, reference)
        current_step = next((key for key in reversed(status) if status[key] != '等待'), '')
    running = current_run is not None if field else getattr(engine, 'running', False)

    length = float(radar_row.get("length") or 13300.0)
    width = float(radar_row.get("width") or 2780.0)
    high_low = field_board == "high_low" if field_board is not None else bool(radar_row.get("high_low_board_flag"))
    board_mode = "HIGH_LOW" if high_low else "FLAT"

    # ---- 卡车：pose 保持原项目默认值 (0,9000,0)，尺寸由雷达结果写入 ----
    truck = state["truck"]
    truck["length_mm"] = length
    truck["width_mm"] = width
    truck["deck_height_mm"] = _BOARD_TOP_MM
    truck["board_mode"] = board_mode
    # 角点留空 -> QML 走 truckSpecExtent() 分支，卡车节点用 truck.pose，不再二次抬高。
    truck["corners"] = {}
    truck["regions"] = []

    # ---- 货物：完全照搬原项目 set_plan 的待装区摆位；已装货的放到板面 ----
    template_cargo = state["cargo_inventory"][0] if state["cargo_inventory"] else {}
    inventory: list[dict[str, Any]] = []
    placed_idx = 0
    current_pallets = [p for p in pallets if p.get("run_id") == current_run] if current_run is not None else []

    if current_pallets:
        for p in current_pallets:
            round_no = int(p.get("round_no") or 1)
            cargo = deepcopy(template_cargo)
            cargo["instance_id"] = f"R{p['run_id']}-T{round_no}"
            cargo["cargo_code"] = f"托{round_no}"
            cargo["cargo_name"] = f"第{round_no}托盘"
            cargo["length_mm"] = _CARGO_LENGTH_MM
            cargo["width_mm"] = _CARGO_WIDTH_MM
            cargo["height_mm"] = _CARGO_HEIGHT_MM
            # 现场：两个托盘+丝包一上一下叠在一起 -> 双层托盘
            cargo["stack_layers"] = 2
            done = bool(p.get("finished_at")) and has_session_activity
            if done:
                # 放到车板上：沿车长方向从车头往后排，z=板面顶面高度（原项目规则）。
                y_pos = 9000.0 - length / 2.0 + 1600.0 + placed_idx * _CARGO_PITCH_MM
                y_pos = min(y_pos, 9000.0 + length / 2.0 - 900.0)
                cargo["pose"] = _pose(0.0, y_pos, _BOARD_TOP_MM, yaw=-90.0)
                cargo["status"] = "PLACED"
                cargo["attached_to"] = None
                cargo["attachment"] = None
                placed_idx += 1
            else:
                # 待装区：照搬原项目 x=-2400, y=1000-index*1450, z=0, yaw=-90。
                idx = len(inventory)
                cargo["pose"] = _pose(
                    _STAGING_X_MM, 1000.0 - idx * _CARGO_PITCH_MM, _STAGING_Z_MM, yaw=-90.0
                )
                cargo["status"] = "STAGED"
                cargo["attached_to"] = None
                cargo["attachment"] = None
            inventory.append(cargo)
    else:
        # 没有流程数据时，用原项目模板自带的 3 件待装区货物，场景不空。
        inventory = [] if field else state["cargo_inventory"]
        for cargo in inventory:
            cargo["stack_layers"] = 2

    state["cargo_inventory"] = inventory
    state["cargo"] = deepcopy(inventory[0]) if inventory else {}

    # ---- 设备状态：位姿用原项目模板的初始值，只更新 task/status ----
    devices = state["devices"]
    arm = devices.get("PICK_ARM", {})
    if "PICK_ARM" in devices:
        devices["PICK_ARM"]["task"] = {
            "S4": "HIK_PHOTO", "S5": "HIK_CORNER", "S6": "MECH_PICK_PHOTO",
            "S7": "HOLE_CALC", "S8": "PICK_AND_PLACE", "S9": "PLACE_PHOTO", "S10": "DEVIATION_CHECK",
        }.get(current_step, "IDLE")
    if "RADAR" in devices:
        devices["RADAR"]["task"] = "SCANNING" if current_step == "S2" else "IDLE"
    if "PLC" in devices:
        devices["PLC"]["task"] = "RUNNING" if running else "IDLE"

    # ---- 运行信息（原项目没有 meta，QML 不读，仅备用）----
    state["phase"] = current_step or ("RUNNING" if running else "IDLE")
    state["meta"] = {
        "run_id": current_run,
        "vehicle_serial": run_row.get("vehicle_serial"),
        "vehicle_type": run_row.get("vehicle_type", ""),
        "step": current_step,
        "hik_corner_count": len([h for h in hiks if h.get("run_id") == current_run]),
        "arm_pose": arm.get("pose", {}),
    }
    if field:
        state['meta']['field_steps'] = status
    return state
