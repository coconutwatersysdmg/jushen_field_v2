# -*- coding: utf-8 -*-
"""按《现场装车作业流程图》实现的十步流程引擎。

层级关系：
  一辆车（run_id）
    ├── ② 雷达扫描 1 次 → ③ 粗角点/引导坐标
    ├── ④ 海康逐个角点拍照 → ⑤ 由图像算角点
    └── 托盘循环（round_no）
          ├── ⑥ 拍插孔 → ⑦ 算插取坐标 → ⑧ 插取/放货
          └── ⑨ 放货后拍照 → ⑩ 实际位置与偏差
每完成一个数据组就经 DB200 网关下传，并只以"接收数据"(ACK) 放行。
"""
from __future__ import annotations

import json
import threading
import time
from typing import Any

from PySide6.QtCore import QObject, Signal

import simulator
from config import (ACK_WAIT_SLICE_S, FLOW_USE_REAL_ALGORITHM, OFFLINE_COMPARE,
                    PALLET_PAUSE_MS, STEP_PAUSE_MS, VEHICLE_PAUSE_MS)
from db200 import SimulatedDB200
from storage import Database, now_text

# 现场/模拟开关（config.FLOW_USE_REAL_ALGORITHM）：
#   关（默认）→ simulator.fake_* 本机演练；开 → flow_algorithms 真调已迁移算法。
# 只切换雷达/海康角点/梅卡插孔三块识别；放货等 PLC 动作不在开关范围内。
if FLOW_USE_REAL_ALGORITHM:
    import flow_algorithms as _algo
else:
    _algo = simulator


STEPS: list[tuple[str, str]] = [
    ("S1", "① 开始一辆车装车，选择车型"),
    ("S2", "② 雷达扫描车底板（每车一次）"),
    ("S3", "③ 计算粗角点与海康引导坐标（每车一次）"),
    ("S4", "④ PLC 到位，海康相机拍照（每车一次）"),
    ("S5", "⑤ 海康图像算四角点（每车一次）"),
    ("S6", "⑥ 梅卡相机拍托盘插孔（每托盘）"),
    ("S7", "⑦ 梅卡图像算插孔坐标（每托盘）"),
    ("S8", "⑧ 按插孔坐标插取，PLC 放货（每托盘）"),
    ("S9", "⑨ 梅卡放货后拍照（每托盘）"),
    ("S10", "⑩ 算货物实际位置与偏差（每托盘）"),
]


class FlowEngine(QObject):
    stepChanged = Signal(str, str, str)
    resultReady = Signal(str)  # 某一步结果刚落库，界面立即刷新
    logMessage = Signal(str)
    progress = Signal(int, int, int, int)
    finished = Signal()

    def __init__(self, db: Database, db200: SimulatedDB200, parent=None):
        super().__init__(parent)
        self.db = db
        self.db200 = db200
        self._thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self.pause_event = threading.Event()
        self.running = False
        self.step_status: dict[str, str] = {k: "等待" for k, _ in STEPS}
        self.step_detail: dict[str, str] = {k: "" for k, _ in STEPS}
        self.current_run_id: int | None = None
        self.current_pallet: int = 0
        self.current_corner: int = 0

    @property
    def is_running(self) -> bool:
        return self.running

    def start(self, vehicle_type: str, corner_count: int,
              pallet_count: int, vehicle_count: int) -> bool:
        if self.running:
            return False
        self.stop_event.clear()
        self.pause_event.clear()
        self.running = True
        self.step_status = {k: "等待" for k, _ in STEPS}
        self.step_detail = {k: "" for k, _ in STEPS}
        self._thread = threading.Thread(
            target=self._run,
            args=(vehicle_type, corner_count, pallet_count, vehicle_count),
            daemon=True,
        )
        self._thread.start()
        return True

    def stop(self) -> None:
        self.stop_event.set()
        self.pause_event.clear()
        self._log("收到停止指令，将在当前步骤结束后退出")

    def toggle_pause(self) -> None:
        if self.pause_event.is_set():
            self.pause_event.clear()
            self._log("流程继续")
        else:
            self.pause_event.set()
            self._log("流程已暂停（当前步骤执行完后停住）")

    def _log(self, text: str) -> None:
        self.logMessage.emit(f"[{now_text()}] {text}")

    def _gate(self) -> bool:
        """检查停止/暂停；返回 False 表示应退出。"""
        while self.pause_event.is_set() and not self.stop_event.is_set():
            time.sleep(0.05)
        return not self.stop_event.is_set()

    def _pause_ms(self, ms: int) -> None:
        end = time.monotonic() + ms / 1000.0
        while time.monotonic() < end and not self.stop_event.is_set():
            time.sleep(0.02)

    def _step(self, key: str, status: str, detail: str = "") -> None:
        self.step_status[key] = status
        if detail:
            self.step_detail[key] = detail
        self.stepChanged.emit(key, status, self.step_detail.get(key, ""))

    def _transfer(self, group: str, step_code: str, payload: dict[str, Any],
                  run_id: int, pallet_id: int | None = None) -> bool:
        # 离线对比：结果只留本地记录，不写 DB200、也不等 PLC ACK。
        if OFFLINE_COMPARE:
            self.db.insert("transfer_log", {
                "run_id": run_id,
                "pallet_id": pallet_id,
                "group_code": group,
                "step_code": step_code,
                "payload_json": json.dumps(payload, ensure_ascii=False),
                "sent_at": now_text(),
                "ack_received": 1,
                "parse_status": "仅本地记录",
            })
            self._log(f"本地留档 {group} / {step_code}（离线对比，不下传 PLC）")
            return True

        rec = self.db200.write_send(group, step_code, payload, run_id, pallet_id)
        transfer_id = self.db.insert("transfer_log", {
            "run_id": run_id,
            "pallet_id": pallet_id,
            "group_code": group,
            "step_code": step_code,
            "payload_json": json.dumps(payload, ensure_ascii=False),
            "sent_at": rec.sent_at,
            "ack_received": 0,
            "parse_status": "等待接收数据",
        })
        self._log(f"下传 {group} / {step_code}，等待东华方接收数据")
        warned = False
        deadline = time.monotonic() + 8.0
        while not rec.done.is_set():
            if self.stop_event.is_set():
                self.db.update("transfer_log", "transfer_id", transfer_id,
                               {"parse_status": "已停止"})
                return False
            if not warned and time.monotonic() > deadline:
                warned = True
                self._log(f"等待 {group} 接收数据超时，继续等待（可点界面上的手动 ACK）")
            time.sleep(ACK_WAIT_SLICE_S)
        self.db.update("transfer_log", "transfer_id", transfer_id, {
            "ack_received": 1,
            "parse_status": rec.parse_status,
        })
        self._log(f"收到 {group} 接收数据，解析结果={rec.parse_status}（不挡流程）")
        return True

    def _run(self, vehicle_type: str, corner_count: int,
             pallet_count: int, vehicle_count: int) -> None:
        try:
            for vi in range(1, vehicle_count + 1):
                if not self._gate():
                    break
                for key, _ in STEPS:
                    self._step(key, "等待")
                self._log(f"===== 第 {vi}/{vehicle_count} 辆车开始 =====")

                # ① 建车次，选车型
                if not self._gate():
                    break
                self._step("S1", "进行中", f"车型={vehicle_type}")
                run_id = self.db.insert("vehicle_run", {
                    "vehicle_type": vehicle_type,
                    "plate_no": f"模拟-{vi:03d}",
                    "start_time": now_text(),
                    "status": "进行中",
                })
                self.current_run_id = run_id
                self.db.set_state("current_run_id", run_id)
                self._pause_ms(STEP_PAUSE_MS)
                self._step("S1", "完成", f"run_id={run_id}，车型={vehicle_type}")
                self.resultReady.emit("S1")

                # ② 雷达扫描
                if not self._gate():
                    break
                self._step("S2", "进行中", "采集原始点云")
                radar = _algo.fake_radar(vehicle_type, corner_count)
                radar_row = {k: v for k, v in radar.items() if not k.startswith("_")}
                measure_id = self.db.insert("radar_measure", {"run_id": run_id, **radar_row})
                self.resultReady.emit("S2")
                radar_payload = {
                    "角点坐标": radar["corners_json"],
                    "底板长": radar["length"], "底板宽": radar["width"], "底板高": radar["height"],
                    "单板/高低板": "高低板" if radar["high_low_board_flag"] else "平板",
                    "有无前挡板": radar["has_front_baffle"], "有无垫木": radar["has_dunnage"],
                    "偏转角度": radar["deflection_angle"],
                    "人工补偿": {"AxE1": radar["comp_axe1"], "AxE2": radar["comp_axe2"], "Ay": radar["comp_ay"]},
                }
                if not self._transfer("RADAR", "S2-雷达测量", radar_payload, run_id):
                    break
                self._pause_ms(STEP_PAUSE_MS)
                self._step("S2", "完成", f"measure_id={measure_id}，结果已记录")

                # ③ 粗角点与海康引导坐标
                if not self._gate():
                    break
                self._step("S3", "进行中", "由点云计算引导坐标")
                self.db.update("radar_measure", "measure_id", measure_id, {
                    "rough_corners_json": radar["rough_corners_json"],
                    "hik_guide_json": radar["hik_guide_json"],
                    "manual_compensation_json": radar["manual_compensation_json"],
                    "measured_at": now_text(),
                })
                self._pause_ms(STEP_PAUSE_MS)
                self._step("S3", "完成", f"生成 {corner_count} 组海康引导坐标")
                self.resultReady.emit("S3")

                # ④ + ⑤ 海康逐角点拍照与解算
                self._step("S4", "进行中", f"0/{corner_count} 角点")
                self._step("S5", "进行中", f"0/{corner_count} 角点")
                guide = radar["_guide"]
                for ci in range(1, corner_count + 1):
                    if not self._gate():
                        break
                    self.current_corner = ci
                    self.progress.emit(vi, 0, ci, corner_count)
                    self._step("S4", "进行中", f"PLC 到位，拍照角点 {ci}/{corner_count}")
                    hik = _algo.fake_hik_corner(run_id, ci, guide[ci - 1])
                    photo_id = self.db.insert("hik_photo", hik)
                    self.resultReady.emit("S4")
                    self._pause_ms(STEP_PAUSE_MS)
                    self._step("S5", "进行中", f"由图像算角点 {ci}/{corner_count}")
                    capture = [hik["capture_x"], hik["capture_y"], hik["capture_z"], hik["capture_r"]]
                    result = [hik["result_x"], hik["result_y"], hik["result_z"], hik["result_r"]]
                    self.db.update("hik_photo", "photo_id", photo_id, {
                        "result_x": result[0], "result_y": result[1],
                        "result_z": result[2], "result_r": result[3],
                    })
                    self.resultReady.emit("S5")
                    payload = {"角点编号": ci, "拍照位PLC坐标": capture, "角点PLC坐标": result}
                    if not self._transfer("VISION_CORNER", f"S4-S5-角点{ci}", payload, run_id):
                        break
                    self._pause_ms(STEP_PAUSE_MS)
                else:
                    self._step("S4", "完成", f"{corner_count}/{corner_count} 角点拍照完成")
                    self._step("S5", "完成", f"{corner_count}/{corner_count} 角点解算完成")
                if self.stop_event.is_set():
                    break

                # ⑥~⑩ 托盘循环
                for pi in range(1, pallet_count + 1):
                    if not self._gate():
                        break
                    self.current_pallet = pi
                    self.progress.emit(vi, pi, corner_count, corner_count)

                    # ⑥ 拍插孔
                    self._step("S6", "进行中", f"第 {pi}/{pallet_count} 托盘")
                    pick = _algo.fake_mech_pick(run_id, pi)
                    pallet_id = self.db.insert("pallet_task", {"run_id": run_id, **pick})
                    self.resultReady.emit("S6")
                    self._pause_ms(STEP_PAUSE_MS)
                    self._step("S6", "完成", f"pallet_id={pallet_id}")

                    # ⑦ 算插取坐标 + 下传
                    if not self._gate():
                        break
                    self._step("S7", "进行中", f"第 {pi}/{pallet_count} 托盘")
                    payload = {
                        "托盘": pi,
                        "拍照时PLC坐标": [pick["pick_capture_x"], pick["pick_capture_y"],
                                     pick["pick_capture_z"], pick["pick_capture_r"]],
                        "算法插取坐标": [pick["pick_result_x"], pick["pick_result_y"],
                                     pick["pick_result_z"], pick["pick_result_r"]],
                    }
                    if not self._transfer("VISION_FORK", f"S7-插取{pi}", payload, run_id, pallet_id):
                        break
                    self._pause_ms(STEP_PAUSE_MS)
                    self._step("S7", "完成", "插取坐标已记录")
                    self.resultReady.emit("S7")

                    # ⑧ 插取 + PLC 放货（模拟）
                    if not self._gate():
                        break
                    self._step("S8", "进行中", f"第 {pi}/{pallet_count} 托盘插取并放货")
                    place = simulator.fake_mech_place(run_id, pi)
                    self.db.update("pallet_task", "pallet_id", pallet_id, {
                        "pick_done": 1,
                        "place_plc_json": place["place_plc_json"],
                    })
                    self.resultReady.emit("S8")
                    self._pause_ms(STEP_PAUSE_MS)
                    self._step("S8", "完成", "插取完成，叉臂已到放货位")

                    # ⑨ 放货后拍照 + 下传
                    if not self._gate():
                        break
                    self._step("S9", "进行中", f"第 {pi}/{pallet_count} 托盘放货后拍照")
                    self.db.update("pallet_task", "pallet_id", pallet_id, {
                        "place_capture_x": place["place_capture_x"],
                        "place_capture_y": place["place_capture_y"],
                        "place_capture_z": place["place_capture_z"],
                        "place_capture_r": place["place_capture_r"],
                        "place_photo_path": place["place_photo_path"],
                    })
                    self.resultReady.emit("S9")
                    payload = {
                        "托盘": pi,
                        "放货后叉臂拍照位PLC坐标": [place["place_capture_x"], place["place_capture_y"],
                                            place["place_capture_z"], place["place_capture_r"]],
                    }
                    if not self._transfer("VISION_FORK", f"S9-放货拍照{pi}", payload, run_id, pallet_id):
                        break
                    self._pause_ms(STEP_PAUSE_MS)
                    self._step("S9", "完成", "放货后照片已留底")

                    # ⑩ 实际位置与偏差 + 垂直度
                    if not self._gate():
                        break
                    self._step("S10", "进行中", f"第 {pi}/{pallet_count} 托盘")
                    self.db.update("pallet_task", "pallet_id", pallet_id, {
                        "actual_pose_json": place["actual_pose_json"],
                        "deviation_json": place["deviation_json"],
                        "finished_at": now_text(),
                    })
                    check_id = self.db.insert("verticality_check", {
                        "run_id": run_id,
                        "pallet_id": pallet_id,
                        "center_deflect_0": place["center_deflect_0"],
                        "center_deflect_1": place["center_deflect_1"],
                        "captured_at": now_text(),
                    })
                    self.resultReady.emit("S10")
                    payload = {
                        "托盘": pi,
                        "中心点偏转0(mm)": place["center_deflect_0"],
                        "中心点偏转1(mm)": place["center_deflect_1"],
                    }
                    if not self._transfer("VERTICALITY", f"S10-垂直度{pi}", payload, run_id, pallet_id):
                        break
                    self._pause_ms(PALLET_PAUSE_MS)
                    self._step("S10", "完成", f"check_id={check_id}，偏差={place['_deviation']} mm")
                    self._log(f"第 {pi}/{pallet_count} 托盘装车完成")

                # 收车
                self.db.update("vehicle_run", "run_id", run_id, {
                    "end_time": now_text(),
                    "status": "已完成",
                })
                self._log(f"第 {vi}/{vehicle_count} 辆车装车完成")
                self._pause_ms(VEHICLE_PAUSE_MS)

            self._log("全部车辆流程结束")
        except Exception as exc:
            self._log(f"流程异常：{type(exc).__name__}: {exc}")
        finally:
            self.running = False
            self.current_run_id = None
            self.finished.emit()
