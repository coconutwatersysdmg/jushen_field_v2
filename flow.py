# -*- coding: utf-8 -*-
"""按《现场装车作业流程图》实现的十步流程引擎。

层级关系：
  一辆车（run_id）
    ├── ② 雷达扫描 1 次 → ③ 粗角点/引导坐标
    ├── ④ 海康逐个角点拍照 → ⑤ 由图像算角点
    └── 托盘循环（round_no）
          ├── ⑥ 拍插孔 → ⑦ 算插取坐标 → ⑧ 插取/放货
          └── ⑨ 放货后拍照 → ⑩ 实际位置与偏差
现场采集独立运行；流程结果在本地留档，模拟模式可演练 ACK。
"""
from __future__ import annotations

import json
import threading
import time
from typing import Any

from PySide6.QtCore import QObject, Signal

from config import (ACK_WAIT_SLICE_S, OFFLINE_COMPARE)
from db200 import FieldDB200, SimulatedDB200
from storage import Database, now_text

STEPS: list[tuple[str, str]] = [
    ("S1", "① 开始一辆车装车，选择车型"),
    ("S2", "② 雷达扫描车底板（每车一次）"),
    ("S3", "③ 粗角点与现场海康引导坐标（每车一次）"),
    ("S4", "④ PLC 到位，海康相机拍照（每车一次）"),
    ("S5", "⑤ 海康图像算四角点（每车一次）"),
    ("S6", "⑥ 梅卡相机拍托盘插孔（每托盘）"),
    ("S7", "⑦ 梅卡图像算插孔坐标（每托盘）"),
    ("S8", "⑧ 按插孔坐标插取，PLC 放货（每托盘）"),
    ("S9", "⑨ 梅卡放货后拍照（每托盘）"),
    ("S10", "⑩ 算货物实际位置与偏差（每托盘）"),
]


class _FieldCycleClosed(Exception):
    """The PLC closed the current vehicle while the flow was waiting for input."""


class FlowEngine(QObject):
    stepChanged = Signal(str, str, str)
    resultReady = Signal(str)  # 某一步结果刚落库，界面立即刷新
    logMessage = Signal(str)
    progress = Signal(int, int, int, int)
    finished = Signal()

    def __init__(self, db: Database, db200: SimulatedDB200 | FieldDB200, parent=None):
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

    def _wait_site_guidance(self, measure_id: int, corner_count: int):
        """Wait for an explicitly associated site packet; never derive guidance."""
        self._step('S3','等待','待现场提供海康引导坐标')
        while self._gate():
            rows=self.db.fetch('radar_measure',where='measure_id=%s',params=(measure_id,),limit=1)
            reference=(rows[0].get('reference_result_json') if rows else None) or {}
            if isinstance(reference,str):reference=json.loads(reference)
            guide=reference.get('hik_guide_plc_coordinates')
            if isinstance(guide,list) and len(guide)==corner_count:
                return guide
            self._wait_for_input()
        return None

    def _wait_for_input(self):
        if isinstance(self.db200, FieldDB200) and self.current_run_id is not None:
            rows = self.db.fetch("vehicle_run", where="run_id=%s", params=(self.current_run_id,), limit=1)
            if rows and rows[0].get("end_time") is not None:
                raise _FieldCycleClosed()
        self.stop_event.wait(.2)

    def _wait_for_field_run(self, previous_id):
        self._step("S1", "等待", "等待本 PLC 的雷达拍照或提前叉取信号")
        while self._gate():
            rows = self.db.fetch(
                "vehicle_run",
                where="plc_endpoint=%s AND end_time IS NULL AND status IN (%s,%s) AND run_id>%s",
                params=(self.db200.endpoint, "待流水号", "进行中", previous_id),
                order="run_id", limit=1,
            )
            if rows:
                return rows[0]["run_id"]
            self.stop_event.wait(.2)
        raise InterruptedError("流程已停止")

    def _transfer(self, group: str, step_code: str, payload: dict[str, Any],
                  run_id: int, pallet_id: int | None = None) -> bool:
        # 离线对比：结果只留本地记录，不写 DB200、也不等 PLC ACK。
        if OFFLINE_COMPARE or isinstance(self.db200, FieldDB200):
            self.db.insert("transfer_log", {
                "run_id": run_id,
                "pallet_id": pallet_id,
                "group_code": group,
                "step_code": step_code,
                "payload_json": json.dumps(payload, ensure_ascii=False),
                "sent_at": now_text(),
                "ack_received": None,
                "parse_status": "仅本地记录",
            })
            self._log(f"流程结果已在本地留档 {group} / {step_code}")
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

    def _wait_record(self, table, where, params, ready, *, latest_only=False):
        """Consume a real result bound to this workflow; never create sample input."""
        keys = {'radar_measure': 'measure_id', 'hik_photo': 'photo_id',
                'pallet_task': 'pallet_id', 'verticality_check': 'check_id'}
        while self._gate():
            rows = self.db.fetch(table, where=where, params=params,
                                 order=keys[table] + ' DESC', limit=1 if latest_only else 30)
            for row in (rows[:1] if latest_only else rows):
                if ready(row):
                    return row
            self._wait_for_input()
        return None

    @staticmethod
    def _world_ready(row, prefix='result_'):
        from math import isfinite
        try:
            return all(isfinite(float(row[prefix + axis])) for axis in 'xyz')
        except (KeyError, TypeError, ValueError, OverflowError):
            return False

    def _required_record(self, table, where, params, ready, *, latest_only=False):
        row = self._wait_record(table, where, params, ready, latest_only=latest_only)
        if row is None:
            raise InterruptedError('流程已停止')
        return row

    def _wait_corner_result(self, run_id, corner_no):
        return self._required_record('hik_photo', 'run_id=%s AND corner_no=%s', (run_id, corner_no),
            lambda r: r.get('pose_status') == 'completed' and r.get('world_coordinate_frame') == 'world'
            and self._world_ready(r), latest_only=True)

    def _send_result(self, group, step, payload, run_id, pallet_id=None):
        if not self._transfer(group, step, payload, run_id, pallet_id):
            raise InterruptedError('流程已停止')

    @staticmethod
    def _pick_result_ready(record):
        from services.mech_capture_store import saved_prediction
        result=saved_prediction(record,'pick');world=result.get('world_result') or {}
        if not (result.get('prediction') or {}).get('success') or not world.get('world_ready') or world.get('unit')!='mm' or world.get('coordinate_frame')!='plc_base':return False
        xyz=world.get('world_xyz_mm')
        return (FlowEngine._world_ready(record,'pick_result_') and isinstance(xyz,list) and len(xyz)==3
            and all(abs(float(record['pick_result_'+a])-float(xyz[i]))<1e-6 for i,a in enumerate('xyz')))

    def _process_vehicle(self, run_id, vi, corner_count, pallet_count):
        self._step('S2', '等待', '等待本流程真实雷达点云处理完成')
        radar = self._required_record('radar_measure', 'run_id=%s', (run_id,),
            lambda r: r.get('processing_status') == 'completed' and bool(r.get('corners_json')))
        measure_id = radar['measure_id']
        corners = json.loads(radar['corners_json']) if isinstance(radar['corners_json'], str) else radar['corners_json']
        count = len(corners) if len(corners) in (4, 8) else corner_count
        self._send_result('RADAR', 'S2-雷达测量', {
            '角点坐标': corners, '底板长': radar.get('length'),
            '底板宽': radar.get('width'), '底板高': radar.get('height'),
            '单板/高低板': radar.get('high_low_board_flag'),
            '有无前挡板': radar.get('has_front_baffle'), '有无垫木': radar.get('has_dunnage'),
            '偏转角度': radar.get('deflection_angle'),
        }, run_id)
        self._step('S2', '完成', f'测量记录={measure_id}')
        self.resultReady.emit('S2')

        guide = self._wait_site_guidance(measure_id, count)
        if guide is None:
            raise InterruptedError('流程已停止')
        self._step('S3', '完成', f'收到现场 {count} 组海康引导坐标')
        self.resultReady.emit('S3')

        for ci in range(1, count + 1):
            self.current_corner = ci
            self.progress.emit(vi, 0, ci, count)
            self._step('S4', '等待', f'等待 P{ci} 实拍图像与实际 PLC 拍照位')
            photo = self._required_record('hik_photo', 'run_id=%s AND corner_no=%s', (run_id, ci),
                lambda r: bool(r.get('photo_path')), latest_only=True)
            self._step('S4', '进行中', f'已收到 P{ci} 图像')
            self._step('S5', '等待', f'等待 P{ci} 世界坐标解算完成')
            photo = self._wait_corner_result(run_id, ci)
            self._send_result('VISION_CORNER', f'S4-S5-角点{ci}', {
                '角点编号': ci,
                '拍照位PLC坐标': [photo.get('capture_' + a) for a in 'xyzr'],
                '角点世界坐标': [photo['result_' + a] for a in 'xyz'],
            }, run_id)
            self.resultReady.emit('S5')
        self._step('S4', '完成', f'{count} 个角点照片已记录')
        self._step('S5', '完成', f'{count} 个角点世界坐标已记录')

        for pi in range(1, pallet_count + 1):
            self.current_pallet = pi
            self.progress.emit(vi, pi, count, count)
            self._step('S6', '等待', f'等待第 {pi} 个实际插孔采集记录')
            pick = self._required_record('pallet_task', 'run_id=%s AND round_no=%s', (run_id, pi),
                lambda r: bool(r.get('pick_photo_path')))
            pallet_id = pick['pallet_id']
            self._step('S6', '完成', f'托盘记录={pallet_id}')
            self.resultReady.emit('S6')
            self._step('S7', '等待', '等待插孔算法输出实际三维插取坐标')
            pick = self._required_record('pallet_task', 'pallet_id=%s', (pallet_id,),
                self._pick_result_ready)
            self._send_result('VISION_FORK', f'S7-插取{pi}', {
                '托盘': pi, '拍照时PLC坐标': [pick.get('pick_capture_' + a) for a in 'xyzr'],
                '算法插取坐标': [pick['pick_result_' + a] for a in 'xyz'],
            }, run_id, pallet_id)
            self._step('S7', '完成', '实际插取坐标已记录')
            self.resultReady.emit('S7')

            self._step('S8', '等待', '等待现场 PLC 插取及放货完成反馈')
            self._required_record('pallet_task', 'pallet_id=%s', (pallet_id,), lambda r: bool(r.get('pick_done')))
            self._step('S8', '完成', '收到现场完成反馈')
            self.resultReady.emit('S8')
            self._step('S9', '等待', '等待实际放货后图像及 PLC 拍照位')
            placed = self._required_record('pallet_task', 'pallet_id=%s', (pallet_id,),
                lambda r: bool(r.get('place_photo_path')) and self._world_ready(r, 'place_capture_')
                and r.get('place_capture_r') is not None)
            self._send_result('VISION_FORK', f'S9-放货拍照{pi}', {
                '托盘': pi, '放货后叉臂拍照位PLC坐标': [placed['place_capture_' + a] for a in 'xyzr'],
            }, run_id, pallet_id)
            self._step('S9', '完成', '实际放货后照片已记录')
            self.resultReady.emit('S9')
            self._step('S10', '等待', '等待货物动态监测算法结果，未接入时保持等待')
            self._required_record('pallet_task', 'pallet_id=%s', (pallet_id,),
                lambda r: bool(r.get('deviation_json')) and bool(r.get('finished_at')))
            check = self._required_record('verticality_check', 'run_id=%s AND pallet_id=%s', (run_id, pallet_id),
                lambda r: r.get('center_deflect_0') is not None and r.get('center_deflect_1') is not None)
            self._send_result('VERTICALITY', f'S10-垂直度{pi}', {
                '托盘': pi, '中心点偏转0(mm)': check['center_deflect_0'],
                '中心点偏转1(mm)': check['center_deflect_1'],
            }, run_id, pallet_id)
            self._step('S10', '完成', '实际监测结果已记录')
            self.resultReady.emit('S10')

    def _run(self, vehicle_type: str, corner_count: int,
             pallet_count: int, vehicle_count: int) -> None:
        run_id = None
        field_mode = isinstance(self.db200, FieldDB200)
        previous_id = 0
        try:
            for vi in range(1, vehicle_count + 1):
                if not self._gate():
                    break
                for key, _ in STEPS:
                    self._step(key, '等待')
                self._step('S1', '进行中', f'车型={vehicle_type}')
                if field_mode:
                    self.current_run_id = None
                    self.db.set_state('current_run_id', None)
                    run_id = self._wait_for_field_run(previous_id)
                    previous_id = run_id
                    self.db.update('vehicle_run', 'run_id', run_id, {'vehicle_type': vehicle_type})
                else:
                    run_id = self.db.insert('vehicle_run', {
                        'vehicle_type': vehicle_type, 'start_time': now_text(), 'status': '进行中',
                    })
                self.current_run_id = run_id
                self.db.set_state('current_run_id', run_id)
                self._step('S1', '完成', f'流程编号={run_id}')
                self.resultReady.emit('S1')

                try:
                    self._process_vehicle(run_id, vi, corner_count, pallet_count)
                except _FieldCycleClosed:
                    self._log(f'PLC 已结束车次 {run_id}，结束等待该车的后续输入')
                    continue
                if not field_mode:
                    self.db.update('vehicle_run', 'run_id', run_id, {'end_time': now_text(), 'status': '已完成'})
                self._log(f'流程 {run_id} 已完成')
                run_id = None
        except InterruptedError:
            if run_id is not None and not field_mode:
                self.db.update('vehicle_run', 'run_id', run_id, {'end_time': now_text(), 'status': '已停止'})
            self._log('流程已停止；实际采集记录保留')
        except Exception as exc:
            if run_id is not None and not field_mode:
                self.db.update('vehicle_run', 'run_id', run_id, {'status': '异常'})
            self._log(f'流程异常：{type(exc).__name__}: {exc}')
        finally:
            self.running = False
            self.current_run_id = None
            self.db.set_state('current_run_id', None)
            self.finished.emit()
