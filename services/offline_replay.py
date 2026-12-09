"""Two-truck offline acceptance replay using the field window and its normal data views."""
from datetime import datetime
import json
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
from uuid import uuid4

from PySide6.QtCore import QObject, QTimer, Signal
from PySide6.QtWidgets import QCheckBox, QHBoxLayout, QLabel, QPushButton, QWidget

from config import GROUP_LABELS
from services.db200_layout import RADAR_PHOTO_FLAG, RADAR_SERIAL_WORD
from services.hik_corner_groups import FLAT_SHOTS, STEPPED_SHOTS
from storage import TABLES


# Only local tables read by the field pages. The column lists are shared with storage.Database.
_ROW_IDS = {
    'vehicle_run': 'run_id', 'radar_measure': 'measure_id', 'hik_photo': 'photo_id',
    'pallet_task': 'pallet_id', 'verticality_check': 'check_id', 'transfer_log': 'transfer_id',
    'mech_db200_compare': 'compare_id', 'radar_db200_link': 'link_id',
    'radar_db200_compare': 'compare_id', 'hik_db200_compare': 'compare_id',
    **{table: 'id' for table in TABLES if table.startswith('plc_db200_') and 'id' in TABLES[table]},
}


class ReplayDatabase:
    """Use the same scoped SELECTs as the live UI, on a new in-memory SQLite database."""

    def __init__(self):
        self.connection = sqlite3.connect(':memory:')
        self.connection.row_factory = sqlite3.Row
        for table, primary in _ROW_IDS.items():
            fields = ', '.join(f'`{c}`' for c in sorted(TABLES[table] - {primary}))
            self.connection.execute(f'CREATE TABLE `{table}` (`{primary}` INTEGER PRIMARY KEY, {fields})')

    def insert(self, table, values):
        columns = ', '.join(f'`{c}`' for c in values)
        placeholders = ', '.join('?' for _ in values)
        return self.connection.execute(
            f'INSERT INTO `{table}` ({columns}) VALUES ({placeholders})', tuple(values.values())
        ).lastrowid

    def update(self, table, key_col, key_value, values):
        fields = ', '.join(f'`{c}`=?' for c in values)
        self.connection.execute(f'UPDATE `{table}` SET {fields} WHERE `{key_col}`=?',
                                (*values.values(), key_value))

    def fetch(self, table, where='', params=(), order='', limit=0):
        if table not in _ROW_IDS:
            raise ValueError(f'离线库没有表 {table}')
        sql = f'SELECT * FROM `{table}`'
        if where:
            sql += ' WHERE ' + where.replace('%s', '?')
        if order:
            sql += ' ORDER BY ' + order
        if limit:
            sql += ' LIMIT ' + str(int(limit))
        return [dict(row) for row in self.connection.execute(sql, tuple(params))]

    def clear(self):
        for table in _ROW_IDS:
            self.connection.execute(f'DELETE FROM `{table}`')


class ReplayReceiver:
    endpoint = 'offline:two-truck-replay'
    protocol_label = '离线回放'
    connection_info = '窗口内模拟的 PLC 事件'
    on_signal = None
    on_vehicle_end = None

    def __init__(self, db):
        self.db = db
        self.listening = False
        self.times = {}
        self.last_radar_notice = None

    def start(self):
        self.times.clear()
        self.last_radar_notice = None
        self.listening = True

    def stop(self):
        self.listening = False
        self.times.clear()
        return True

    def status(self):
        return ('离线监听中' if self.listening else '离线监听已停止', '')

    def snapshot(self):
        return [dict(label=label, start_flag=1 if code in self.times else None,
                     done_flag=None, payload=self.times.get(code))
                for code, label in GROUP_LABELS.items()], []

    def radar(self, run, serial, stepped):
        if not self.listening:
            return False
        now = datetime.now().isoformat(' ', timespec='milliseconds')
        self.db.insert('vehicle_run', dict(run_id=run, vehicle_serial=serial, start_time=now,
                                           plc_endpoint=self.endpoint, status='进行中'))
        # Illustrative millimetre values, in physical point order P1..P4/P8.
        front_length, width, height = (4580, 2514, 1529) if stepped else (12890, 2514, 1216)
        sections = [(0, height), (front_length, height)]
        if stepped:
            sections.extend([(front_length, 1216), (12890, 1216)])
        points = [[x, y, z] for y, z in sections for x in (0, width)]
        site = {f'坐标{axis}{i}': value for i, xyz in enumerate(points, 1)
                for axis, value in zip('XYZ', xyz)}
        site.update(长度=front_length, 宽度=width, 高度=height, 有前挡板=1)
        if stepped:
            site.update(前车板长度=front_length, 前车板宽度=width, 前车板高度=height,
                        后车板长度=8310, 后车板宽度=width, 后车板高度=1216)
        local = dict(run_id=run, vehicle_serial=serial, source_mode='automatic',
                     high_low_board_flag=int(stepped), has_front_baffle=1, length=front_length+2,
                     width=width-1, height=height+1, scan_time=now, measured_at=now,
                     corners_json=json.dumps([[x, y, z+1] for x, y, z in points]),
                     processing_status='completed')
        if stepped:
            local.update(front_board_length=front_length+2, front_board_width=width-1,
                         front_board_height=height+1, rear_board_length=8311,
                         rear_board_width=width-1, rear_board_height=1217)
        self.db.insert('radar_measure', local)
        key = uuid4().hex
        self.db.insert('plc_db200_radar_send', dict(
            vehicle_cycle_id=run, vehicle_serial=serial, sample_key=key, endpoint=self.endpoint,
            received_at=now, radar_data_at=now, 高低板车标志=int(stepped),
            **{RADAR_PHOTO_FLAG: 1, RADAR_SERIAL_WORD: serial},
            **site,
        ))
        self.times['RADAR'] = now[11:]
        self.last_radar_notice = (self.on_signal, key, now)
        self.on_signal('雷达数据send', key, now)
        return True

    def finish(self, run):
        if self.listening:
            now = datetime.now().isoformat(' ', timespec='milliseconds')
            self.db.update('vehicle_run', 'run_id', run, dict(end_time=now, status='已完成'))
            self.on_vehicle_end(now)


class ReplayMonitor(QObject):
    """The same output signals as the live monitor, with no watchers or hardware jobs."""
    radarPcdReady = Signal(str, dict)
    manualPcdReady = Signal(str, dict)
    jobQueued = Signal(str, dict)
    processingProgress = Signal(str, str, int, str)
    cameraImageReady = Signal(str, str)
    monitorLog = Signal(str)

    def start(self):
        pass

    def stop(self):
        pass

    def submit_manual(self, *args):
        return False


class ReplayImageProcessor(QObject):
    """Supply labeled example results; the regular gallery independently decodes each TIFF."""
    completed = Signal(dict)
    model_signature = 'offline-example'

    def submit(self, job):
        if job.get('precompute'):
            return
        row = job['record']
        xyz = [row.get('site_result_' + axis) for axis in 'xyz']
        if job['device'] != 'hik' or None in xyz:
            return
        sample = dict(detections=[dict(x=74, y=80, confidence=1.0, pixel_xy=[74, 80])])
        payload = dict(job=job, prediction=sample,
                       world_result=dict(world_ready=True, world_xyz_mm=[x+2 for x in xyz],
                                         status='offline_sample', message='离线预设坐标'))
        self.completed.emit(payload)

    def calibration_source(self):
        return '离线预设结果'

    def cancel_waiting(self):
        pass

    def shutdown(self):
        pass


def create_replay_services(parent):
    db = ReplayDatabase()
    return db, ReplayReceiver(db), ReplayMonitor(parent)


def _write_sample(path, serial, point):
    """Generate a real 16-bit TIFF with a readable identity independent of the card label."""
    import cv2
    import numpy as np

    path.parent.mkdir(parents=True, exist_ok=True)
    image = np.full((190, 320), 6, np.uint8)
    cv2.rectangle(image, (74, 80), (285, 153), 128, 4)
    cv2.putText(image, f'P{point}', (8, 62), cv2.FONT_HERSHEY_SIMPLEX, 2.1, 240, 4)
    cv2.putText(image, f'TRUCK {serial}', (113, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.8, 216, 2)
    cv2.putText(image, 'OFFLINE TIFF', (8, 181), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 235, 2)
    ok, data = cv2.imencode('.tiff', image.astype(np.uint16) * 256)
    if not ok:
        raise OSError('未能生成离线 TIFF')
    data.tofile(path)


class TwoTruckReplay(QObject):
    def __init__(self, window, root_layout):
        super().__init__(window)
        self.window = window
        self.temp = TemporaryDirectory(prefix='jushen-offline-')
        self.first_run = 0
        self.pending = []
        self.timer = QTimer(self)
        self.timer.setInterval(1650)
        self.timer.timeout.connect(self.advance)
        self.closed = False

        bar = QWidget(window)
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(4, 0, 4, 0)
        layout.addWidget(QLabel('离线双车回放 · 模拟信号 / 合成 TIFF / 预设坐标'))
        self.message = QLabel('点「开始监听」等待第一辆车。')
        self.message.setWordWrap(True)
        layout.addWidget(self.message, 1)
        self.auto = QCheckBox('自动播放')
        self.auto.setChecked(True)
        self.auto.toggled.connect(self._set_timer)
        self.step = QPushButton('下一步')
        self.step.clicked.connect(self.advance)
        self.step.setEnabled(False)
        layout.addWidget(self.auto)
        layout.addWidget(self.step)
        root_layout.insertWidget(1, bar)
        window.setWindowTitle('离线双车回放 · 现场装车作业系统')
        window.btn_start.clicked.connect(self.begin)
        window.btn_stop.clicked.connect(self.stopped)
        window.btn_reset.clicked.connect(self.reset)

    def tell(self, message):
        self.message.setText(message)
        self.window._log('[离线回放] ' + message)

    def _set_timer(self):
        if self.auto.isChecked() and self.pending and self.window.field_receiver.listening:
            self.timer.start()
        else:
            self.timer.stop()

    def begin(self):
        if not self.window.field_receiver.listening:
            return
        self.window.db.clear()
        # Use new run IDs on repeat, including when queued GUI notifications still exist.
        self.first_run += 2
        self.pending = [('radar', 0, 0)]
        self.pending.extend(('shot', 0, n) for n in range(len(STEPPED_SHOTS)))
        self.pending.extend([('end', 0, 0), ('late', 0, 0), ('radar', 1, 0)])
        self.pending.extend(('shot', 1, n) for n in range(len(FLAT_SHOTS)))
        self.window.center_tab_bar.setCurrentIndex(2)
        self.step.setEnabled(True)
        self.tell('监听已开启，等待模拟雷达信号。')
        self._set_timer()

    def _photo(self, run, serial, point, sequence):
        path = Path(self.temp.name) / f'run-{run}' / 'intensity' / f'{sequence:02}_P{point}.tiff'
        _write_sample(path, serial, point)
        now = datetime.now().isoformat(' ', timespec='milliseconds')
        sample = uuid4().hex
        self.window.db.insert('plc_db200_corner_send', dict(sample_key=sample, vehicle_cycle_id=run,
                             vehicle_serial=serial, received_at=now))
        self.window.camera_store.register_hik(path, point, run_id=run, captured_at=now,
            capture_pose=[serial, point * 10, 1500, 90], signal_fields=dict(
                sample_key=sample, shot_no=sequence, vehicle_serial=serial,
                site_result_x=serial, site_result_y=point * 10, site_result_z=700+point))
        self.window.field_receiver.times['VISION_CORNER'] = now[11:]

    def advance(self):
        if not self.pending or not self.window.field_receiver.listening:
            return
        try:
            self._apply_event(*self.pending.pop(0))
        except Exception as exc:
            self.reset()
            self.tell(f'回放中断 · {exc}。点「停止」后可重新播放。')

    def _apply_event(self, kind, truck, n):
        run = self.first_run + truck
        serial = 128 + truck
        receiver = self.window.field_receiver
        if kind == 'radar':
            receiver.radar(run, serial, stepped=truck == 0)
            msg = f'雷达信号到达 · 流水号 {serial} · ' + ('高低板' if truck == 0 else '平板')
        elif kind == 'shot':
            plan = STEPPED_SHOTS if truck == 0 else FLAT_SHOTS
            point = plan[n]
            self._photo(run, serial, point, n+1)
            msg = f'{serial} · 第 {n+1}/{len(plan)} 张强度图已到达 · P{point}'
        elif kind == 'end':
            receiver.finish(run)
            msg = f'{serial} 整车结束，查看车号、图片和结果栏是否清空。'
        else:
            self.window.monitor.radarPcdReady.emit('', dict(workflow_run_id=run, lidar_measure_id=777,
                                                           success=True, input_source='automatic'))
            msg = f'已投递 {serial} 的迟到雷达结果，查看界面是否仍为空。'
        self.window.refresh()
        if not self.pending:
            self.timer.stop()
            self.step.setEnabled(False)
            msg += '。点「停止」测试停止后到达的雷达信号。'
        self.tell(msg)

    def stopped(self):
        self.pending.clear()
        self.step.setEnabled(False)
        self.timer.stop()
        # Drive the same receiver entry point after Stop. A stopped receiver must discard it.
        receiver = self.window.field_receiver
        got_through = receiver.radar(self.first_run+2, 130, stepped=False)
        # A previously received Qt notification can also be queued before Stop and delivered after it.
        if receiver.last_radar_notice:
            notify, key, at = receiver.last_radar_notice
            notify('雷达数据send', key, at)
        self.window.refresh()
        if got_through or self.window.field_session_run_id is not None:
            self.tell('停止后模拟信号进入了本次会话，请检查结果。')
        else:
            self.tell('已停止，随后发送的 130 号雷达信号已忽略。点「开始监听」可从头重播。')

    def reset(self):
        self.pending.clear()
        self.timer.stop()
        self.step.setEnabled(False)
        self.tell('回放已重置，点「开始监听」可从头重播。')

    def shutdown(self):
        if not self.closed:
            self.closed = True
            self.timer.stop()
            self.pending.clear()
            self.window.db.connection.close()
            self.temp.cleanup()


def install_replay_controls(window, root_layout):
    window.replay_controller = TwoTruckReplay(window, root_layout)

