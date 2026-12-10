"""Read the original PLC event and its durable Mech source-file assignment side by side."""
import csv
from pathlib import Path
from time import monotonic

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QDialog, QFileDialog, QHBoxLayout,
                               QLabel, QMessageBox, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout)

from services.mech_pick_service import pick_signals


class MechPickListDialog(QDialog):
    columns = ('托盘', 'PLC 信号时间', 'PLC 事件编号', '已认领的拍摄时间', '已认领的工控机相对路径',
               '进度', '待核对时看到的最新图', '待核对原因')

    def __init__(self, db, queue, active_run, parent=None):
        super().__init__(parent)
        self.db, self.queue = db, queue
        self.setWindowTitle('梅卡叉取信号与照片名单')
        self.resize(1120, 540)
        layout = QVBoxLayout(self)
        controls = QHBoxLayout()
        controls.addWidget(QLabel('车次'))
        self.runs = QComboBox()
        self.serials = {}
        self.runs.addItem('待流水号的叉取', None)
        self._next_run_refresh = 0
        self._refresh_runs(active_run)
        controls.addWidget(self.runs)
        controls.addStretch()
        export = QPushButton('导出当前名单 CSV')
        export.clicked.connect(self.export)
        controls.addWidget(export)
        layout.addLayout(controls)
        self.db_status = QLabel()
        layout.addWidget(self.db_status)
        self.db_status.hide()
        self.table = QTableWidget(0, len(self.columns))
        self.table.setHorizontalHeaderLabels(self.columns)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        layout.addWidget(self.table)
        self.rows = []
        self.runs.currentIndexChanged.connect(self.refresh)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(2000)
        self.refresh()

    def _refresh_runs(self, selected):
        if self._next_run_refresh > monotonic():
            return
        self._next_run_refresh = monotonic() + 10
        try:
            records = self.db.fetch('vehicle_run', order='run_id DESC', limit=1000)
        except Exception:
            # The local ledger is still readable during a MySQL reconnect.
            return
        serials = {row['run_id']: row.get('vehicle_serial') for row in records}
        if serials == self.serials:
            return
        self.serials = serials
        self.runs.blockSignals(True)
        try:
            self.runs.clear()
            self.runs.addItem('待流水号的叉取', None)
            for row in records:
                serial = row.get('vehicle_serial')
                label = f'流水号 {serial}' if serial else '待流水号'
                self.runs.addItem(f"{label} · 流程 {row['run_id']} · {row.get('start_time') or ''}", row['run_id'])
            self.runs.setCurrentIndex(max(0, self.runs.findData(selected)))
        finally:
            self.runs.blockSignals(False)

    def refresh(self):
        self._refresh_runs(self.runs.currentData())
        run = self.runs.currentData()
        jobs = self.queue.pending_bindings() if run is None else self.queue.status(run)
        assignments = {row['key']: row for row in jobs}
        try:
            if run is None:
                by_key = pick_signals(self.db, jobs)
            else:
                signals = self.db.fetch('plc_db200_fork_send', where='vehicle_cycle_id=%s',
                                        params=(run,), order='id')
                by_key = {row['sample_key']: row for row in signals}
            self.db_status.hide()
        except Exception as exc:
            by_key = {}
            self.db_status.setText(f'PLC 记录暂不可读，正在显示本机照片名单。{exc}')
            self.db_status.show()
        labels = {'waiting': '等当次目录清单', 'preview': '已认领，等待彩色图',
                  'inputs': '彩色图已到，补计算文件', 'register': '计算文件已到',
                  'complete': '已记录计算结果', 'review': '待核对'}
        rows = []
        for key in dict.fromkeys([*assignments, *by_key] if run is None else [*by_key, *assignments]):
            pick = assignments.get(key, {})
            event = by_key.get(key, {})
            status = labels.get(pick.get('state'), '无对应清单记录')
            if pick.get('awaiting_vehicle'):
                status = ('流水号关联待核对 · ' if pick.get('binding_issue') else '待流水号 · ') + status
            event_run = event.get('vehicle_cycle_id') or pick.get('run_id') or run
            rows.append([event_run, event.get('vehicle_serial') or self.serials.get(event_run),
                         event.get('pallet_seq') or pick.get('pallet_seq'), event.get('received_at'),
                         key, pick.get('stamp'), pick.get('rgb'),
                         status, pick.get('candidate_rgb'), pick.get('binding_issue') or pick.get('reason')])
        if rows == self.rows:
            return
        self.rows = rows
        self.table.setRowCount(len(rows))
        for i, row in enumerate(rows):
            for j, value in enumerate(row[2:]):
                text = '' if value is None else str(value)
                item = QTableWidgetItem(text)
                item.setToolTip(text)
                self.table.setItem(i, j, item)
        self.table.resizeColumnsToContents()

    def export(self):
        if not self.rows:
            return
        run = self.runs.currentData()
        label = f'流程{run}' if run is not None else '待流水号'
        path, _ = QFileDialog.getSaveFileName(self, '导出当前名单', f'{label}_梅卡叉取照片.csv',
                                              'CSV (*.csv)')
        if path:
            try:
                with Path(path).open('w', encoding='utf-8-sig', newline='') as stream:
                    writer = csv.writer(stream)
                    writer.writerow(('车次 ID', 'PLC 流水号', *self.columns))
                    writer.writerows(self.rows)
            except OSError as exc:
                QMessageBox.warning(self, '导出名单', str(exc))
