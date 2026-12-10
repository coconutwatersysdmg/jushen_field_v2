"""Read the original PLC event and its durable Mech source-file assignment side by side."""
import csv
from pathlib import Path

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QDialog, QFileDialog, QHBoxLayout,
                               QLabel, QMessageBox, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout)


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
        for run in db.fetch('vehicle_run', order='run_id DESC', limit=1000):
            serial = run.get('vehicle_serial')
            self.serials[run['run_id']] = serial
            label = f'流水号 {serial}' if serial is not None else '待流水号'
            self.runs.addItem(f"{label} · 车次 {run['run_id']} · {run.get('start_time') or ''}", run['run_id'])
        if self.runs.findData(active_run) >= 0:
            self.runs.setCurrentIndex(self.runs.findData(active_run))
        controls.addWidget(self.runs)
        controls.addStretch()
        export = QPushButton('导出当前车次 CSV')
        export.clicked.connect(self.export)
        controls.addWidget(export)
        layout.addLayout(controls)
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

    def refresh(self):
        run = self.runs.currentData()
        if run is None:
            return
        signals = self.db.fetch('plc_db200_fork_send', where='vehicle_cycle_id=%s',
                                params=(run,), order='id')
        by_key = {row['sample_key']: row for row in signals}
        assignments = {row['key']: row for row in self.queue.status(run)}
        labels = {'waiting': '等当次目录清单', 'preview': '已认领，等待彩色图',
                  'inputs': '彩色图已到，补计算文件', 'register': '计算文件已到',
                  'complete': '已记录计算结果', 'review': '待核对'}
        rows = []
        for key in dict.fromkeys([*by_key, *assignments]):
            pick = assignments.get(key, {})
            event = by_key.get(key, {})
            rows.append([event.get('pallet_seq') or pick.get('pallet_seq'), event.get('received_at'),
                         key, pick.get('stamp'), pick.get('rgb'),
                         labels.get(pick.get('state'), '无对应清单记录'), pick.get('candidate_rgb'),
                         pick.get('reason')])
        if rows == self.rows:
            return
        self.rows = rows
        self.table.setRowCount(len(rows))
        for i, row in enumerate(rows):
            for j, value in enumerate(row):
                text = '' if value is None else str(value)
                item = QTableWidgetItem(text)
                item.setToolTip(text)
                self.table.setItem(i, j, item)
        self.table.resizeColumnsToContents()

    def export(self):
        if not self.rows:
            return
        run = self.runs.currentData()
        path, _ = QFileDialog.getSaveFileName(self, '导出当前车次名单', f'车次{run}_梅卡叉取照片.csv',
                                              'CSV (*.csv)')
        if path:
            try:
                with Path(path).open('w', encoding='utf-8-sig', newline='') as stream:
                    writer = csv.writer(stream)
                    writer.writerow(('车次 ID', 'PLC 流水号', *self.columns))
                    writer.writerows((run, self.serials.get(run), *row) for row in self.rows)
            except OSError as exc:
                QMessageBox.warning(self, '导出名单', str(exc))
