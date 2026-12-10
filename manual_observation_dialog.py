"""Operator entry for a placed pallet, with a selectable actual observation time."""
from PySide6.QtCore import QDateTime
from PySide6.QtWidgets import (QComboBox, QDateTimeEdit, QDialog, QDialogButtonBox, QFileDialog,
    QFormLayout, QHBoxLayout, QLineEdit, QMessageBox, QPlainTextEdit, QPushButton, QSpinBox)


class ManualObservationDialog(QDialog):
    def __init__(self, store, runs, selected_run, pallet_no, parent=None, *, photo_path=None):
        super().__init__(parent)
        self.store = store
        self.setWindowTitle('登记放置后监测')
        form = QFormLayout(self)
        self.run = QComboBox()
        for row in runs:
            serial = row.get('vehicle_serial')
            label = f"流水号 {serial}" if serial is not None else '待流水号'
            self.run.addItem(f"{label} · 车次 {row['run_id']} · {row.get('start_time') or ''}", row['run_id'])
        current = self.run.findData(selected_run) if isinstance(selected_run, int) else -1
        if photo_path and current < 0:
            if not isinstance(selected_run, int) or selected_run < 1:
                raise ValueError('已领取的放置照片缺少车次')
            self.run.addItem(f'车次 {selected_run}', selected_run)
            current = self.run.count() - 1
        if current >= 0:
            self.run.setCurrentIndex(current)
        self.pallet = QSpinBox()
        if photo_path and (not isinstance(pallet_no, int) or pallet_no < 1):
            raise ValueError('已领取的放置照片缺少托盘序号')
        self.pallet.setRange(1, max(200, pallet_no or 1))
        self.pallet.setValue(pallet_no or 1)
        self.when = QDateTimeEdit(QDateTime.currentDateTime())
        self.when.setCalendarPopup(True)
        self.when.setDisplayFormat('yyyy-MM-dd HH:mm:ss.zzz')
        self.operator = QLineEdit()
        self.operator.setMaxLength(100)
        self.note = QPlainTextEdit()
        self.note.setPlaceholderText('填写实测位置、偏差及单位，或记录现场观测情况')
        self.photo = QLineEdit()
        self.photo.setReadOnly(True)
        choose = QPushButton('选择照片')
        choose.clicked.connect(self.choose_photo)
        if photo_path:
            self.run.setEnabled(False)
            self.pallet.setReadOnly(True)
            self.pallet.setEnabled(False)
            self.photo.setText(str(photo_path))
            self.photo.setToolTip(str(photo_path))
            choose.hide()
        attachment = QHBoxLayout()
        attachment.addWidget(self.photo)
        attachment.addWidget(choose)
        form.addRow('车次', self.run)
        form.addRow('车内托盘号', self.pallet)
        form.addRow('实际观测时间', self.when)
        form.addRow('记录人', self.operator)
        form.addRow('实测记录', self.note)
        form.addRow('本托盘的动态监测照片' if photo_path else '动态监测照片（选填）', attachment)
        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.save)
        buttons.rejected.connect(self.reject)
        form.addRow(buttons)

    def choose_photo(self):
        path, _ = QFileDialog.getOpenFileName(self, '选择本托盘放置后的照片', '',
            '图像 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)')
        if path:
            self.photo.setText(path)

    def save(self):
        try:
            self.store.record_observation(self.run.currentData(), self.pallet.value(),
                self.when.dateTime().toPython(), self.operator.text(), self.note.toPlainText(), self.photo.text())
        except Exception as exc:
            QMessageBox.warning(self, '人工监测', str(exc))
            return
        self.accept()
