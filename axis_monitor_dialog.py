"""装车机械臂 X、Y、Z、R 轴的只读监视窗口。"""

from math import ceil

import numpy as np

from PySide6.QtCore import QPointF, QSize, Qt, QTimer
from PySide6.QtGui import QFont, QFontInfo, QFontMetricsF, QPainter, QPalette, QTextLayout, QTextOption
from PySide6.QtWidgets import (
    QComboBox, QDialog, QDialogButtonBox, QFormLayout, QGridLayout, QGroupBox, QLabel,
    QLayout, QLineEdit, QPushButton, QScrollArea, QSizePolicy, QSpinBox, QVBoxLayout, QWidget,
)

from services.axis_settings import AxisAddress, AxisSettings, save_axis_settings


def _spin(minimum, maximum, value):
    editor = QSpinBox()
    editor.setRange(minimum, maximum)
    editor.setValue(value)
    return editor


class AxisSettingsDialog(QDialog):
    def __init__(self, settings, parent):
        super().__init__(parent)
        self.setWindowTitle("连接与地址设置")
        self.settings = settings
        layout = QVBoxLayout(self)
        form = QFormLayout()
        self.host = QLineEdit(settings.host)
        self.port = _spin(1, 65535, settings.port)
        self.rack = _spin(0, 7, settings.rack)
        self.slot = _spin(0, 31, settings.slot)
        self.period = _spin(100, 60000, settings.interval_ms)
        for title, editor in (("PLC 地址", self.host), ("TCP 端口", self.port),
                              ("机架", self.rack), ("槽号", self.slot), ("读取间隔 (ms)", self.period)):
            form.addRow(title, editor)
        layout.addLayout(form)

        grid = QGridLayout()
        for column, title in enumerate(("轴", "DB 块号", "字节偏移", "数据类型")):
            grid.addWidget(QLabel(title), 0, column)
        self.addresses = []
        for row, (axis, address) in enumerate(zip("XYZR", settings.axes), 1):
            db = _spin(1, 65535, address.db)
            offset = _spin(0, 2097144, address.offset)
            data_type = QComboBox()
            data_type.addItems(("DINT", "REAL", "LREAL"))
            data_type.setCurrentText(address.data_type)
            grid.addWidget(QLabel(axis), row, 0)
            for column, editor in enumerate((db, offset, data_type), 1):
                grid.addWidget(editor, row, column)
            self.addresses.append((db, offset, data_type))
        layout.addLayout(grid)
        self.error = QLabel()
        self.error.setTextFormat(Qt.TextFormat.PlainText)
        self.error.setWordWrap(True)
        self.error.setStyleSheet("color:#9a3527")
        self.error.hide()
        layout.addWidget(self.error)
        buttons = QDialogButtonBox()
        buttons.addButton("保存", QDialogButtonBox.ButtonRole.AcceptRole)
        buttons.addButton("取消", QDialogButtonBox.ButtonRole.RejectRole)
        buttons.accepted.connect(self._save)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _save(self):
        try:
            axes = tuple(AxisAddress(db.value(), offset.value(), kind.currentText())
                         for db, offset, kind in self.addresses)
            settings = AxisSettings(self.host.text().strip(), self.port.value(), self.rack.value(),
                                    self.slot.value(), self.period.value(), axes)
            save_axis_settings(settings)
        except (ValueError, OSError) as exc:
            self.error.setText(f"设置保存失败　{exc}")
            self.error.show()
            return
        self.settings = settings
        self.accept()


class AxisValueLabel(QLabel):
    """Fit the original numeric text on one line or wrap it at a readable size."""

    _padding = 4

    def __init__(self, axis):
        super().__init__("—")
        self.setTextFormat(Qt.TextFormat.PlainText)
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        self.setStyleSheet("font-size:22px;font-weight:600;color:#315f85;")
        self.setAccessibleName(f"{axis} 轴 PLC 当前值")
        self.ensurePolished()
        self._sized_width = None
        self._shrink_timer = QTimer(self)
        self._shrink_timer.setSingleShot(True)
        self._shrink_timer.setInterval(1200)
        self._shrink_timer.timeout.connect(lambda: self._reserve_height(allow_shrink=True))

    def sizeHint(self):
        # A new sample must never widen a column at the expense of its neighbours.
        return QSize(self.fontMetrics().horizontalAdvance("-2147483648") + 12,
                     self.fontMetrics().height() + 2 * self._padding)

    def minimumSizeHint(self):
        return QSize(32, self.sizeHint().height())

    def _text_layout(self, width):
        available = max(1, width - 2 * self._padding)
        font = QFont(self.font())
        pixels = font.pixelSize()
        if pixels < 1:
            pixels = max(1, QFontInfo(font).pixelSize())
        smallest = max(1, round(pixels * 0.65))
        text = self.text()
        while pixels > smallest and QFontMetricsF(font, self).horizontalAdvance(text) > available:
            pixels -= 1
            font.setPixelSize(pixels)
        option = QTextOption(Qt.AlignmentFlag.AlignHCenter)
        option.setWrapMode(QTextOption.WrapMode.WrapAnywhere)
        layout = QTextLayout(text, font, self)
        layout.setTextOption(option)
        layout.beginLayout()
        top = 0
        while True:
            line = layout.createLine()
            if not line.isValid():
                break
            line.setLineWidth(available)
            line.setPosition(QPointF(0, top))
            top += ceil(line.height())
        layout.endLayout()
        return layout

    def _reserve_height(self, allow_shrink=False):
        needed = ceil(self._text_layout(self.width()).boundingRect().height()) + 2 * self._padding
        needed = max(needed, self.minimumSizeHint().height())
        if self._sized_width != self.width() or needed >= self.minimumHeight() or allow_shrink:
            self._shrink_timer.stop()
            self._sized_width = self.width()
            self.setMinimumHeight(needed)
        elif not self._shrink_timer.isActive():
            # Don't move the surrounding controls on each short/long sample.
            self._shrink_timer.start()

    def setText(self, text):
        if text != self.text():
            super().setText(text)
            self._reserve_height()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self._sized_width != event.size().width():
            self._reserve_height()

    def paintEvent(self, event):
        layout = self._text_layout(self.width())
        painter = QPainter(self)
        painter.setPen(self.palette().color(QPalette.ColorRole.WindowText))
        top = (self.height() - layout.boundingRect().height()) / 2
        layout.draw(painter, QPointF(self._padding, top))


class AxisMonitorDialog(QDialog):
    def __init__(self, monitor, parent=None, *, settings_error=""):
        super().__init__(parent)
        self.monitor = monitor
        self.settings_error = settings_error
        self.setWindowTitle("机械臂实时坐标")
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        scroll.setWidgetResizable(True)
        outer.addWidget(scroll)
        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setSizeConstraint(QLayout.SizeConstraint.SetMinimumSize)
        group = QGroupBox("实时轴坐标 · PLC 当前值")
        grid = QGridLayout(group)
        self.axis_values = []
        self.address_labels = []
        for column, axis in enumerate("XYZR"):
            title = QLabel(f"{axis} 轴")
            title.setAlignment(Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(title, 0, column)
            value = AxisValueLabel(axis)
            grid.addWidget(value, 1, column)
            grid.setColumnStretch(column, 1)
            self.axis_values.append(value)
            address = QLabel()
            address.setObjectName("mutedLabel")
            address.setAlignment(Qt.AlignmentFlag.AlignCenter)
            address.setWordWrap(True)
            grid.addWidget(address, 2, column)
            self.address_labels.append(address)
        layout.addWidget(group)
        self.connection = QLabel()
        self.connection.setObjectName("mutedLabel")
        self.connection.setWordWrap(True)
        layout.addWidget(self.connection)
        self.status = QLabel()
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        self.last_read = QLabel()
        self.last_read.setObjectName("mutedLabel")
        layout.addWidget(self.status)
        layout.addWidget(self.last_read)
        self.btn_settings = QPushButton("连接与地址设置…")
        self.btn_settings.clicked.connect(self._edit_settings)
        layout.addWidget(self.btn_settings, alignment=Qt.AlignmentFlag.AlignRight)
        scroll.setWidget(content)
        self.resize(min(760, self.screen().availableGeometry().width()), 300)
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._refresh)
        self._show_source()

    def _show_source(self):
        settings = self.monitor.settings
        self.connection.setText(f"S7　{settings.host}:{settings.port}　机架 {settings.rack}　"
                                f"槽 {settings.slot}　每 {settings.interval_ms} ms 读取")
        for label, address in zip(self.address_labels, settings.axes):
            label.setText(f"DB{address.db} · 字节 {address.offset} · {address.data_type}")

    def _edit_settings(self):
        editor = AxisSettingsDialog(self.monitor.settings, self)
        if editor.exec() == QDialog.DialogCode.Accepted:
            self.monitor.configure(editor.settings)
            self._show_source()
            if self.settings_error:
                self.settings_error = ""
                self.monitor.start()
                self.timer.start()
            self._refresh()
        editor.deleteLater()

    def _refresh(self):
        sample = self.monitor.snapshot()
        for index, (label, address) in enumerate(zip(self.axis_values, self.monitor.settings.axes)):
            if sample.values is None:
                label.setText("—")
            else:
                value = sample.values[index]
                if address.data_type == "DINT":
                    label.setText(str(value))
                else:
                    number = np.float32(value) if address.data_type == "REAL" else value
                    label.setText(np.format_float_positional(number, unique=True, trim="0"))
        self.status.setText(sample.status)
        stamp = sample.sampled_at
        when = stamp.isoformat(sep=" ", timespec="milliseconds") if stamp is not None else "—"
        self.last_read.setText(f"最近成功读取　{when}")

    def showEvent(self, event):
        super().showEvent(event)
        if self.settings_error:
            self.status.setText(f"读取设置失败　{self.settings_error}\n请打开连接与地址设置并保存。")
            self.last_read.setText("最近成功读取　—")
            return
        self.monitor.start()
        self._refresh()
        self.timer.start()

    def hideEvent(self, event):
        self.shutdown()
        super().hideEvent(event)

    def shutdown(self):
        self.timer.stop()
        return self.monitor.stop()
