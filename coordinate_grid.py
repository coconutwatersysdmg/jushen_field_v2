"""Compact, fixed eight-slot radar coordinates without wrapped numbers."""
from math import isfinite
from PySide6.QtCore import QRectF, QSize, Qt
from PySide6.QtGui import QColor, QFontMetricsF, QPainter
from PySide6.QtWidgets import QWidget


class CornerCoordinatesGrid(QWidget):
    row_height = 28

    def __init__(self, parent=None, *, slot_count=8, axes=('X','Y','Z')):
        super().__init__(parent)
        self.slot_count = slot_count
        self.axes=tuple(axes)
        self.display_rows = [tuple('---' for _ in self.axes) for _ in range(slot_count)]
        self.setFixedHeight(self.sizeHint().height())
        self.setAccessibleName('雷达角点坐标')
        self.setToolTip('坐标单位：mm')

    def sizeHint(self):
        return QSize(200, self.row_height * (self.slot_count+1))

    def set_slot_count(self, count):
        if count==self.slot_count:return
        self.slot_count=count
        self.display_rows=[tuple('---' for _ in self.axes) for _ in range(count)]
        self.setFixedHeight(self.sizeHint().height());self.updateGeometry();self.update()

    def set_points(self, points, corner_ids=None):
        rows = [tuple('---' for _ in self.axes) for _ in range(self.slot_count)]
        for index, point in enumerate(points or []):
            name = str(corner_ids[index]) if corner_ids and index < len(corner_ids) else f'P{index+1}'
            if name not in {f'P{i}' for i in range(1, self.slot_count+1)}:
                continue
            values = [point.get(axis.lower(), point.get(axis.lower()+'_mm')) for axis in self.axes] if isinstance(point, dict) else point
            try:
                values = list(values[:len(self.axes)])
                values += [None] * (len(self.axes)-len(values))
                rows[int(name[1:])-1] = tuple(f'{float(v):g}' if v is not None and isfinite(float(v)) else '---' for v in values)
            except (ValueError, TypeError, OverflowError):
                continue
        if rows != self.display_rows:
            self.display_rows = rows
            self.setAccessibleDescription('；'.join(f'P{i+1}: '+', '.join(row) for i, row in enumerate(rows)))
            self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        width = self.width()
        row_height = self.height() / (self.slot_count+1)
        point_width = min(28, width * .15)
        value_width = (width-point_width) / len(self.axes)
        font = self.font()
        font.setPixelSize(15)
        # Fit the whole numeric grid together; each XYZ value remains one line.
        longest = max((text for row in self.display_rows for text in row), key=len)
        while font.pixelSize() > 8 and QFontMetricsF(font).horizontalAdvance(longest) > value_width-4:
            font.setPixelSize(font.pixelSize()-1)
        painter.setFont(font)
        for row in range(self.slot_count+1):
            painter.fillRect(QRectF(0,row*row_height,width,row_height),
                QColor('#edf1f5' if row==0 else '#ffffff' if row%2 else '#f7f9fb'))
            values = ('', *self.axes) if row==0 else (f'P{row}', *self.display_rows[row-1])
            for column, text in enumerate(values):
                x = 0 if column==0 else point_width+(column-1)*value_width
                cell_width = point_width if column==0 else value_width
                rect = QRectF(x,row*row_height,cell_width,row_height)
                painter.setPen(QColor('#e0e6ec'))
                painter.drawRect(rect)
                painter.setPen(QColor('#536172' if row==0 or column==0 else '#28323e'))
                painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)
