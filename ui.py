# -*- coding: utf-8 -*-
"""现场工控机界面：左侧流程 / 中间多 tab（数字孪生+数据）/ 右侧 DB200 / 底部日志。

中间 tab 沿用老现场程序的 6 页结构；收到 PCD 或相机图像时自动跳到对应页。
"""
from __future__ import annotations

import json
import time
from pathlib import Path

from PySide6.QtCore import QPointF, Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPixmap
from PySide6.QtQuickWidgets import QQuickWidget
from PySide6.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
    QListWidget, QListWidgetItem, QMainWindow, QMessageBox, QPlainTextEdit, QPushButton,
    QRadioButton, QSpinBox, QSplitter, QStackedWidget, QTabBar, QTableWidget,
    QTableWidgetItem, QTableWidgetSelectionRange, QToolButton, QVBoxLayout, QWidget,
)

from twin.theme import twin_clear_color
from twin.twin_bridge import TwinBridge
from config import (AUTO_SWITCH_TAB, DEFAULT_CORNER_COUNT,
                    DEFAULT_PALLET_COUNT, DEFAULT_VEHICLE_COUNT, MODE_LABEL,
                    RUNTIME_MODE)
from db200 import create_gateway
from flow import STEPS, FlowEngine
from radar_monitor import RadarMonitor
try:
    from radar_workspace import RadarWorkspace
except Exception as _radar_view_import_exc:  # 缺 vtk 时退化为原有二维预览
    RadarWorkspace = None
from storage import Database
from twin_state import build_state
from utils.pcd_preview import render_cloudcompare_view

QML_FILE = Path(__file__).resolve().parent / "twin" / "qml" / "TwinScene.qml"
CENTER_TABS = ("数字孪生", "实时雷达", "本流程相机", "板面数据", "角点作业", "托盘循环", "下传记录")
# 左侧步骤 → 中间 tab（CENTER_TABS 的下标），点步骤时直接跳过去看结果
STEP_TAB_INDEX = {
    "S1": 3,   # 板面数据
    "S2": 1,   # 实时雷达
    "S3": 3,   # 板面数据
    "S4": 2,   # 本流程相机
    "S5": 4,   # 角点作业
    "S6": 2,   # 本流程相机
    "S7": 5,   # 托盘循环
    "S8": 5,   # 托盘循环
    "S9": 2,   # 本流程相机
    "S10": 5,  # 托盘循环
}


class CenterStage(QWidget):
    resized = Signal()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.resized.emit()


class PointCloudView(QLabel):
    """点云预览：左键拖拽旋转、右键/中键拖拽平移、滚轮缩放、双击复位。"""

    rotateRequested = Signal(float, float, bool)  # delta_az, delta_el, final
    resetRequested = Signal()

    def __init__(self, text: str = ""):
        super().__init__(text)
        self._source = QPixmap()
        self._base = QPixmap()
        self._base_key = None
        self._zoom = 1.0
        self._offset = QPointF(0, 0)
        self._drag = None
        self._last_rotate_emit = 0.0
        self.setMouseTracking(True)
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    # QLabel 接口保持兼容，内部自己绘制变换后的图像
    def setText(self, text: str) -> None:
        self._source = QPixmap()
        self._base = QPixmap()
        super().setText(text)
        self.update()

    def setPixmap(self, pixmap: QPixmap) -> None:
        if pixmap is None or pixmap.isNull():
            self.setText("尚无点云数据")
            return
        self._source = pixmap
        self._base = QPixmap()
        self._base_key = None
        super().setPixmap(QPixmap())
        self.update()

    def reset_transform(self) -> None:
        self._zoom = 1.0
        self._offset = QPointF(0, 0)
        self.update()

    def _base_pixmap(self) -> QPixmap:
        if self._source.isNull():
            return QPixmap()
        key = (self.width(), self.height())
        if self._base_key != key or self._base.isNull():
            self._base = self._source.scaled(
                self.width(), self.height(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            self._base_key = key
        return self._base

    def paintEvent(self, event) -> None:
        if self._source.isNull():
            super().paintEvent(event)
            return
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        painter.fillRect(self.rect(), QColor("#1c2026"))
        base = self._base_pixmap()
        if base.isNull():
            return
        w = max(1, int(base.width() * self._zoom))
        h = max(1, int(base.height() * self._zoom))
        draw = base.scaled(w, h, Qt.AspectRatioMode.IgnoreAspectRatio,
                           Qt.TransformationMode.SmoothTransformation)
        cx = self.width() / 2.0 + self._offset.x()
        cy = self.height() / 2.0 + self._offset.y()
        painter.drawPixmap(int(cx - draw.width() / 2), int(cy - draw.height() / 2), draw)

    def mousePressEvent(self, event) -> None:
        if self._source.isNull():
            return
        self._drag = {"pos": event.position(), "button": event.button()}
        self.setCursor(Qt.CursorShape.ClosedHandCursor)
        event.accept()

    def mouseMoveEvent(self, event) -> None:
        if not self._drag:
            return
        pos = event.position()
        last = self._drag["pos"]
        dx, dy = pos.x() - last.x(), pos.y() - last.y()
        if self._drag["button"] == Qt.MouseButton.LeftButton:
            now = time.monotonic()
            if now - self._last_rotate_emit >= 0.10:
                self._last_rotate_emit = now
                self.rotateRequested.emit(dx * 0.35, -dy * 0.35, False)
                self._drag["pos"] = pos
        else:
            self._offset = QPointF(self._offset.x() + dx, self._offset.y() + dy)
            self._drag["pos"] = pos
            self.update()
        event.accept()

    def mouseReleaseEvent(self, event) -> None:
        if self._drag and self._drag["button"] == Qt.MouseButton.LeftButton:
            pos = event.position()
            last = self._drag["pos"]
            dx, dy = pos.x() - last.x(), pos.y() - last.y()
            self.rotateRequested.emit(dx * 0.35, -dy * 0.35, True)
        self._drag = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        event.accept()

    def wheelEvent(self, event) -> None:
        if self._source.isNull():
            return
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 1.15 if delta > 0 else 1.0 / 1.15
        zoom = min(8.0, max(0.25, self._zoom * factor))
        if zoom == self._zoom:
            return
        pos = event.position()
        cx, cy = self.width() / 2.0, self.height() / 2.0
        rel_x = pos.x() - cx - self._offset.x()
        rel_y = pos.y() - cy - self._offset.y()
        ratio = zoom / self._zoom
        self._offset = QPointF(pos.x() - cx - rel_x * ratio,
                               pos.y() - cy - rel_y * ratio)
        self._zoom = zoom
        self.update()
        event.accept()

    def mouseDoubleClickEvent(self, event) -> None:
        self.reset_transform()
        self.resetRequested.emit()
        event.accept()


STATUS_COLOR = {
    "等待": QColor("#f2f4f7"),
    "进行中": QColor("#dbeafe"),
    "完成": QColor("#e3f4e7"),
    "异常": QColor("#fde8e8"),
}


def _cell(text, align=Qt.AlignmentFlag.AlignLeft) -> QTableWidgetItem:
    item = QTableWidgetItem("" if text is None else str(text))
    item.setTextAlignment(align | Qt.AlignmentFlag.AlignVCenter)
    return item


def _fmt(value) -> str:
    if value is None:
        return ""
    if isinstance(value, (dict, list)):
        return json.dumps(value, ensure_ascii=False)
    return str(value)


def _format_points(points, per_row: int = 2) -> str:
    """把 XYZ 列表排成带 P 编号、X/Y/Z 列名的多行文本，避免一长串 JSON 挤在单元格里。"""
    if not points:
        return "—"
    # 表头与数据行对齐："P1 " 占 3 字符，后接 3 个各 6 宽的 X/Y/Z。
    header = "    ".join("   " + " ".join(f"{axis:>6}" for axis in "XYZ") for _ in range(per_row))
    lines = [header]
    for start in range(0, len(points), per_row):
        parts = []
        for index in range(start, min(start + per_row, len(points))):
            point = points[index]
            try:
                xyz = " ".join(f"{int(round(float(v))):>6}" for v in point[:3])
            except (TypeError, ValueError):
                xyz = str(point)
            parts.append(f"P{index + 1} {xyz}")
        lines.append("    ".join(parts))
    return "\n".join(lines)


def _point_cell(text: str) -> QTableWidgetItem:
    item = _cell(text, Qt.AlignmentFlag.AlignTop)
    font = QFont("Consolas")
    font.setPointSize(9)
    item.setFont(font)
    return item


class MainWindow(QMainWindow):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("现场装车作业系统")
        self.resize(1480, 900)
        self.db = Database()
        self.db200 = create_gateway()
        self.engine = FlowEngine(self.db, self.db200, self)
        self.bridge = TwinBridge(self)
        self.monitor = RadarMonitor(self.db, self)
        self.latest_pcd = ""
        self.latest_camera = ""
        self._selected_step: str | None = None
        self.view_az = 35.0
        self.view_el = 25.0
        self._build_ui()
        self._connect()
        self.monitor.start()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(300)
        self.refresh()
        self._log(f"系统就绪。当前：{MODE_LABEL}；本机演练可切手动 ACK 演练握手，流程与现场一致。")

    # ------------------------------------------------------------------ 构建界面
    def _build_ui(self) -> None:
        central = QWidget(self)
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)

        # 顶部控制栏
        bar = QGroupBox("运行控制")
        bar_layout = QHBoxLayout(bar)
        bar_layout.setSpacing(10)
        bar_layout.addWidget(QLabel("车型"))
        self.cb_vehicle = QComboBox()
        self.cb_vehicle.addItems(["平板车", "高低板车"])
        bar_layout.addWidget(self.cb_vehicle)
        bar_layout.addWidget(QLabel("角点数"))
        self.cb_corner = QComboBox()
        self.cb_corner.addItems(["4", "8"])
        self.cb_corner.setCurrentText(str(DEFAULT_CORNER_COUNT))
        bar_layout.addWidget(self.cb_corner)
        bar_layout.addWidget(QLabel("每车托盘数"))
        self.sp_pallet = QSpinBox()
        self.sp_pallet.setRange(1, 20)
        self.sp_pallet.setValue(DEFAULT_PALLET_COUNT)
        bar_layout.addWidget(self.sp_pallet)
        bar_layout.addWidget(QLabel("车辆数"))
        self.sp_vehicle = QSpinBox()
        self.sp_vehicle.setRange(1, 20)
        self.sp_vehicle.setValue(DEFAULT_VEHICLE_COUNT)
        bar_layout.addWidget(self.sp_vehicle)
        self.btn_start = QPushButton("开始装车")
        self.btn_pause = QPushButton("暂停")
        self.btn_stop = QPushButton("停止")
        self.btn_reset = QPushButton("清空数据")
        for b in (self.btn_start, self.btn_pause, self.btn_stop, self.btn_reset):
            b.setMinimumHeight(30)
            bar_layout.addWidget(b)
        self.cb_autotab = QCheckBox("数据到达自动跳页")
        self.cb_autotab.setChecked(AUTO_SWITCH_TAB)
        self.cb_autotab.setToolTip("收到雷达 PCD / 相机图像时自动跳到对应 tab")
        bar_layout.addWidget(self.cb_autotab)
        self.lb_status = QLabel("状态：未开始")
        self.lb_status.setStyleSheet("color:#1565c0;font-weight:600;")
        bar_layout.addWidget(self.lb_status)
        bar_layout.addStretch(1)
        root.addWidget(bar)

        # 主体三栏
        splitter = QSplitter(Qt.Orientation.Horizontal)
        root.addWidget(splitter, 1)

        # 左：流程步骤
        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        title = QLabel("现场装车作业流程（①~⑩）")
        title.setStyleSheet("font-weight:600;padding:4px;")
        left_layout.addWidget(title)
        self.step_list = QTableWidget(len(STEPS), 2)
        self.step_list.setHorizontalHeaderLabels(["步骤", "状态 / 说明"])
        self.step_list.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.step_list.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        self.step_list.verticalHeader().setVisible(False)
        self.step_list.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.step_list.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        for i, (_, name) in enumerate(STEPS):
            self.step_list.setItem(i, 0, _cell(name))
            self.step_list.setItem(i, 1, _cell("等待"))
            self.step_list.setRowHeight(i, 42)
        left_layout.addWidget(self.step_list)
        self.lb_progress = QLabel("车次 - / -　托盘 -　角点 -")
        self.lb_progress.setWordWrap(True)
        left_layout.addWidget(self.lb_progress)
        splitter.addWidget(left)

        # 中：老项目的多 tab 结构（孪生常驻底层，其它页用不透明遮罩盖住）
        center_wrap = QWidget()
        center_wrap_l = QVBoxLayout(center_wrap)
        center_wrap_l.setContentsMargins(0, 0, 0, 0)
        center_wrap_l.setSpacing(0)
        self.center_tab_bar = QTabBar()
        self.center_tab_bar.setExpanding(False)
        self.center_tab_bar.setDocumentMode(True)
        for name in CENTER_TABS:
            self.center_tab_bar.addTab(name)
        center_wrap_l.addWidget(self.center_tab_bar, 0)
        self.center_stage = CenterStage()
        self.center_stage.setMinimumHeight(320)
        center_wrap_l.addWidget(self.center_stage, 1)

        self.quick = QQuickWidget(self.center_stage)
        self.quick.setResizeMode(QQuickWidget.ResizeMode.SizeRootObjectToView)
        self.quick.setClearColor(twin_clear_color())
        self.quick.rootContext().setContextProperty("twinBridge", self.bridge)
        self.quick.statusChanged.connect(self._on_qml_status)
        self.quick.setSource(QUrl.fromLocalFile(str(QML_FILE)))

        # 各遮罩页
        self.center_overlay = QStackedWidget(self.center_stage)

        # 1 实时雷达：点云俯视图 + 需求清单字段
        radar_page = QWidget()
        radar_l = QVBoxLayout(radar_page)
        radar_l.setContentsMargins(4, 4, 4, 4)
        head = QHBoxLayout()
        head.addWidget(QLabel("最新点云 3D 视图（左键旋转 / 右键平移 / 滚轮缩放 / 双击复位）"))
        head.addStretch(1)
        for text, tip, az, el in (("↺", "向左旋转", -15, 0), ("↻", "向右旋转", 15, 0),
                                  ("↑", "抬高视角", 0, 10), ("↓", "降低视角", 0, -10)):
            button = QPushButton(text)
            button.setToolTip(tip)
            button.setFixedWidth(30)
            button.clicked.connect(lambda _=False, a=az, e=el: self._rotate_view(a, e))
            head.addWidget(button)
        self.btn_reset_view = QPushButton("复位")
        self.btn_reset_view.setToolTip("恢复默认视角与缩放")
        head.addWidget(self.btn_reset_view)
        self.btn_refresh_pcd = QPushButton("刷新")
        head.addWidget(self.btn_refresh_pcd)
        radar_l.addLayout(head)
        if RadarWorkspace is not None:
            self.radar_preview = RadarWorkspace()
            self.radar_preview.set_auto_mode(True)
            self.radar_preview.status_changed.connect(lambda text: self._log(text))
        else:
            self.radar_preview = PointCloudView("缺少 vtk，无法加载三维点云视图\n请安装 vtk>=9.3 后重启")
            self.radar_preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self.radar_preview.setMinimumHeight(230)
            self.radar_preview.setStyleSheet("background:#1c2026;color:#9fb0c0;border:1px solid #d6dce5;")
        # 垂直分割：点云占大头，下方数据表只露几行，其余靠滚动条下拉查看。
        radar_split = QSplitter(Qt.Orientation.Vertical)
        radar_split.addWidget(self.radar_preview)
        self.tb_radar = self._make_table(["字段", "值"])
        radar_split.addWidget(self.tb_radar)
        radar_split.setStretchFactor(0, 7)
        radar_split.setStretchFactor(1, 3)
        radar_split.setSizes([720, 300])
        radar_split.setChildrenCollapsible(False)
        radar_l.addWidget(radar_split, 1)
        self.center_overlay.addWidget(radar_page)

        # 2 本流程相机：缩略图墙 + 大图
        camera_page = QWidget()
        camera_l = QVBoxLayout(camera_page)
        camera_l.setContentsMargins(4, 4, 4, 4)
        camera_l.addWidget(QLabel("本流程相机（海康角点 / 梅卡插孔 / 放货后照片）"))
        camera_split = QSplitter(Qt.Orientation.Horizontal)
        self.camera_list = QListWidget()
        self.camera_list.setViewMode(QListWidget.ViewMode.IconMode)
        self.camera_list.setIconSize(QPixmap(112, 84).size())
        self.camera_list.setResizeMode(QListWidget.ResizeMode.Adjust)
        self.camera_list.setSpacing(8)
        self.camera_list.itemClicked.connect(self._on_camera_item)
        camera_split.addWidget(self.camera_list)
        self.camera_preview = QLabel("点击左侧缩略图查看大图")
        self.camera_preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.camera_preview.setStyleSheet("background:#f0f2f5;border:1px solid #d6dce5;")
        camera_split.addWidget(self.camera_preview)
        camera_split.setSizes([320, 380])
        camera_l.addWidget(camera_split, 1)
        self.center_overlay.addWidget(camera_page)

        # 3 板面数据
        board_page = QWidget()
        board_l = QVBoxLayout(board_page)
        board_l.setContentsMargins(4, 4, 4, 4)
        board_l.addWidget(QLabel("车板几何与角点坐标"))
        self.tb_board = self._make_table(["车板", "角点 XYZ(mm)【算法结果】", "长(mm)", "宽(mm)", "高(mm)"])
        board_l.addWidget(self.tb_board)
        self.center_overlay.addWidget(board_page)

        # 4 角点作业
        corner_page = QWidget()
        corner_l = QVBoxLayout(corner_page)
        corner_l.setContentsMargins(4, 4, 4, 4)
        corner_l.addWidget(QLabel("海康四角点拍照位 / 解算结果"))
        self.tb_hik = self._make_table([
            "角点", "结果X【算法】", "结果Y【算法】", "结果Z【算法】", "结果R【算法】",
            "拍照位X", "拍照位Y", "拍照位Z", "拍照位R", "拍照时间"])
        corner_l.addWidget(self.tb_hik)
        self.center_overlay.addWidget(corner_page)

        # 5 托盘循环
        pallet_page = QWidget()
        pallet_l = QVBoxLayout(pallet_page)
        pallet_l.setContentsMargins(4, 4, 4, 4)
        pallet_l.addWidget(QLabel("梅卡插孔 / 插取 / 放货 / 偏差"))
        self.tb_mech = self._make_table([
            "托盘", "算法插取坐标【算法】", "货物实际位置【算法】", "偏差(mm)【算法】",
            "拍插孔PLC坐标", "放货后拍照位", "完成", "开始时间"])
        pallet_l.addWidget(self.tb_mech, 2)
        pallet_l.addWidget(QLabel("垂直度检测"))
        self.tb_vert = self._make_table(["托盘", "中心点偏转0(mm)【算法】", "中心点偏转1(mm)【算法】", "检测时间"])
        pallet_l.addWidget(self.tb_vert, 1)
        self.center_overlay.addWidget(pallet_page)

        # 6 下传记录
        transfer_page = QWidget()
        transfer_l = QVBoxLayout(transfer_page)
        transfer_l.setContentsMargins(4, 4, 4, 4)
        transfer_l.addWidget(QLabel("DB200 下传记录（send / ACK / 解析结果）"))
        self.tb_transfer = self._make_table(["时间", "数据组", "步骤", "事件", "详情", "ACK", "解析结果"])
        transfer_l.addWidget(self.tb_transfer)
        self.center_overlay.addWidget(transfer_page)

        self.center_overlay.hide()
        self.center_stage.resized.connect(self._layout_center_stage)
        splitter.addWidget(center_wrap)

        # 右：DB200 交换区
        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        gb = QGroupBox("DB200 交换区（send / rev）")
        gb_layout = QVBoxLayout(gb)
        self.tb_db200 = self._make_table(["数据组", "开始处理", "处理完毕", "当前步骤", "数据摘要", "解析(仅记录)"])
        for col in range(6):
            self.tb_db200.horizontalHeader().setSectionResizeMode(col, QHeaderView.ResizeMode.Stretch)
        self.tb_db200.setRowHeight(0, 46)
        gb_layout.addWidget(self.tb_db200)
        mode_row = QHBoxLayout()
        self.rb_auto = QRadioButton("自动 ACK")
        self.rb_manual = QRadioButton("手动 ACK")
        self.rb_auto.setChecked(True)
        mode_row.addWidget(self.rb_auto)
        mode_row.addWidget(self.rb_manual)
        gb_layout.addLayout(mode_row)
        self.btn_ack = QPushButton("模拟接收数据（手动 ACK）")
        gb_layout.addWidget(self.btn_ack)
        right_layout.addWidget(gb, 1)
        splitter.addWidget(right)
        splitter.setSizes([330, 700, 420])

        # 底部日志：箭头按钮折叠，默认收起
        self.log_toggle = QToolButton()
        self.log_toggle.setCheckable(True)
        self.log_toggle.setChecked(False)
        self.log_toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.log_toggle.setText("运行日志")
        self.log_toggle.setArrowType(Qt.ArrowType.RightArrow)
        self.log_toggle.setStyleSheet(
            "QToolButton { border:none; background:transparent; padding:2px 4px; "
            "font-weight:600; color:#1f2329; }")
        root.addWidget(self.log_toggle)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(140)
        self.log.setStyleSheet("font-family:Consolas;font-size:11px;")
        self.log.setVisible(False)
        root.addWidget(self.log)

        self.setStyleSheet("""
            QWidget { background:#f4f6f9; color:#1f2329; font-family:'Microsoft YaHei UI'; font-size:12px; }
            QGroupBox { background:#ffffff; border:1px solid #d6dce5; border-radius:6px; margin-top:8px; }
            QGroupBox::title { subcontrol-origin:margin; left:10px; padding:0 4px; font-weight:600; }
            QTableWidget { background:#ffffff; alternate-background-color:#f8fafc; gridline-color:#e3e8ef; border:1px solid #d6dce5; }
            QHeaderView::section { background:#eaf0f7; border:1px solid #d6dce5; padding:4px; font-weight:600; }
            QTabWidget::pane { background:#ffffff; border:1px solid #d6dce5; }
            QTabBar::tab { background:#e8edf4; padding:6px 12px; border:1px solid #d6dce5; }
            QTabBar::tab:selected { background:#ffffff; font-weight:600; }
            QPushButton { background:#ffffff; border:1px solid #b8c6d8; border-radius:4px; padding:4px 10px; }
            QPushButton:hover { background:#eef4ff; }
            QPushButton:disabled { color:#9aa4b2; background:#f1f3f6; }
            QComboBox, QSpinBox { background:#ffffff; border:1px solid #b8c6d8; border-radius:4px; padding:3px; }
            QPlainTextEdit { background:#ffffff; border:1px solid #d6dce5; }
        """)

    def _make_table(self, headers: list[str]) -> QTableWidget:
        table = QTableWidget(0, len(headers))
        table.setHorizontalHeaderLabels(headers)
        table.verticalHeader().setVisible(False)
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        table.setAlternatingRowColors(True)
        table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        table.horizontalHeader().setStretchLastSection(True)
        return table

    # ------------------------------------------------------------------ 信号
    def _connect(self) -> None:
        self.engine.stepChanged.connect(self._on_step)
        self.engine.resultReady.connect(self._on_result_ready)
        self.engine.logMessage.connect(self._log)
        self.engine.finished.connect(self._on_finished)
        self.step_list.cellClicked.connect(self._on_step_clicked)
        self.btn_start.clicked.connect(self._start)
        self.btn_pause.clicked.connect(self._pause)
        self.btn_stop.clicked.connect(self._stop)
        self.btn_reset.clicked.connect(self._reset)
        self.btn_ack.clicked.connect(self._manual_ack)
        self.rb_auto.toggled.connect(self._mode_changed)
        self.cb_autotab.toggled.connect(self.monitor.set_auto_switch)
        self.btn_refresh_pcd.clicked.connect(lambda: self._refresh_radar_preview(force=True))
        self.btn_reset_view.clicked.connect(self._reset_radar_view)
        if hasattr(self.radar_preview, 'rotateRequested'):
            self.radar_preview.rotateRequested.connect(self._on_preview_rotate)
            self.radar_preview.resetRequested.connect(self._reset_radar_view)
        self.center_tab_bar.currentChanged.connect(self._on_center_tab)
        self.monitor.radarPcdReady.connect(self._on_radar_ready)
        self.monitor.cameraImageReady.connect(self._on_camera_ready)
        self.monitor.monitorLog.connect(self._log)
        self.log_toggle.toggled.connect(self._on_log_toggled)
        self._mode_changed()
        self._layout_center_stage()

    def closeEvent(self, event):
        self.monitor.stop()
        view = getattr(getattr(self, 'radar_preview', None), 'view', None)
        if view is not None:
            view.shutdown()
        super().closeEvent(event)

    def _layout_center_stage(self) -> None:
        rect = self.center_stage.rect()
        self.quick.setGeometry(rect)
        self.center_overlay.setGeometry(rect)

    def _on_center_tab(self, index: int) -> None:
        if index <= 0:
            self.center_overlay.hide()
        else:
            self.center_overlay.show()
            self.center_overlay.raise_()
            self.center_overlay.setCurrentIndex(index - 1)
            if index == 1:
                self._refresh_radar_preview()
            elif index == 2:
                self._refresh_camera_gallery()

    def _jump_to_tab(self, index: int, reason: str) -> None:
        if not self.monitor.auto_switch:
            return
        if self.center_tab_bar.currentIndex() == index:
            self._on_center_tab(index)
            return
        self.center_tab_bar.setCurrentIndex(index)
        self._log(f"[自动跳页] {reason} → {CENTER_TABS[index]}")

    def _on_radar_ready(self, path: str, result: dict) -> None:
        self.latest_pcd = path
        self.refresh()
        self._refresh_radar_preview(force=True)
        if result and hasattr(self.radar_preview, 'set_result'):
            self.radar_preview.set_result(result)  # 有分割结果时显示带标签的三维点云
        msg = result.get("error") if result.get("error") else result.get("message", "")
        self._jump_to_tab(1, f"收到点云 {Path(path).name}" + (f"（{msg}）" if msg else ""))

    def _on_camera_ready(self, path: str, kind: str) -> None:
        self.latest_camera = path
        self._refresh_camera_gallery()
        label = "海康" if kind == "hik" else "梅卡"
        self._jump_to_tab(2, f"收到{label}图像 {Path(path).name}")

    def _on_qml_status(self, status) -> None:
        if status == QQuickWidget.Status.Error:
            msg = "；".join(e.toString() for e in self.quick.errors()) or "未知 QML 错误"
            self._log(f"[数字孪生] 场景加载失败：{msg}")

    def _on_log_toggled(self, expanded: bool) -> None:
        self.log.setVisible(expanded)
        self.log_toggle.setArrowType(
            Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)

    def _log(self, text: str) -> None:
        if hasattr(self, "log"):
            self.log.appendPlainText(text)
        else:
            print(text)

    def _on_step(self, key: str, status: str, detail: str) -> None:
        for i, (k, _) in enumerate(STEPS):
            if k == key:
                self.step_list.item(i, 1).setText(f"{status}｜{detail}" if detail else status)
                color = STATUS_COLOR.get(status, QColor("#ffffff"))
                self.step_list.item(i, 0).setBackground(color)
                self.step_list.item(i, 1).setBackground(color)
                self.step_list.scrollToItem(self.step_list.item(i, 0))
                break

    def _on_result_ready(self, key: str) -> None:
        """某一步结果刚落库，立刻刷新对应表，不等 300ms 轮询。"""
        self.refresh()
        if key == "S2":
            self._refresh_radar_preview(force=True)
        elif key in ("S4", "S6", "S9"):
            self._refresh_camera_gallery()
        if self._selected_step == key:
            self._apply_step_selection()

    def _on_step_clicked(self, row: int, _col: int) -> None:
        """点左侧任一步骤，中间跳到对应页并高亮该步的历史数据。"""
        if row < 0 or row >= len(STEPS):
            return
        key, name = STEPS[row]
        self._selected_step = key
        tab = STEP_TAB_INDEX.get(key)
        if tab is not None:
            self.center_tab_bar.setCurrentIndex(tab)
            self._on_center_tab(tab)
        self.refresh()
        if key in ("S4", "S6", "S9"):
            self._refresh_camera_gallery()
        self._apply_step_selection()
        self._log(f"[步骤回看] {name}")

    @staticmethod
    def _select_table_rows(table: QTableWidget, rows: list[int]) -> None:
        table.clearSelection()
        if table.columnCount() <= 0:
            return
        for r in rows:
            if 0 <= r < table.rowCount():
                table.setRangeSelected(
                    QTableWidgetSelectionRange(r, 0, r, table.columnCount() - 1), True)
                item = table.item(r, 0)
                if item is not None:
                    table.scrollToItem(item)

    def _apply_step_selection(self) -> None:
        """按当前选中的步骤高亮相关历史结果。"""
        key = self._selected_step
        if not key:
            return
        camera_keyword = {
            "S4": "海康角点", "S5": "海康角点",
            "S6": "梅卡插孔", "S7": "梅卡插孔", "S8": "梅卡插孔",
            "S9": "放货后",
        }.get(key)
        if camera_keyword:
            self.camera_list.clearSelection()
            for i in range(self.camera_list.count()):
                item = self.camera_list.item(i)
                if camera_keyword in item.text():
                    item.setSelected(True)
                    self.camera_list.scrollToItem(item)
        if key in ("S2", "S3"):
            radar_rows = []
            for r in range(self.tb_radar.rowCount()):
                item = self.tb_radar.item(r, 0)
                if item and ("角点" in item.text() or "引导" in item.text()):
                    radar_rows.append(r)
            self._select_table_rows(self.tb_radar, radar_rows)
            self._select_table_rows(self.tb_board, list(range(self.tb_board.rowCount())))
        elif key == "S5":
            n = min(self.tb_hik.rowCount(), int(self.cb_corner.currentText()))
            self._select_table_rows(self.tb_hik, list(range(self.tb_hik.rowCount() - n, self.tb_hik.rowCount())))
        elif key in ("S7", "S8", "S9", "S10"):
            n = min(self.tb_mech.rowCount(), int(self.sp_pallet.value()))
            self._select_table_rows(self.tb_mech, list(range(self.tb_mech.rowCount() - n, self.tb_mech.rowCount())))
            if key == "S10":
                self._select_table_rows(self.tb_vert, [self.tb_vert.rowCount() - 1])

    def _on_finished(self) -> None:
        self.lb_status.setText("状态：流程结束")
        self.refresh()

    def _mode_changed(self) -> None:
        auto = self.rb_auto.isChecked()
        self.btn_ack.setEnabled(not auto)
        self.db200.set_mode(auto_ack=auto)
        self.refresh()

    def _start(self) -> None:
        ok = self.engine.start(
            vehicle_type=self.cb_vehicle.currentText(),
            corner_count=int(self.cb_corner.currentText()),
            pallet_count=self.sp_pallet.value(),
            vehicle_count=self.sp_vehicle.value(),
        )
        if ok:
            self.lb_status.setText("状态：运行中")
            self._log(f"启动：{self.cb_vehicle.currentText()} / {self.cb_corner.currentText()}角点 / "
                      f"每车{self.sp_pallet.value()}托盘 / 共{self.sp_vehicle.value()}辆车")

    def _pause(self) -> None:
        if self.engine.running:
            self.engine.toggle_pause()
            self.lb_status.setText("状态：已暂停" if self.engine.pause_event.is_set() else "状态：运行中")

    def _stop(self) -> None:
        self.engine.stop()
        self.lb_status.setText("状态：停止中")

    def _reset(self) -> None:
        if self.engine.running:
            QMessageBox.information(self, "提示", "请先停止流程再清空数据")
            return
        if QMessageBox.question(self, "确认", "清空本机演练数据（仅车牌以“模拟-”开头的车次）和日志？") != QMessageBox.StandardButton.Yes:
            return
        self.db.reset_all()
        self.log.clear()
        for i, (_, name) in enumerate(STEPS):
            self.step_list.item(i, 1).setText("等待")
            self.step_list.item(i, 0).setBackground(STATUS_COLOR["等待"])
            self.step_list.item(i, 1).setBackground(STATUS_COLOR["等待"])
        self._log("数据已清空")

    def _manual_ack(self) -> None:
        group = self.db200.acknowledge_pending()
        if group:
            self._log(f"手动触发接收数据：{group}")
        else:
            self._log("当前没有待确认的数据组")
        self.refresh()

    # ------------------------------------------------------------------ 预览
    def _pixmap_from_path(self, path: str) -> QPixmap:
        try:
            import cv2
            import numpy as np
            from PySide6.QtGui import QImage
            if not path or Path(path).stat().st_size < 16:
                return QPixmap()
            # imdecode + fromfile 支持中文路径，且不会对坏文件刷屏告警。
            bgr = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                return QPixmap()
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            h, w, _ = rgb.shape
            return QPixmap.fromImage(QImage(rgb.data, w, h, 3 * w, QImage.Format.Format_RGB888).copy())
        except Exception:
            return QPixmap(path)

    def _rotate_view(self, delta_az: float, delta_el: float, quick: bool = False) -> None:
        radar_view = getattr(self.radar_preview, 'view', None)
        if radar_view is not None:
            name = ('左视' if delta_az < 0 else '右视' if delta_az > 0 else
                    '顶视' if delta_el > 0 else '前视' if delta_el < 0 else '立体')
            radar_view.set_view(name)
            return
        self.view_az = (self.view_az + delta_az) % 360
        self.view_el = min(80.0, max(-10.0, self.view_el + delta_el))
        self._refresh_radar_preview(force=True, quick=quick)

    def _on_preview_rotate(self, delta_az: float, delta_el: float, final: bool) -> None:
        if delta_az or delta_el:
            self._rotate_view(delta_az, delta_el, quick=not final)
        elif final:
            self._refresh_radar_preview(force=True)

    def _reset_radar_view(self) -> None:
        self.view_az = 35.0
        self.view_el = 25.0
        radar_view = getattr(self.radar_preview, 'view', None)
        if radar_view is not None:
            radar_view.set_view('立体')
            return
        self.radar_preview.reset_transform()
        self._refresh_radar_preview(force=True)

    def _refresh_radar_preview(self, force: bool = False, quick: bool = False) -> None:
        path = self.latest_pcd
        if not path and RUNTIME_MODE == "field":
            # 现场模式：数据库里是真实算法写入的点云路径，可作兜底。
            radars = self.db.fetch("radar_measure", order="measure_id DESC", limit=1)
            path = (radars[0].get("point_cloud_path") if radars else "") or ""
        if not path and RUNTIME_MODE == "simulation":
            # 演练模式：DB 里的 point_cloud_path 是流程生成的假 PCD，
            # 绝不能拿它覆盖启动时示例点云算出的真结果。
            from config import REAL_PCD_SOURCE
            path = str(REAL_PCD_SOURCE) if REAL_PCD_SOURCE.is_file() else ""
        if not path or not Path(path).is_file():
            if hasattr(self.radar_preview, 'setText'):
                self.radar_preview.setText("尚无点云数据")
            else:
                self.radar_preview.set_input_path('')
            return
        if hasattr(self.radar_preview, 'set_input_path'):
            self.radar_preview.set_input_path(path, force=force)
            return
        bgr, meta = render_cloudcompare_view(
            path,
            size=360 if quick else max(360, self.radar_preview.width() or 500),
            max_points=20_000 if quick else 80_000,
            azimuth_deg=self.view_az,
            elevation_deg=self.view_el,
        )
        if bgr is None:
            self.radar_preview.setText(f"点云预览失败：{meta.get('error', '未知错误')}")
            return
        try:
            import cv2
            from PySide6.QtGui import QImage
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            h, w, _ = rgb.shape
            pix = QPixmap.fromImage(QImage(rgb.data, w, h, 3 * w, QImage.Format.Format_RGB888).copy())
            self.radar_preview.setPixmap(pix.scaled(self.radar_preview.size(),
                                                   Qt.AspectRatioMode.KeepAspectRatio,
                                                   Qt.TransformationMode.SmoothTransformation))
        except Exception as exc:
            self.radar_preview.setText(f"点云预览异常：{exc}")

    def _refresh_camera_gallery(self) -> None:
        self.camera_list.clear()
        items: list[tuple[str, str]] = []
        for row in self.db.fetch("hik_photo", order="photo_id"):
            if row.get("photo_path"):
                items.append((row["photo_path"], f"海康角点{row['corner_no']}"))
        for row in self.db.fetch("pallet_task", order="pallet_id"):
            if row.get("pick_photo_path"):
                items.append((row["pick_photo_path"], f"梅卡插孔T{row['round_no']}"))
            if row.get("place_photo_path"):
                items.append((row["place_photo_path"], f"放货后T{row['round_no']}"))
        items = [(p, l) for p, l in items if Path(p).is_file() and Path(p).stat().st_size >= 16]
        for path, label in items:
            pix = self._pixmap_from_path(path)
            item = QListWidgetItem(pix, label)
            item.setData(Qt.ItemDataRole.UserRole, path)
            item.setToolTip(path)
            self.camera_list.addItem(item)
        # 大图：优先最新到达的图像；历史演练文件被清理时回退到第一张有效图。
        preview_path = self.latest_camera if self.latest_camera and Path(self.latest_camera).is_file() else ""
        if not preview_path:
            preview_path = next((p for p, _ in reversed(items) if Path(p).is_file()), "")
        if preview_path:
            self.camera_preview.setPixmap(self._pixmap_from_path(preview_path).scaled(
                480, 340, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))

    def _on_camera_item(self, item: QListWidgetItem) -> None:
        path = item.data(Qt.ItemDataRole.UserRole)
        if path:
            self.camera_preview.setPixmap(self._pixmap_from_path(path).scaled(
                480, 340, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))

    # ------------------------------------------------------------------ 表格刷新
    def _fill_table(self, table: QTableWidget, rows: list[list]) -> None:
        table.setRowCount(len(rows))
        for r, row in enumerate(rows):
            for c, value in enumerate(row):
                table.setItem(r, c, _cell(value, Qt.AlignmentFlag.AlignLeft))
        table.resizeRowsToContents()

    def refresh(self) -> None:
        # 把新流程的数据推给原项目的数字孪生场景
        self.bridge.update_state(build_state(self.db, self.engine))
        if self.engine.running:
            self.lb_status.setText("状态：已暂停" if self.engine.pause_event.is_set() else "状态：运行中")
        self.btn_start.setEnabled(not self.engine.running)
        self.btn_pause.setEnabled(self.engine.running)
        self.btn_stop.setEnabled(self.engine.running)
        self.lb_progress.setText(
            f"车次 {self.engine.current_run_id or '-'}　"
            f"当前托盘 {self.engine.current_pallet or '-'}　"
            f"当前角点 {self.engine.current_corner or '-'}")

        # 雷达（需求清单字段）
        radar = self.db.fetch("radar_measure", order="measure_id DESC", limit=1)
        if radar:
            r = radar[0]
            corners = json.loads(r.get("corners_json") or "[]")
            guide = json.loads(r.get("hik_guide_json") or "[]")
            # 算法结果放最上面，坐标单独排版成点号+换行，避免一长串 JSON。
            pairs = [
                ("雷达角点 XYZ(mm)【算法结果】", ""),
                ("海康引导坐标【算法结果】", ""),
                ("人工补偿 AxE1 / AxE2 / Ay【算法结果】",
                 f"{r.get('comp_axe1')} / {r.get('comp_axe2')} / {r.get('comp_ay')}"),
                ("测量编号 / 车次", f"{r['measure_id']} / {r['run_id']}"),
                ("单板/高低板", "高低板" if r.get("high_low_board_flag") else "平板"),
                ("有无前挡板", r.get("has_front_baffle")),
                ("有无垫木", r.get("has_dunnage")),
                ("底板长 / 宽 / 高(mm)", f"{r.get('length')} / {r.get('width')} / {r.get('height')}"),
                ("偏转角度", r.get("deflection_angle")),
                ("原始点云路径", r.get("point_cloud_path")),
                ("扫描 / 完成时间", f"{r.get('scan_time')} / {r.get('measured_at')}"),
            ]
        else:
            pairs = [("提示", "尚无雷达数据，点击“开始装车”后自动生成")]
        self._fill_table(self.tb_radar, [[k, v] for k, v in pairs])
        if radar:
            self.tb_radar.setItem(0, 1, _point_cell(_format_points(corners)))
            self.tb_radar.setItem(1, 1, _point_cell(_format_points(guide)))
            self.tb_radar.resizeRowsToContents()

        # 板面数据
        boards: list[list] = []
        if radar:
            r = radar[0]
            corners = json.loads(r.get("corners_json") or "[]")
            boards.append(["主车板", _format_points(corners),
                           r.get("length"), r.get("width"), r.get("height")])
            if r.get("high_low_board_flag"):
                boards.append(["高板", "", r.get("front_board_length"), r.get("front_board_width"),
                               r.get("front_board_height")])
                boards.append(["低板", "", r.get("rear_board_length"), r.get("rear_board_width"),
                               r.get("rear_board_height")])
        self._fill_table(self.tb_board, boards)
        if boards:
            self.tb_board.setItem(0, 1, _point_cell(boards[0][1]))
            self.tb_board.resizeRowsToContents()

        # 海康
        self._fill_table(self.tb_hik, [[
            h["corner_no"],
            h["result_x"], h["result_y"], h["result_z"], h["result_r"],
            h["capture_x"], h["capture_y"], h["capture_z"], h["capture_r"],
            h["captured_at"],
        ] for h in self.db.fetch("hik_photo", order="photo_id")])

        # 梅卡
        mech_rows = []
        for p in self.db.fetch("pallet_task", order="pallet_id"):
            actual = json.loads(p.get("actual_pose_json") or "{}").get("货物实际位置", "")
            dev = json.loads(p.get("deviation_json") or "{}")
            mech_rows.append([
                f"Run{p['run_id']}-第{p['round_no']}托",
                [p.get("pick_result_x"), p.get("pick_result_y"), p.get("pick_result_z"), p.get("pick_result_r")],
                actual,
                f"X={dev.get('X','-')} Y={dev.get('Y','-')} Z={dev.get('Z','-')}",
                [p.get("pick_capture_x"), p.get("pick_capture_y"), p.get("pick_capture_z"), p.get("pick_capture_r")],
                [p.get("place_capture_x"), p.get("place_capture_y"), p.get("place_capture_z"), p.get("place_capture_r")],
                "是" if p.get("pick_done") else "否",
                p.get("started_at"),
            ])
        self._fill_table(self.tb_mech, mech_rows)

        # 垂直度
        self._fill_table(self.tb_vert, [[
            f"Run{v['run_id']}-托{v['pallet_id']}",
            v.get("center_deflect_0"), v.get("center_deflect_1"), v.get("captured_at"),
        ] for v in self.db.fetch("verticality_check", order="check_id")])

        # 下传记录
        transfers = self.db.fetch("transfer_log", order="transfer_id DESC", limit=120)
        self._fill_table(self.tb_transfer, [[
            t["sent_at"], t["group_code"], t["step_code"], "发送",
            _fmt(json.loads(t.get("payload_json") or "{}"))[:90],
            "已接收" if t.get("ack_received") else "等待",
            t.get("parse_status"),
        ] for t in transfers])

        # DB200 状态
        rows, history = self.db200.snapshot()
        self._fill_table(self.tb_db200, [[
            r["label"], r["start_flag"], r["done_flag"], r["step"], r["payload"], r["parse_status"]
        ] for r in rows])
        pending = [r for r in rows if r["pending"]]
        self.btn_ack.setEnabled(bool(pending) and not self.rb_auto.isChecked())
        self._apply_step_selection()
