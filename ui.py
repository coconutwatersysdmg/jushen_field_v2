# -*- coding: utf-8 -*-
"""Native workbench: process and DB200 / visualization / contextual comparison."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
from collections import deque
from datetime import datetime
from math import isfinite
from pathlib import Path
from time import monotonic

from PySide6.QtCore import Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QColor
from PySide6.QtQuickWidgets import QQuickWidget
from PySide6.QtWidgets import (
    QAbstractItemView, QComboBox, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
    QFileDialog, QMainWindow, QMessageBox, QPlainTextEdit, QPushButton,
    QRadioButton, QSpinBox, QSplitter, QStackedWidget, QTabBar, QTableWidget,
    QTableWidgetItem, QTableWidgetSelectionRange, QToolButton, QVBoxLayout, QWidget,
)

from twin.theme import twin_clear_color
from twin.twin_bridge import TwinBridge
from config import (CAMERA_HIK_SHARE, CAMERA_MECH_SHARE, CAMERA_SHARE_PASSWORD, CAMERA_SHARE_USER, RECEIVE_ROOT,
                    DEFAULT_CORNER_COUNT, DEFAULT_PALLET_COUNT, DEFAULT_VEHICLE_COUNT,
                    MODE_LABEL, MONITOR_IMAGE_DIRS)
from db200 import FieldDB200, create_gateway
from flow import STEPS, FlowEngine
from lidar_monitor import LidarMonitor
try:
    from lidar_workspace import LidarWorkspace
except Exception as _radar_view_import_exc:  # 缺 vtk 时退化为原有二维预览
    LidarWorkspace = None
from storage import Database
from lidar.records import build_result_fields
from twin_state import build_state
from ui_style import WORKBENCH_STYLE, interface_font
from coordinate_grid import CornerCoordinatesGrid
from axis_monitor_dialog import AxisMonitorDialog
from services.axis_monitor import AxisMonitor
from services.axis_settings import default_axis_settings, load_axis_settings
from camera_workspace import CameraWorkspace
from services.camera_capture_store import CameraCaptureStore
from services.hik_corner_groups import (FLAT_SHOTS, STEPPED_SHOTS, build_capture_meta,
                                        capture_time, parse_group_receipt)
from services.camera_pose_runtime import image_signature
from services.mech_capture_store import MechCaptureStore
from services import mech_db200_compare
from services import hik_db200_compare
from mech_camera_workspace import PoseCoordinatesGrid,pallet_position

QML_FILE = Path(__file__).resolve().parent / "twin" / "qml" / "TwinScene.qml"
CENTER_TABS = ("数字孪生", "实时雷达", "角点精定位", "托盘插孔识别", "货物动态监测", "下传记录")
# 左侧步骤 → 中间 tab（CENTER_TABS 的下标），点步骤时直接跳过去看结果
STEP_TAB_INDEX = {
    "S1": 0, "S2": 1, "S3": 1, "S4": 2, "S5": 2,
    "S6": 3, "S7": 3, "S8": 3, "S9": 4, "S10": 4,
}
STEP_DISPLAY_NAMES = (
    '① 开始装车 / 选择车型', '② 雷达扫描车板', '③ 粗角点 / 现场引导',
    '④ 海康相机拍照', '⑤ 海康实拍角点解算', '⑥ 梅卡插孔拍照',
    '⑦ 插孔坐标解算', '⑧ 插取与 PLC 放货', '⑨ 放置观测', '⑩ 人工监测记录',
)


class CenterStage(QWidget):
    resized = Signal()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.resized.emit()


STATUS_COLOR = {
    "等待": QColor("#f2f4f7"),
    "进行中": QColor("#dbeafe"),
    "完成": QColor("#e3f4e7"),
    "异常": QColor("#fde8e8"),
}


def _cell(text, align=Qt.AlignmentFlag.AlignLeft) -> QTableWidgetItem:
    if text is None or text == '' or text == {} or text == []:
        value = '---'
    elif isinstance(text, (list, tuple)):
        value = ' / '.join('---' if part is None else str(part) for part in text)
    else:
        value = str(text)
    if all(part.strip() == '---' for part in value.split('/')):
        value = '---'
    item = QTableWidgetItem(value)
    item.setTextAlignment(align | Qt.AlignmentFlag.AlignVCenter)
    return item


def _fmt(value) -> str:
    if value is None:
        return ""
    if isinstance(value, (dict, list)):
        return json.dumps(value, ensure_ascii=False)
    return str(value)


def _json_value(value, fallback):
    if isinstance(value, (dict, list)):
        return value
    try:
        return json.loads(value) if value else fallback
    except (ValueError, TypeError):
        return fallback


def _format_processing_time(result) -> str:
    timing = result.get('timing') if isinstance(result, dict) else None
    try:
        seconds = float(timing.get('total_s')) if isinstance(timing, dict) else None
        return f'{seconds:.2f} 秒' if seconds is not None and isfinite(seconds) and seconds >= 0 else '---'
    except (TypeError, ValueError, OverflowError):
        return '---'


def _format_points(points, per_row: int = 1) -> str:
    """Readable coordinate cells; retain an explicitly supplied fourth R value."""
    if not points:
        return "---"
    lines = []
    for index, point in enumerate(points):
        try:
            values = [f'{float(value):g}' for value in point[:4]]
            axes = [f'{axis} {value}' for axis, value in zip('XYZR', values)]
            lines.append(f'P{index + 1}  ' + '  '.join(axes[:2]) +
                         ('\n' + '  '.join(axes[2:]) if len(axes) > 2 else ''))
        except (TypeError, ValueError):
            lines.append(f'P{index + 1}  {point}')
    return '\n\n'.join(lines)


def _point_cell(text: str) -> QTableWidgetItem:
    item = _cell(text, Qt.AlignmentFlag.AlignTop)
    item.setFont(interface_font())
    return item


class MainWindow(QMainWindow):
    # 接收线程只发信号，各相机拉文件/配对都在界面线程做。
    mechPlcSignal = Signal(str, str)
    mechGroupReady = Signal(str, str, str)
    mechFetchFailed = Signal(str)
    # 海康按整车攒角点信号：静默期到了触发单次拉取，拉完一次性登记整车角点。
    hikPlcSignal = Signal(str, str)
    hikGroupReady = Signal(object)     # 拉取脚本输出 HIK_GROUPS_READY 后的组列表
    captureAmbiguous = Signal(str, str)
    hikFetchFailed = Signal()          # 没拉到新组，重试

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFont(interface_font())
        self.setWindowTitle("现场装车作业系统")
        self.db = Database()
        self.camera_store = CameraCaptureStore(self.db)
        self.mech_store = MechCaptureStore(self.db)
        self.db200 = create_gateway(self.db)
        self.field_receiver = self.db200 if isinstance(self.db200, FieldDB200) else None
        from services.camera_receipts import CameraReceipts
        self._camera_receipts = CameraReceipts(RECEIVE_ROOT / '待登记回执') if self.field_receiver else None
        self.axis_dialog = None
        if self.field_receiver:
            # 写库成功后从接收线程通知；只发 Qt 信号，界面线程再转给 monitor。
            self.field_receiver.on_signal = self._on_db200_signal
        self.engine = FlowEngine(self.db, self.db200, self)
        self.bridge = TwinBridge(self)
        self.monitor = LidarMonitor(self.db, self)
        # 现场接 DB200 时才启用信号门控；模拟模式仍按文件落地自动算。
        self.monitor.radar_signal_mode = bool(self.field_receiver)
        self.monitor.mech_signal_mode = bool(self.field_receiver)
        self.monitor.hik_signal_mode = bool(self.field_receiver)
        self.latest_pcd = ""
        self.latest_camera = ""
        self._latest_auto_result = {}; self._latest_auto_path = ""
        self._latest_manual_result = {}; self._latest_manual_path = ""
        self._display_lidar_result = {}
        # 梅卡独立信号通道：和雷达、海康各走各的队列与执行池，互不等待。
        self._mech_queue: deque[tuple[str, str]] = deque()
        self._mech_active_key: str | None = None
        self._mech_active_received: str = ""
        self._mech_fetch_process = None
        self._mech_fetch_ambiguous = False
        self._mech_ready_group: tuple[str, str] | None = None
        self._mech_pending: dict[int, tuple[str, str]] = {}  # pallet_id -> (sample_key, photo_path)
        self._mech_display_cache = None
        self._mech_wait_logged = False
        # 海康独立信号通道：一个信号=一个角点，整车拍完再统一登记/计算。
        self._hik_signals: list[tuple[str, str]] = []
        self._hik_batch_timer = QTimer(self)       # 攒够角点数后的短确认
        self._hik_batch_timer.setSingleShot(True)
        self._hik_batch_timer.setInterval(5000)
        self._hik_batch_timer.timeout.connect(self._on_hik_quiet)
        self._hik_quiet_timer = QTimer(self)       # 角点数不足时的长静默兜底
        self._hik_quiet_timer.setSingleShot(True)
        self._hik_quiet_timer.setInterval(60000)
        self._hik_quiet_timer.timeout.connect(self._on_hik_quiet)
        self._hik_batch_busy = False
        self._hik_fetch_process = None
        self._hik_fetch_retries = 0
        self._hik_run_id = None
        self._hik_active_batch = None  # immutable (run ID, ordered signals, shot plan)
        self._hik_conflicted = False
        self._last_radar_link_ts = 0.0
        self._radar_link_warning = ""
        self.monitor.workflow_id_provider = lambda: (self.engine.current_run_id if self.engine.running else None)
        self._selected_step: str | None = None
        self._build_ui()
        self._set_initial_window_geometry()
        self._connect()
        self.monitor.start()
        if self.field_receiver:
            self._restore_camera_receipts()
            self.field_receiver.start()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(300)
        self.refresh()
        self._log(f"系统就绪。当前：{MODE_LABEL}；实际结果按流程记录，未接通的通讯或算法环节保持等待。")

    def _set_initial_window_geometry(self) -> None:
        """Store a centered restore size before the entry point maximizes us."""
        screen = self.screen()
        if screen is None:
            return
        available = screen.availableGeometry()
        minimum = self.minimumSizeHint()
        width = max(minimum.width(), round(available.width() * 0.70))
        height = max(minimum.height(), round(available.height() * 0.70))
        self.resize(width, height)
        self.move(available.x() + (available.width() - self.width()) // 2,
                  available.y() + (available.height() - self.height()) // 2)

    # ------------------------------------------------------------------ 构建界面
    def _build_ui(self) -> None:
        central = QWidget(self)
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)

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
        self.sp_pallet.setRange(1, 200)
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
        self.lb_status = QLabel("状态：未开始")
        self.lb_status.setObjectName('statusLabel')
        bar_layout.addWidget(self.lb_status)
        bar_layout.addStretch(1)
        self.btn_axis_monitor = QPushButton("机械臂实时坐标")
        self.btn_axis_monitor.setEnabled(self.field_receiver is not None)
        self.btn_axis_monitor.setToolTip("读取 PLC 四轴当前值" if self.field_receiver
                                         else "现场模式下可查看 PLC 四轴当前值")
        bar_layout.addWidget(self.btn_axis_monitor)
        root.addWidget(bar)

        # 主体三栏
        splitter = QSplitter(Qt.Orientation.Horizontal)
        self.main_splitter = splitter
        splitter.setChildrenCollapsible(False)
        splitter.setHandleWidth(8)
        root.addWidget(splitter, 1)

        # 左：流程步骤
        left = QWidget()
        self.left_column = left
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(8)
        title = QLabel("装车作业流程")
        title.setObjectName('sectionTitle')
        left_layout.addWidget(title)
        self.step_list = QTableWidget(len(STEPS), 2)
        self.step_list.setHorizontalHeaderLabels(["步骤", "状态"])
        self.step_list.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        self.step_list.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Fixed)
        self.step_list.setColumnWidth(1, 70)
        self.step_list.verticalHeader().setVisible(False)
        self.step_list.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.step_list.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.step_list.setWordWrap(True)
        self.step_list.verticalHeader().setMinimumSectionSize(34)
        for i, (_, name) in enumerate(STEPS):
            item = _cell(STEP_DISPLAY_NAMES[i])
            item.setToolTip(name)
            self.step_list.setItem(i, 0, item)
            self.step_list.setItem(i, 1, _cell("等待"))
            self.step_list.setRowHeight(i, 44)
        left_layout.addWidget(self.step_list, 3)
        self.lb_progress = QLabel("车次 - / -　托盘 -　角点 -")
        self.lb_progress.setWordWrap(True)
        left_layout.addWidget(self.lb_progress)
        splitter.addWidget(left)

        # 中：老项目的多 tab 结构（孪生常驻底层，其它页用不透明遮罩盖住）
        center_wrap = QWidget()
        self.center_column = center_wrap
        center_wrap.setMinimumWidth(540)
        center_wrap_l = QVBoxLayout(center_wrap)
        center_wrap_l.setContentsMargins(0, 0, 0, 0)
        center_wrap_l.setSpacing(8)
        self.center_tab_bar = QTabBar()
        self.center_tab_bar.setObjectName('mainNavigation')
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

        # 1 实时雷达：预览占据中央，比较字段放在右侧。
        radar_page = QWidget()
        radar_l = QVBoxLayout(radar_page)
        radar_l.setContentsMargins(0, 0, 0, 0)
        if LidarWorkspace is not None:
            self.radar_preview = LidarWorkspace()
            self.radar_preview.set_auto_mode(True)
            self.radar_preview.submit_processing = self.monitor.submit_manual
            self.radar_preview.status_changed.connect(lambda text: self._log(text))
        else:
            self.radar_preview = QLabel("缺少 vtk，无法加载三维点云视图\n请安装 vtk>=9.3 后重启")
            self.radar_preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self.radar_preview.setMinimumHeight(230)
            self.radar_preview.setStyleSheet("background:#1c2026;color:#9fb0c0;border:1px solid #d6dce5;")
        radar_l.addWidget(self.radar_preview, 1)
        self.center_overlay.addWidget(radar_page)

        # 2/3/4 角点、插孔、动态监测分别显示，共用后台图像处理器。
        self.camera_workspace = CameraWorkspace(self)
        self.camera_workspace.selectionChanged.connect(self._on_camera_selection)
        self.camera_workspace.contextChanged.connect(self._on_camera_context)
        self.camera_workspace.captureProcessed.connect(self._on_camera_processed)
        self.camera_workspace.precomputeDone.connect(lambda msg:self._log(f'[相机] {msg}'))
        self.camera_workspace.mech.previewRequested.connect(self._choose_mech_samples)
        self.camera_workspace.mech.observation_button.clicked.connect(self._record_manual_observation)
        self.camera_workspace.mech.simulationRequested.connect(self.start_mech_demo)
        self.center_overlay.addWidget(self.camera_workspace.hik_page)
        self.center_overlay.addWidget(self.camera_workspace.mech.pages['pick'])
        self.center_overlay.addWidget(self.camera_workspace.mech.pages['place'])

        # Keep workflow record backing tables while their separate pages are hidden.
        self._record_tables=QWidget(self);self._record_tables.hide()
        self.tb_board=self._make_table(["车板","角点 XYZ(mm)【算法结果】","长(mm)","宽(mm)","高(mm)"])
        self.tb_hik=self._make_table(["角点","结果X【算法】","结果Y【算法】","结果Z【算法】","结果R【算法】",
            "拍照位X","拍照位Y","拍照位Z","拍照位R","拍照时间"])
        self.tb_mech=self._make_table(["托盘","算法插取坐标【算法】","货物实际位置【算法】","偏差(mm)【算法】",
            "拍插孔PLC坐标","放货后拍照位","完成","开始时间"])
        self.tb_vert=self._make_table(["托盘","中心点偏转0(mm)【算法】","中心点偏转1(mm)【算法】","检测时间"])
        for table in (self.tb_board,self.tb_hik,self.tb_mech,self.tb_vert):table.setParent(self._record_tables)

        # 6 下传记录 + 梅卡本机与DB200现场比对
        transfer_page = QWidget()
        transfer_l = QVBoxLayout(transfer_page)
        transfer_l.setContentsMargins(4, 4, 4, 4)
        transfer_l.addWidget(QLabel("装车流程结果留档" if self.field_receiver
                                    else "DB200 下传记录（send / ACK / 解析结果）"))
        self.tb_transfer = self._make_table(["时间", "数据组", "步骤", "事件", "详情", "ACK", "解析结果"])
        transfer_l.addWidget(self.tb_transfer, 1)
        compare_bar = QHBoxLayout()
        compare_bar.addWidget(QLabel("梅卡插取点与 DB200 现场坐标对比"))
        self.btn_compare = QPushButton("重试梅卡取图")
        self.btn_compare.setToolTip("重试当前叉取信号的取图或登记")
        self.btn_compare.setObjectName('primary')
        compare_bar.addWidget(self.btn_compare)
        self.btn_radar_link = QPushButton("雷达重拉最新")
        self.btn_radar_link.setToolTip("为当前 PLC 车辆重试拉取最新 ITL")
        compare_bar.addWidget(self.btn_radar_link)
        compare_bar.addStretch(1)
        transfer_l.addLayout(compare_bar)
        self.tb_compare = self._make_table([
            "PLC 流水号", "流程编号", "托盘", "照片",
            "本机拍照XYZ(mm)", "现场拍照XYZ(mm)", "拍照偏差XYZ(mm)", "拍照偏差模长",
            "本机插取XYZ(mm)", "现场插取XYZ(mm)", "偏差XYZ(mm)", "偏差模长",
        ])
        transfer_l.addWidget(self.tb_compare, 1)
        transfer_l.addWidget(QLabel("雷达本机扫描 ↔ DB200 现场雷达（PLC 信号触发拉取，算完即绑定，只存对应关系）"))
        self.tb_radar_link = self._make_table([
            "PLC 流水号", "流程编号", "测量ID", "扫描时间(工控机)", "DB接收时间(本机)", "残差(s)",
        ])
        transfer_l.addWidget(self.tb_radar_link, 1)
        transfer_l.addWidget(QLabel("雷达角点对比（本机算法 ↔ DB200 现场坐标，平板4点/高低板8点，偏差现算不入库）"))
        self.tb_radar_compare = self._make_table([
            "车次", "测量ID", "角点", "本机XYZ(mm)", "现场XYZ(mm)", "偏差XYZ(mm)", "偏差模长",
        ])
        transfer_l.addWidget(self.tb_radar_compare, 1)
        transfer_l.addWidget(QLabel("海康角点对比（本机算法 ↔ DB200 拍照结果坐标，按信号到达顺序 P1~Pn，偏差现算不入库）"))
        self.tb_hik_compare = self._make_table([
            "PLC 流水号", "车次", "角点", "照片", "本机XYZ(mm)", "现场XYZ(mm)", "偏差XYZ(mm)", "偏差模长",
        ])
        transfer_l.addWidget(self.tb_hik_compare, 1)
        self.center_overlay.addWidget(transfer_page)

        self.center_overlay.hide()
        self.center_stage.resized.connect(self._layout_center_stage)
        splitter.addWidget(center_wrap)

        # DB200 fills the lower left, directly below the process list.
        gb = QGroupBox(f"DB200 · {self.field_receiver.protocol_label} 接收" if self.field_receiver else "DB200 模拟交换区")
        self.db200_group = gb
        gb_layout = QVBoxLayout(gb)
        gb_layout.setContentsMargins(8, 18, 8, 8)
        gb_layout.setSpacing(8)
        summary_header = "最近入库" if self.field_receiver else "步骤 / 摘要"
        self.tb_db200 = self._make_table(["数据组", "开始", "完毕", summary_header])
        self.tb_db200.setObjectName('db200Table')
        gb_layout.addWidget(self.tb_db200, 1)
        mode_row = QHBoxLayout()
        self.rb_auto = QRadioButton("自动 ACK")
        self.rb_manual = QRadioButton("手动 ACK")
        self.rb_auto.setChecked(True)
        mode_row.addWidget(self.rb_auto)
        mode_row.addWidget(self.rb_manual)
        gb_layout.addLayout(mode_row)
        self.btn_ack = QPushButton("模拟接收（手动 ACK）")
        gb_layout.addWidget(self.btn_ack)
        if self.field_receiver:
            for control in (self.rb_auto, self.rb_manual, self.btn_ack):
                control.hide()
            self.plc_status = QLabel()
            self.plc_status.setWordWrap(True)
            gb_layout.addWidget(self.plc_status)
            self._plc_notice = None
        left_layout.addWidget(gb, 2)

        # Right: Hik results and capture inputs; other contexts compare software/site.
        right = QWidget()
        self.right_column = right
        right.setMinimumWidth(380)
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(8)
        self.comparison_title = QLabel('数字孪生 · 数据对比')
        self.comparison_title.setObjectName('sectionTitle')
        right_layout.addWidget(self.comparison_title)
        self.comparison_note = QLabel('现场列仅显示已提供的参考数据')
        self.comparison_note.setObjectName('mutedLabel')
        right_layout.addWidget(self.comparison_note)
        self.comparison_stack = QStackedWidget()
        comparison_tables = []
        for _name in CENTER_TABS:
            headers = ['字段', '数据'] if _name in ('角点精定位','货物动态监测') else ['字段', '本软件', '现场']
            table = self._make_table(headers)
            table.setObjectName('comparisonTable')
            table.setWordWrap(True)
            table.setTextElideMode(Qt.TextElideMode.ElideNone)
            table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.Fixed)
            table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
            if len(headers) == 3:
                table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
            table.horizontalHeader().setMinimumSectionSize(40)
            table.setColumnWidth(0, 78)
            self.comparison_stack.addWidget(table)
            comparison_tables.append(table)
        (self.tb_overview_compare, self.tb_radar, self.tb_hik_camera_compare,
         self.tb_pick_compare, self.tb_monitor_compare,
         self.tb_transfer_compare) = comparison_tables
        right_layout.addWidget(self.comparison_stack, 1)
        splitter.addWidget(right)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        splitter.setStretchFactor(2, 0)
        splitter.setSizes([280, 810, 540])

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
        self.log.setVisible(False)
        root.addWidget(self.log)

        self.setStyleSheet(WORKBENCH_STYLE)

        # Size once with the display font, so polling preserves operator adjustments.
        self.tb_db200.ensurePolished()
        header = self.tb_db200.horizontalHeader()
        header.setStretchLastSection(False)
        header.setMinimumSectionSize(24)
        header.setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        header.resizeSection(0, 98)
        metrics = self.tb_db200.fontMetrics()
        flag_width = max(metrics.horizontalAdvance(text) for text in ("True", "False", "---")) + 20
        for column in (1, 2):
            header.resizeSection(column, max(flag_width, header.sectionSizeHint(column)))
        last_width = max(header.sectionSizeHint(3), metrics.horizontalAdvance("00:00:00") + 20)
        self.tb_db200.setMinimumWidth(
            sum(header.sectionSize(column) for column in range(3)) + last_width
            + 2 * self.tb_db200.frameWidth() + self.tb_db200.verticalScrollBar().sizeHint().width()
        )

    def _make_table(self, headers: list[str]) -> QTableWidget:
        table = QTableWidget(0, len(headers))
        table.setHorizontalHeaderLabels(headers)
        table.verticalHeader().setVisible(False)
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        table.setAlternatingRowColors(True)
        table.setWordWrap(True)
        table.verticalHeader().setMinimumSectionSize(32)
        table.verticalHeader().setDefaultSectionSize(36)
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
        self.btn_axis_monitor.clicked.connect(self._open_axis_monitor)
        self.btn_ack.clicked.connect(self._manual_ack)
        self.rb_auto.toggled.connect(self._mode_changed)
        self.center_tab_bar.currentChanged.connect(self._on_center_tab)
        self.monitor.radarPcdReady.connect(self._on_radar_ready)
        self.monitor.manualPcdReady.connect(self._on_manual_lidar_ready)
        self.monitor.jobQueued.connect(self._on_lidar_queued)
        if hasattr(self.monitor, 'processingProgress'):
            self.monitor.processingProgress.connect(self._on_source_progress)
        else:
            self.monitor.algorithmProgress.connect(self._on_lidar_progress)
        if hasattr(self.radar_preview, 'source_changed'):
            self.radar_preview.source_changed.connect(self._on_lidar_source_changed)
            self.radar_preview.result_ready.connect(self._on_workspace_manual_result)
        self.monitor.cameraImageReady.connect(self._on_camera_ready)
        self.btn_compare.clicked.connect(self._on_mech_relink)
        self.btn_radar_link.clicked.connect(self._on_radar_relink)
        self.mechPlcSignal.connect(self._queue_mech_signal)
        self.mechGroupReady.connect(self._on_mech_group_ready)
        self.mechFetchFailed.connect(self._on_mech_fetch_failed)
        self.captureAmbiguous.connect(self._capture_ambiguous)
        self.hikPlcSignal.connect(self._queue_hik_signal)
        self.hikGroupReady.connect(self._on_hik_group_ready)
        self.hikFetchFailed.connect(self._on_hik_fetch_failed)
        self.monitor.monitorLog.connect(self._log)
        self.log_toggle.toggled.connect(self._on_log_toggled)
        self._mode_changed()
        self._layout_center_stage()

    def _open_axis_monitor(self):
        if self.field_receiver is None:
            return
        if self.axis_dialog is None:
            try:
                settings = load_axis_settings()
                settings_error = ""
            except (ValueError, OSError) as exc:
                settings = default_axis_settings()
                settings_error = str(exc)
            self.axis_dialog = AxisMonitorDialog(AxisMonitor(settings=settings), self,
                                                 settings_error=settings_error)
        self.axis_dialog.showNormal()
        self.axis_dialog.raise_()
        self.axis_dialog.activateWindow()

    def closeEvent(self, event):
        workspace = getattr(self, 'radar_preview', None)
        if hasattr(workspace, 'has_running_threads') and workspace.has_running_threads():
            self._log('正在完成点云读取，请稍后关闭窗口')
            event.ignore()
            return
        if self.axis_dialog is not None and not self.axis_dialog.shutdown():
            event.ignore()
            QTimer.singleShot(250, self.close)
            return
        if self.field_receiver and not self.field_receiver.stop():
            event.ignore()
            QTimer.singleShot(250, self.close)
            return
        self.camera_workspace.shutdown()
        self.monitor.stop()
        if hasattr(workspace, 'shutdown'):
            workspace.shutdown()
        super().closeEvent(event)

    def _layout_center_stage(self) -> None:
        rect = self.center_stage.rect()
        self.quick.setGeometry(rect)
        self.center_overlay.setGeometry(rect)

    def _on_center_tab(self, index: int) -> None:
        self.comparison_stack.setCurrentIndex(index)
        self.comparison_title.setText(f'{CENTER_TABS[index]} · '+('结果与拍照记录' if index==2 else '数据对比'))
        self.comparison_note.setText('世界坐标由本软件计算；现场提供图像和 PLC 拍照位' if index==2 else '现场列仅显示已提供的参考数据')
        self.comparison_note.setWordWrap(True)
        for table in (self.comparison_stack.currentWidget(),):
            table.resizeRowsToContents()
        if index <= 0:
            self.center_overlay.hide()
        else:
            self.center_overlay.show()
            self.center_overlay.raise_()
            self.center_overlay.setCurrentIndex(index - 1)
            if index == 1:
                self._refresh_radar_preview()
            elif index in (2,3,4):
                if index in (3,4):self.camera_workspace.mech.set_phase('pick' if index==3 else 'place')
                self.camera_workspace.set_device('hik' if index==2 else 'mech')
                self._refresh_camera_gallery()
                self._refresh_camera_comparison(getattr(self,'_active_reference',{}))

    def _show_lidar_result(self, path: str, result: dict) -> None:
        self.latest_pcd = path
        self._display_lidar_result = result
        if hasattr(self.radar_preview, 'set_input_path'):
            self.radar_preview.set_input_path(path, force=True)
            if result:
                self.radar_preview.set_result(result)
        self.refresh()

    def _on_db200_signal(self, area, sample_key, received_at) -> None:
        """接收线程回调：只发 Qt 信号，界面线程再分别触发三条独立通道。"""
        if area == "雷达数据send" and hasattr(self, 'monitor'):
            self.monitor.on_plc_radar_signal(sample_key, received_at)
        elif area == "视觉引导叉取send":
            self.mechPlcSignal.emit(str(sample_key), str(received_at))
        elif area == "视觉角点send":
            self.hikPlcSignal.emit(str(sample_key), str(received_at))

    def _on_radar_ready(self, path: str, result: dict) -> None:
        # A previous automatic job may finish after a newer file has queued.
        # Its record is already saved; keep the newest submission on screen.
        latest_id=self._latest_auto_result.get('lidar_measure_id')
        completed_id=result.get('lidar_measure_id')
        if isinstance(latest_id,int) and isinstance(completed_id,int) and completed_id<latest_id:
            return
        self._latest_auto_path = path; self._latest_auto_result = result
        if hasattr(self.radar_preview, 'set_input_path'):
            self.radar_preview.set_input_path(path, mode='automatic')
            self.radar_preview.set_result(result, mode='automatic')
        if getattr(self.radar_preview, 'auto_mode', True):
            self._show_lidar_result(path, result)
        else:
            self.refresh()

    def _on_manual_lidar_ready(self, path: str, result: dict) -> None:
        result = dict(result, pcd_path=path, input_source='manual')
        if hasattr(self.radar_preview, '_processing_result'):
            self.radar_preview._processing_result(result)
        else:
            self._on_workspace_manual_result(dict(result,pcd_path=path))

    def _on_workspace_manual_result(self, result: dict) -> None:
        result=dict(result)
        path=result.get('pcd_path') or getattr(self.radar_preview,'_input_path','')
        result.setdefault('pcd_path',path);result.setdefault('input_source','manual')
        self._latest_manual_path = path; self._latest_manual_result = result
        if hasattr(self.radar_preview, 'set_result'):
            self.radar_preview.set_result(result, mode='manual')
        if not getattr(self.radar_preview, 'auto_mode', True):
            self._show_lidar_result(path, result)

    def _on_lidar_source_changed(self, automatic: bool) -> None:
        path = self._latest_auto_path if automatic else self._latest_manual_path
        result = self._latest_auto_result if automatic else self._latest_manual_result
        self._show_lidar_result(path, result)

    def _on_lidar_queued(self, path: str, job: dict) -> None:
        automatic = job['source_mode'] == 'automatic'
        pending = dict(success=False, pcd_path=path, input_source=job['source_mode'],
            workflow_run_id=job.get('run_id'), lidar_measure_id=job.get('measure_id'),
            scan_time=job.get('scan_time'), processing_status='queued',
            message='自动点云已到达，等待处理' if automatic else '演示已提交，等待计算')
        if automatic:
            self._latest_auto_path=path; self._latest_auto_result=pending
            if hasattr(self.radar_preview, 'set_input_path'):
                self.radar_preview.set_input_path(path, mode='automatic')
                self.radar_preview.set_result(pending, mode='automatic')
        else:
            self._latest_manual_path=path; self._latest_manual_result=pending
            if hasattr(self.radar_preview, 'set_result'):
                self.radar_preview.set_result(pending, mode='manual')
        if automatic == getattr(self.radar_preview, 'auto_mode', True):
            self._show_lidar_result(path, pending)

    def _on_lidar_progress(self, path: str, value: int, message: str) -> None:
        if path == self.latest_pcd and hasattr(self.radar_preview, '_progress'):
            self.radar_preview._progress(value, message)

    def _on_source_progress(self, mode: str, path: str, value: int, message: str) -> None:
        if hasattr(self.radar_preview, 'set_source_progress'):
            self.radar_preview.set_source_progress(mode, path, value, message)

    def _on_camera_ready(self, path: str, kind: str, *, mech_selection=None) -> None:
        self.latest_camera = path
        mech=self.camera_workspace.mech
        self.camera_workspace.receive_image(path, kind)
        self._refresh_camera_gallery()
        if kind=='mech' and mech_selection and mech.preview_active and mech_selection[0]==mech._live_sync[1]:mech.end_preview()
        if kind=='mech' and mech_selection and mech_selection[0]!=self.camera_workspace.mech._scope:
            return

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
                self.step_list.item(i, 1).setText(status)
                self.step_list.item(i, 1).setToolTip(f'{status} · {detail}' if detail else status)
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
        if key in ('S4','S5'):self.camera_workspace.set_device('hik')
        elif key in ('S6','S7','S8','S9','S10'):
            self.camera_workspace.set_device('mech')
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
        if self.field_receiver:
            return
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
    def _refresh_radar_preview(self, force: bool = False) -> None:
        path = self.latest_pcd
        if not path and getattr(self.radar_preview, 'auto_mode', True):
            records = self.db.fetch("radar_measure", where="source_mode=%s", params=("automatic",),
                                    order="measure_id DESC", limit=1)
            path = (records[0].get("point_cloud_path") if records else "") or ""
        if not path or not Path(path).is_file():
            if hasattr(self.radar_preview, 'setText'):
                self.radar_preview.setText("尚无点云数据")
            else:
                self.radar_preview.set_input_path('')
            return
        if hasattr(self.radar_preview, 'set_input_path'):
            self.radar_preview.set_input_path(path, force=force)
            return
        self.radar_preview.setText('仅显示最终分割结果；三维显示组件不可用，请安装 vtk 后重启')

    def _refresh_camera_gallery(self) -> None:
        self._sync_camera_workspace()

    def _sync_camera_workspace(self, hik_rows=None, pallet_rows=None):
        hik_rows = self.db.fetch('hik_photo', order='photo_id') if hik_rows is None else hik_rows
        pallet_rows = self.db.fetch('pallet_task', order='pallet_id') if pallet_rows is None else pallet_rows
        run_id = self.engine.current_run_id if self.engine.running else None
        if run_id is None:
            scopes=[row['run_id'] for row in hik_rows+pallet_rows if row.get('run_id') is not None]
            run_id=max(scopes) if scopes else None
        board = self._latest_auto_result
        if run_id is not None and board.get('workflow_run_id') != run_id:board = {}
        if not board:
            where, params = ('run_id=%s AND source_mode=%s',(run_id,'automatic')) if run_id is not None else ('source_mode=%s',('automatic',))
            rows = self.db.fetch('radar_measure',where=where,params=params,order='measure_id DESC',limit=1)
            rows = [row for row in rows if run_id is None or row.get('run_id') == run_id]
            if rows:
                board = _json_value(rows[0].get('algorithm_result_json'),{})
                if not board:board = {'is_high_low_board':rows[0].get('high_low_board_flag')}
        mech_run = None
        if self.field_receiver:
            cycles = self.db.fetch('vehicle_run', where='plc_endpoint=%s', params=(self.field_receiver.endpoint,),
                                   order='run_id DESC', limit=1)
            if cycles:
                cycle = cycles[0]
                mech_run = cycle['run_id']
                serial = cycle.get('vehicle_serial')
                label = f'PLC 流水号 {serial}' if serial is not None else '下辆车 · 待 PLC 流水号'
                self.lb_progress.setText(f'{label}　{cycle.get("status") or ""}')
        self.camera_workspace.sync(hik_rows,pallet_rows,run_id=run_id,mech_run_id=mech_run,board_result=board,default_count=int(self.cb_corner.currentText()),pallet_count=self.sp_pallet.value())

    def receive_hik_capture(self, path, point_id, *, run_id, capture_pose=None, captured_at=None, capture_meta=None):
        """Communication adapter: associate the provided Pn before inference."""
        row=self.camera_store.register_hik(path,point_id,run_id=run_id,capture_pose=capture_pose,captured_at=captured_at,capture_meta=capture_meta)
        self._on_camera_ready(row['photo_path'],'hik')
        return row['photo_id']

    def receive_mech_capture(self,path,phase,*,run_id,row_no,side,capture_pose=None,site_pick_pose=None,captured_at=None,capture_meta=None):
        """Site adapter: bind phase + row + side before displaying a Mech photo."""
        row=self.mech_store.register(path,phase,run_id=run_id,row_no=row_no,side=side,
            capture_pose=capture_pose,site_pick_pose=site_pick_pose,captured_at=captured_at,capture_meta=capture_meta)
        self._on_camera_ready(row[phase+'_photo_path'],'mech',mech_selection=(row['run_id'],phase,row['round_no']))
        return row['pallet_id']

    def _record_manual_observation(self):
        from manual_observation_dialog import ManualObservationDialog
        runs = self.db.fetch('vehicle_run', order='run_id DESC', limit=1000)
        if not runs:
            QMessageBox.information(self, '人工监测', '请先登记车次')
            return
        mech = self.camera_workspace.mech
        dialog = ManualObservationDialog(self.mech_store, runs, mech._scope,
                                         mech._selected_round, self)
        if dialog.exec():
            self.refresh()
            self._log('[梅卡] 放置后人工监测记录已保存')

    def _choose_mech_samples(self):
        from services.mech_field_samples import default_demo_folder
        folder=QFileDialog.getExistingDirectory(self,'选择现场样本目录或 -color 文件夹',str(default_demo_folder()))
        if not folder:return
        try:self.preview_mech_folder(folder)
        except Exception as exc:QMessageBox.warning(self,'现场样本预览',str(exc))

    def start_mech_demo(self):
        from services.mech_field_samples import default_demo_folder,load_field_samples
        folder=default_demo_folder()
        try:
            samples=load_field_samples(folder)[:20]
            if len(samples)!=20:raise ValueError('10排模拟需要20张原始照片，请检查模拟样本目录')
            self.camera_workspace.set_device('mech')
            self.center_tab_bar.setCurrentIndex(3)
            self.camera_workspace.mech.start_simulation(samples,source=folder)
            self._log('[梅卡模拟] 20张/10排/40次显示：插孔右→监测右→插孔左→监测左；不写入数据库')
        except Exception as exc:QMessageBox.warning(self,'模拟现场流程',str(exc))

    def preview_mech_folder(self,folder):
        from services.mech_field_samples import load_field_samples
        samples=load_field_samples(folder)
        self.camera_workspace.mech.show_preview(samples,source=folder)
        self._refresh_camera_comparison(getattr(self,'_active_reference',{}))
        self._log(f'[梅卡预览] {len(samples)} 组现场样本，仅显示验证，未写入数据库')
        return samples

    def receive_hik_capture_pose(self, photo_id, point_id, *, run_id, capture_pose):
        self.camera_store.attach_plc_pose(photo_id,point_id,run_id=run_id,capture_pose=capture_pose)
        self._refresh_camera_gallery()

    def _on_camera_selection(self, device, path, record):
        self._selected_camera_path=path
        self._refresh_camera_comparison(getattr(self,'_active_reference',{}))

    def _on_camera_context(self, device):
        self._refresh_camera_comparison(getattr(self,'_active_reference',{}))

    def _on_camera_processed(self, payload):
        try:
            job = payload['job']
            if job['device'] == 'mech':
                saved = self.mech_store.save_prediction(payload)
                if saved and job.get('phase') == 'pick' and not job['record'].get('_sample_preview'):
                    pallet_id, path = job['record']['pallet_id'], str(job['path'])
                    signal = mech_db200_compare.lookup_photo_signal(self.db, photo_path=path, pallet_id=pallet_id)
                    if signal and signal.get('sample_key'):
                        self._mech_pending[pallet_id] = (str(signal['sample_key']), path)
            else:
                saved = self.camera_store.save_prediction(payload)
                world = payload.get('world_result') or {}
                if saved and world.get('world_ready'):
                    hik_db200_compare.bind_result(
                        self.db, photo_id=job['record']['photo_id'],
                        our_xyz=world.get('world_xyz_mm'))
        except Exception as exc:self._log(f'[相机] 像素结果保存失败：{exc}')
        self._try_bind_mech_pending()

    # ------------------------------------------------------- 海康角点信号通道
    def _hik_plan(self, run_id):
        rows = self.db.fetch('plc_db200_radar_send', where='vehicle_cycle_id=%s', params=(run_id,), limit=1)
        if len(rows) == 1 and rows[0].get('高低板车标志') in (0, 1):
            return STEPPED_SHOTS if rows[0]['高低板车标志'] else FLAT_SHOTS
        return ()

    def _current_run_id(self) -> int | None:
        return self.engine.current_run_id if self.engine.running else None

    def _queue_hik_signal(self, sample_key, received_at) -> None:
        key = str(sample_key)
        try:
            rows = self.db.fetch('plc_db200_corner_send', where='sample_key=%s', params=(key,), limit=1)
            if not rows or not rows[0].get('vehicle_cycle_id'):
                self._log(f'[海康] 信号 {key[:8]} 没有所属车次，待核对')
                return
            run = int(rows[0]['vehicle_cycle_id'])
            if self._hik_active_batch:
                if key in {r['sample_key'] for r in self._hik_active_batch[1]}:
                    return
                self._hik_conflicted = True
            if self._hik_run_id != run:
                if self._hik_signals:
                    self._log(f'[海康] 切换车次，流程 {self._hik_run_id} 未配对的信号待核对')
                self._hik_run_id = run
                self._hik_signals.clear()
                self._hik_batch_timer.stop()
            self._hik_signals = self.db.fetch('plc_db200_corner_send',
                where='vehicle_cycle_id=%s', params=(run,), order='id', limit=9)
            plan = self._hik_plan(run)
            self._hik_quiet_timer.start()
            if plan and len(self._hik_signals) >= len(plan):
                self._hik_batch_timer.start()
            self._log(f'[海康] 流程 {run} 已有 {len(self._hik_signals)} 个角点信号')
        except Exception as exc:
            self._log(f'[海康] 读取本车信号失败：{exc}')

    def _on_hik_quiet(self) -> None:
        if self._hik_batch_busy or not self._hik_signals:
            return
        self._hik_batch_timer.stop()
        self._hik_quiet_timer.stop()
        run = self._hik_run_id
        try:
            plan = self._hik_plan(run)
        except Exception as exc:
            self._log(f'[海康] 暂时读不到本车板型：{exc}')
            self._hik_quiet_timer.start()
            return
        if not plan or len(plan) != len(self._hik_signals):
            self._log(f'[海康] 流程 {run} 信号数或本车板型未确认，待核对')
            return
        self._hik_active_batch = (run, tuple(self._hik_signals), plan)
        self._hik_signals = []
        self._hik_batch_busy = True
        self._hik_conflicted = False
        self._hik_fetch_retries = 0
        self._start_hik_group_fetch(len(plan))

    def _finish_hik_batch(self):
        self._hik_active_batch = None
        self._hik_batch_busy = self._hik_conflicted = False
        if self._hik_signals:
            self._hik_batch_timer.start()

    def _capture_ambiguous(self, device, key):
        if device == 'hik' and self._hik_active_batch and key == self._hik_active_batch[1][0]['sample_key']:
            self._log('[海康] 工控机有多种配对可能，整批保留待核对')
            self._finish_hik_batch()
        elif device == 'mech' and key == self._mech_active_key:
            self._log(f'[梅卡] 信号 {key[:8]} 的采集组待核对')
            self._mech_active_key = self._mech_fetch_process = self._mech_ready_group = None
            self._mech_fetch_ambiguous = False
            self._pump_mech_signal()

    def _start_hik_group_fetch(self, count: int) -> None:
        """用本批信号触发取图，请求回执固定候选文件，数量或归属有歧义时待核对。"""
        batch = self._hik_active_batch
        if not batch or self._hik_conflicted:
            self._finish_hik_batch()
            return
        request_id = batch[1][0]['sample_key']
        script = Path(__file__).resolve().parent / 'scripts' / 'camera_sync_hik.py'
        if not script.is_file():
            self._log(f'[海康] 同步脚本缺失：{script}')
            self._finish_hik_batch()
            return
        env = os.environ.copy()
        env['PYTHONIOENCODING'] = 'utf-8'
        if CAMERA_SHARE_PASSWORD:
            env.setdefault('HIK_SMB_PASSWORD', CAMERA_SHARE_PASSWORD)
        command = [sys.executable, '-u', str(script), '--latest-groups', str(count), '--request-id', request_id,
                   '--dest', str(MONITOR_IMAGE_DIRS[0])]
        if CAMERA_HIK_SHARE:
            command += ['--source', CAMERA_HIK_SHARE]
        if CAMERA_SHARE_USER:
            command += ['--user', CAMERA_SHARE_USER]
        try:
            process = subprocess.Popen(
                command, cwd=str(script.parent.parent), env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding='utf-8', errors='replace', bufsize=1,
                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        except Exception as exc:
            self._log(f'[海康] 拉取进程启动失败：{exc}')
            self._finish_hik_batch()
            return
        self._hik_fetch_process = process

        def read_log():
            ready = False
            try:
                for line in process.stdout:
                    text = line.rstrip()
                    self.monitor.monitorLog.emit('[海康共享] ' + text)
                    if 'HIK_GROUPS_READY:' in text:
                        body = text.split('HIK_GROUPS_READY:', 1)[1]
                        self.hikGroupReady.emit(body.strip())
                        ready = True
                    elif 'AMBIGUOUS_CAPTURE:' in text:
                        self.captureAmbiguous.emit('hik', request_id)
                        ready = True
                    elif 'NOT_ENOUGH_GROUPS' in text:
                        self.hikFetchFailed.emit()
                        ready = True
            except Exception as exc:
                self.monitor.monitorLog.emit(f'[海康共享] 日志读取异常：{exc}')
            finally:
                try:
                    process.stdout.close()
                except Exception:
                    pass
                if not ready:
                    self.hikFetchFailed.emit()

        threading.Thread(target=read_log, name='hik-group-fetch', daemon=True).start()

    def _on_hik_fetch_failed(self) -> None:
        batch = self._hik_active_batch
        if not batch:
            return
        self._hik_fetch_retries += 1
        if self._hik_conflicted or self._hik_fetch_retries > 3:
            self._log(f'[海康] 流程 {batch[0]} 未能取得唯一的完整照片组，待核对')
            self._finish_hik_batch()
            return
        QTimer.singleShot(3000, lambda: self._start_hik_group_fetch(len(batch[2]))
                          if self._hik_active_batch is batch else None)

    def _on_hik_group_ready(self, body: str) -> None:
        batch = self._hik_active_batch
        if not batch:
            return
        try:
            run, signals, plan = batch
            if self._hik_conflicted:
                raise ValueError('取图期间又收到角点信号，照片归属待核对')
            current = self.db.fetch('plc_db200_corner_send', where='vehicle_cycle_id=%s',
                                    params=(run,), order='id', limit=9)
            keys = [row['sample_key'] for row in signals]
            if [row['sample_key'] for row in current] != keys:
                raise ValueError('工控机返回照片前原车次已有额外角点信号，待核对')
            groups = parse_group_receipt(body, Path(MONITOR_IMAGE_DIRS[0]))
            if len(groups) != len(signals):
                raise ValueError('工控机组数与本车信号数不符')
            key = signals[0]['sample_key']
            if self._camera_receipts:
                self._camera_receipts.retain('hik', key, run=run, body=body,
                    signals=[row['sample_key'] for row in signals], plan=list(plan))
            for shot, (point, site, group) in enumerate(zip(plan, signals, groups), 1):
                self._register_hik_group(run, point, shot, site, group)
            if self._camera_receipts:
                self._camera_receipts.complete('hik', key)
            self._log(f'[海康] 流程 {run} 的 {len(groups)} 个实拍角点已登记')
        except Exception as exc:
            self._log(f'[海康] 整批登记未完成：{type(exc).__name__}: {exc}')
        finally:
            self._finish_hik_batch()

    def _register_hik_group(self, run, point, shot, site, group):
        from services.vehicle_archive import archive_camera_capture
        key = site['sample_key']
        when = capture_time(group)
        files = [p for kind in ('intensity', 'depth', 'xyz', 'ply') for p in group[kind]]
        mapped = archive_camera_capture(self.db, run_id=run, device='hik', event_key=key,
            stamp=group['stamp'], files=files, stage_root=MONITOR_IMAGE_DIRS[0],
            source_root=CAMERA_HIK_SHARE or None, corner_no=point)
        group = dict(group)
        for kind in ('intensity', 'depth', 'xyz', 'ply'):
            group[kind] = [str(mapped[str(Path(p).resolve())]) for p in group[kind]]
        path = group['intensity'][0]
        pose = [site.get('拍照位坐标' + a) for a in 'XYZR']
        result = [site.get('拍照结果坐标' + a) for a in 'XYZR']
        existing = self.db.fetch('hik_photo', where='sample_key=%s', params=(key,), limit=2)
        if existing:
            if len(existing) != 1 or (existing[0]['run_id'], existing[0]['corner_no'],
                    existing[0]['photo_path']) != (run, point, path):
                raise ValueError('原有角点关联与本次回执冲突')
            photo_id = existing[0]['photo_id']
        else:
            fields = dict(sample_key=key, shot_no=shot, source_captured_at=when, match_status='按顺序匹配')
            fields.update({f'site_result_{a.lower()}': value for a, value in zip('XYZR', result)})
            row = self.camera_store.register_hik(path, f'P{point}', run_id=run,
                capture_pose=pose if None not in pose else None, captured_at=when,
                capture_meta=build_capture_meta(group), signal_fields=fields)
            photo_id = row['photo_id']
        comparison = hik_db200_compare.bind(self.db, sample_key=key, run_id=run, corner_no=point,
            photo_id=photo_id, photo_path=path, match_time=site['received_at'], site_xyz=result[:3])
        if comparison.get('error'):
            raise ValueError(comparison['error'])
        self._on_camera_ready(path, 'hik')

    # ------------------------------------------------------- 梅卡信号通道
    def _queue_mech_signal(self, sample_key, received_at) -> None:
        """叉取信号入队（界面线程）；只管梅卡，不挡雷达和海康。"""
        key = str(sample_key)
        if self._mech_active_key == key or any(k == key for k, _ in self._mech_queue):
            return
        registering = any(k == self._mech_active_key for k, _ in self._mech_pending.values())
        if self._mech_active_key and not self._mech_ready_group and not registering:
            # The camera supplies a latest group, with no PLC key. Once two
            # triggers overlap, the returned photo cannot identify either one.
            self._log(f'[梅卡] 信号 {self._mech_active_key[:8]} / {key[:8]} 取图重叠，照片待匹配')
            self._mech_fetch_ambiguous = self._mech_fetch_process is not None
            if not self._mech_fetch_ambiguous:
                self._mech_active_key = None
            return
        if self._mech_queue:
            waiting, _ = self._mech_queue.popleft()
            self._log(f'[梅卡] 信号 {waiting[:8]} / {key[:8]} 均未取得照片，待匹配')
            return
        self._mech_queue.append((key, str(received_at)))
        self._log(f'[梅卡] PLC 信号 {key[:8]} 已登记，等待拉取照片（队列 {len(self._mech_queue)}）')
        self._pump_mech_signal()

    def _pump_mech_signal(self) -> None:
        if not self.field_receiver or self._mech_active_key is not None or not self._mech_queue:
            return
        key, received = self._mech_queue.popleft()
        self._mech_active_key = key
        self._mech_active_received = received
        self._mech_wait_logged = False
        self._start_mech_group_fetch()

    def _start_mech_group_fetch(self) -> None:
        """信号触发一次最新照片组拉取；常驻同步在现场模式下已停掉。"""
        key = self._mech_active_key
        if not key or self._mech_fetch_process is not None:
            return
        script = Path(__file__).resolve().parent / 'scripts' / 'camera_sync_mech.py'
        if not script.is_file():
            self._log(f'[梅卡] 同步脚本缺失：{script}')
            self._mech_active_key = None
            self._pump_mech_signal()
            return
        env = os.environ.copy()
        env['PYTHONIOENCODING'] = 'utf-8'
        if CAMERA_SHARE_PASSWORD:
            env.setdefault('MECH_SMB_PASSWORD', CAMERA_SHARE_PASSWORD)
        command = [sys.executable, '-u', str(script), '--latest-group', '--request-id', key,
                   '--dest', str(MONITOR_IMAGE_DIRS[1])]
        if CAMERA_MECH_SHARE:
            command += ['--source', CAMERA_MECH_SHARE]
        if CAMERA_SHARE_USER:
            command += ['--user', CAMERA_SHARE_USER]
        try:
            process = subprocess.Popen(
                command, cwd=str(script.parent.parent), env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding='utf-8', errors='replace', bufsize=1,
                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        except Exception as exc:
            self._log(f'[梅卡] 拉取进程启动失败：{exc}')
            self._mech_active_key = None
            self._pump_mech_signal()
            return
        self._mech_fetch_process = process

        def read_log():
            ready = False
            try:
                for line in process.stdout:
                    text = line.rstrip()
                    self.monitor.monitorLog.emit('[梅卡共享] ' + text)
                    if 'GROUP_READY:' in text:
                        body = text.split('GROUP_READY:', 1)[1]
                        stamp, _, paths = body.partition('|')
                        self.mechGroupReady.emit(key, stamp.strip(), paths.strip())
                        ready = True
                    elif 'AMBIGUOUS_CAPTURE:' in text:
                        self.captureAmbiguous.emit('mech', key)
                        ready = True
                    elif 'NO_NEW_GROUP' in text:
                        self.mechFetchFailed.emit(key)
                        ready = True
            except Exception as exc:
                self.monitor.monitorLog.emit(f'[梅卡共享] 日志读取异常：{exc}')
            finally:
                try:
                    process.stdout.close()
                except Exception:
                    pass
                if not ready:
                    self.mechFetchFailed.emit(key)

        threading.Thread(target=read_log, name='mech-group-fetch', daemon=True).start()

    def _on_mech_fetch_failed(self, key: str) -> None:
        if self._mech_active_key != key:
            return
        self._mech_fetch_process = None
        if self._mech_fetch_ambiguous:
            self._mech_fetch_ambiguous = False
            self._mech_active_key = None
            self._pump_mech_signal()
            return
        QTimer.singleShot(3000, lambda: self._retry_mech_fetch(key))

    def _retry_mech_fetch(self, key: str) -> None:
        if (self._mech_active_key != key or self._mech_ready_group is not None
                or any(signal_key == key for signal_key, _ in self._mech_pending.values())):
            return
        self._log(f'[梅卡] 信号 {self._mech_active_key[:8]} 尚未拉到新照片组，重试')
        self._start_mech_group_fetch()

    def _on_mech_group_ready(self, key: str, stamp: str, paths: str) -> None:
        if self._mech_active_key != key:
            return
        if self._mech_fetch_ambiguous:
            self._on_mech_fetch_failed(key)
            return
        self._mech_fetch_process = None
        if self._camera_receipts:
            try:
                self._camera_receipts.retain('mech', key, stamp=stamp, paths=paths)
            except (ValueError, OSError) as exc:
                self._log(f'[梅卡] 保存拉取回执失败：{exc}')
                return
        self._mech_ready_group = (stamp, paths)
        self._try_register_mech_group()

    def _restore_camera_receipts(self):
        """Replay committed source selections only; never fetch today's newest for an old PLC key."""
        for receipt, error in self._camera_receipts.pending():
            if error:
                self._log(f'[相机] 回执需核对：{error}')
                continue
            try:
                key = receipt['key']
                if receipt['device'] == 'hik':
                    run, keys = receipt['run'], receipt['signals']
                    rows = self.db.fetch('plc_db200_corner_send', where='vehicle_cycle_id=%s', params=(run,), order='id')
                    signals = [row for row in rows if row['sample_key'] in keys]
                    if [row['sample_key'] for row in signals] != keys or self._hik_plan(run) != tuple(receipt['plan']):
                        raise ValueError('原车次信号或板型与已保存回执不符')
                    self._hik_active_batch = (run, signals, tuple(receipt['plan']))
                    self._on_hik_group_ready(receipt['body'])
                elif receipt['device'] == 'mech':
                    if self._mech_active_key:
                        continue
                    self._mech_active_key = key
                    self._mech_ready_group = (receipt['stamp'], receipt['paths'])
                    self._try_register_mech_group()
            except Exception as exc:
                self._log(f'[相机] 恢复回执失败：{exc}')

    def _try_register_mech_group(self) -> None:
        """把拉到的照片组登记成一个托盘的插孔记录，再让相机工作区自动算。"""
        if not self._mech_ready_group or self._mech_active_key is None:
            return
        stamp, paths = self._mech_ready_group
        rgb = next((p for p in paths.split('|') if p and Path(p).name.lower().startswith('rgb_image_')), None)
        if not rgb:
            self._log(f'[梅卡] {stamp} 拉取结果里没有 rgb 照片，跳过本组')
            self._mech_ready_group = None
            self._mech_active_key = None
            self._pump_mech_signal()
            return
        photo = Path(MONITOR_IMAGE_DIRS[1]) / rgb
        if not photo.is_file():
            return
        key = self._mech_active_key
        try:
            from services.vehicle_archive import archive_camera_capture
            from services.mech_field_samples import STAMP
            trigger = mech_db200_compare.fetch_signal(self.db, key)
            if not trigger or not trigger.get('vehicle_cycle_id') or not trigger.get('pallet_seq'):
                raise ValueError('叉取记录缺少已确认的车次或托盘序号')
            run_id, number = int(trigger['vehicle_cycle_id']), int(trigger['pallet_seq'])
            match = STAMP.fullmatch(photo.stem)
            if not match or match.group(1) != stamp:
                raise ValueError('彩色图采集时间与拉取回执不符')
            when = datetime.strptime(stamp, '%Y%m%d_%H%M%S_%f')
            stage = Path(MONITOR_IMAGE_DIRS[1])
            files = [(stage / item).resolve() for item in paths.split('|') if item]
            mapped = archive_camera_capture(self.db, run_id=run_id, device='mech', event_key=key,
                stamp=stamp, files=files, stage_root=stage, source_root=CAMERA_MECH_SHARE or None,
                pallet_seq=number, phase='pick')
            photo = Path(mapped[str(photo.resolve())])
            existing = self.db.fetch('pallet_task', where='pick_photo_path=%s',
                                     params=(str(photo.resolve()),), limit=2)
            if existing:
                signal = mech_db200_compare.lookup_photo_signal(self.db, photo_path=str(photo))
                if signal and str(signal.get('sample_key')) == key:
                    if self._camera_receipts:
                        self._camera_receipts.complete('mech', key)
                    self._mech_ready_group = self._mech_active_key = None
                    self._pump_mech_signal()
                    return
                # A crash after storing the pallet but before binding the compare row
                # can safely resume the same run and pallet with the original receipt.
                if signal or len(existing) != 1 or (existing[0]['run_id'], existing[0]['round_no']) != (run_id, number):
                    self._capture_ambiguous('mech', key)
                    return
            row_no = (number + 1) // 2
            side = 'right' if number % 2 else 'left'
            # Persist the identity before publishing the photo to inference or selection.
            row = self.mech_store.register(str(photo), 'pick', run_id=run_id, row_no=row_no, side=side,
                captured_at=when, match_status='按顺序匹配')
        except Exception as exc:
            if not self._mech_wait_logged:
                self._log(f'[梅卡] 登记托盘失败：{exc}')
                self._mech_wait_logged = True
            if isinstance(exc, ValueError):
                self._capture_ambiguous('mech', key)
            return
        pallet_id = int(row['pallet_id'])
        self._mech_ready_group = None
        self._mech_pending[pallet_id] = (key, str(photo))
        self._try_bind_mech_pending()
        self._on_camera_ready(str(photo), 'mech', mech_selection=(run_id, 'pick', number))

    def _try_bind_mech_pending(self) -> None:
        """登记即保存现场坐标。该照片的算法完成后，再更新同一条比较记录。"""
        if not self._mech_pending:
            return
        try:
            from services.mech_db200_compare import bind_result
        except Exception as exc:
            self._log(f'[DB200比对] 绑定服务加载失败：{exc}')
            return
        for pallet_id, (key, path) in list(self._mech_pending.items()):
            try:
                stats = bind_result(self.db, sample_key=key, pallet_id=pallet_id, photo_path=path)
            except Exception as exc:
                stats = dict(error=f'{type(exc).__name__}: {exc}')
            if stats.get('inserted') or stats.get('updated') or stats.get('skipped'):
                if self._camera_receipts:
                    self._camera_receipts.complete('mech', key)
                self._mech_pending.pop(pallet_id, None)
                self._mech_wait_logged = False
                self._mech_display_cache = None
                if self._mech_active_key == key:
                    self._mech_active_key = None
                    self._pump_mech_signal()
                if stats.get('inserted'):
                    self._log(f'[DB200比对] 信号 {key[:8]} ↔ 托盘 {pallet_id} 已写入对比表')
            elif stats.get('error') and not self._mech_wait_logged:
                self._mech_wait_logged = True
                self._log(f'[DB200比对] {stats["error"]}')

    def _on_mech_relink(self) -> None:
        """Retry the active fetch; an old unbound signal has no known camera group."""
        if not self.field_receiver:
            self._log('[梅卡] 重新拉取仅在现场 DB200 模式下可用')
            return
        if self._mech_ready_group:
            self._try_register_mech_group()
        elif self._mech_pending:
            self._try_bind_mech_pending()
        elif self._mech_active_key and not self._mech_fetch_process:
            self._retry_mech_fetch(self._mech_active_key)
        else:
            self._log('[梅卡] 正在拉取照片' if self._mech_fetch_process else '[梅卡] 等待新的叉取信号')

    def _on_radar_relink(self) -> None:
        """最新 ITL 只允许分配给当前仍在装车的雷达周期。"""
        if not self.field_receiver:
            return
        try:
            from services.radar_db200_link import DB200_TABLE, LINK_TABLE
            runs = self.db.fetch('vehicle_run', where='plc_endpoint=%s', params=(self.field_receiver.endpoint,),
                                 order='run_id DESC', limit=1)
            if runs and runs[0].get('vehicle_serial') is not None and runs[0].get('end_time') is None:
                rows = self.db.fetch(DB200_TABLE, where='vehicle_cycle_id=%s', params=(runs[0]['run_id'],), limit=1)
                if rows:
                    row = rows[0]
                    key = row['sample_key']
                    if self.db.fetch(LINK_TABLE, where='sample_key=%s', params=(key,), limit=1):
                        self._log('[雷达] 当前流水号已绑定点云')
                        return
                    self.monitor.on_plc_radar_signal(key, row.get('received_at'))
                    self._log(f'[雷达] 当前流水号 {row["vehicle_serial"]} 已触发重拉')
                    return
            self._log('[雷达] 当前没有进行中的 PLC 雷达车辆')
        except Exception as exc:
            self._log(f'[雷达] 重拉触发失败：{type(exc).__name__}: {exc}')

    def _vehicle_serials(self, records):
        run_ids = sorted({row['run_id'] for row in records if row.get('run_id') is not None})
        if not run_ids:
            return {}
        markers = ','.join(['%s'] * len(run_ids))
        runs = self.db.fetch('vehicle_run', where=f'run_id IN ({markers})', params=tuple(run_ids))
        return {row['run_id']: row.get('vehicle_serial') for row in runs}

    def _plc_signal_for_pick_photo(self, record, path):
        if record.get('_sample_preview') or self.camera_workspace.mech.preview_active:
            return None, '样本预览'
        if not path or not record.get('pallet_id') or not record.get('pick_photo_path'):
            return None, '待匹配'
        photo = Path(path).resolve()
        identity = (record['pallet_id'], str(photo))
        if Path(record['pick_photo_path']).resolve() != photo:
            return None, '待匹配'
        cached = self._mech_display_cache
        if cached and cached[0] == identity and monotonic() < cached[2]:
            return cached[1], cached[3]
        try:
            signal = mech_db200_compare.lookup_photo_signal(self.db, photo_path=str(photo), pallet_id=identity[0])
            status = f'PLC 叉取 #{signal["id"]}' if signal and signal.get('id') is not None else (
                '已匹配 PLC 叉取信号' if signal else '待匹配')
            if signal and signal.get('vehicle_cycle_id'):
                serial = signal.get('vehicle_serial')
                owner = f'流水号 {serial}' if serial is not None else '待下辆车流水号'
                status = f'{owner} · 第 {signal["pallet_seq"]} 托 · {status}'
        except Exception:
            signal, status = None, 'PLC 绑定读取失败'
        pending_serial = signal and signal.get('vehicle_cycle_id') and signal.get('vehicle_serial') is None
        expires = monotonic() + 1 if not signal or pending_serial else float('inf')
        self._mech_display_cache = (identity, signal, expires, status)
        return signal, status

    @staticmethod
    def _stored_pick_xyz(record, path):
        signature = record.get('pick_algorithm_image_signature')
        if (not signature or record.get('_sample_preview') or not path or not record.get('pick_photo_path')
                or Path(record['pick_photo_path']).resolve() != Path(path).resolve()
                or record.get('pick_image_signature') not in (None, signature)):
            return None
        values = [record.get('pick_result_' + axis) for axis in 'xyz']
        try:
            if all(v is not None and isfinite(float(v)) for v in values) and image_signature(path) == signature:
                return values
        except (OSError, ValueError, TypeError, OverflowError):
            pass
        return None

    def _refresh_camera_comparison(self, reference):
        workspace=self.camera_workspace;record=workspace.current_record
        path=workspace.current_path;site=reference.get('camera') if isinstance(reference.get('camera'),dict) else {}
        table=self.tb_hik_camera_compare if workspace.device=='hik' else self.tb_pick_compare if workspace.mech.phase=='pick' else self.tb_monitor_compare
        if workspace.device=='hik':
            count=8 if workspace._kind=='high_low' else 4
            names=[f'P{i}' for i in range(1,count+1)]
            output=workspace.current_prediction
            pairs=[['角点世界坐标',''],['拍照位 PLC 坐标',''],
                ['当前角点',workspace._selected_point],
                ['图像文件',Path(path).name if path else None],
                ['拍照时间',record.get('captured_at')],
                ['单张耗时',f"{output['elapsed_s']:.2f} 秒" if output.get('elapsed_s') is not None else None],
                ['流程编号',record.get('run_id')],
                ['当前标定',workspace.processor.calibration_source() if hasattr(workspace.processor,'calibration_source') else '第二组.mfa'],
                ['现场角点结果 PLC 坐标','']]
            self._fill_table(table,pairs)
            for row,column,axes in ((0,1,('X','Y','Z')),(1,1,('X','Y','Z','R')),(8,1,('X','Y','Z','R'))):
                grid=table.cellWidget(row,column)
                if grid is None:
                    grid=CornerCoordinatesGrid(table,slot_count=count,axes=axes);table.setCellWidget(row,column,grid)
                grid.set_slot_count(count)
            ours=[]
            for name in names:
                world=(workspace._results.get(name) or {}).get('world_result') or {}
                ours.append(world.get('world_xyz_mm') if world.get('world_ready') else [None]*3)
            table.cellWidget(0,1).set_points(ours,names)
            poses=[[workspace._bindings.get(name,{}).get(f'capture_{axis}') for axis in 'xyzr'] for name in names]
            table.cellWidget(1,1).set_points(poses,names)
            table.cellWidget(1,1).setToolTip('每个角点照片对应的实际PLC拍照位姿；XYZ：mm，R：度')
            sites=[[workspace._bindings.get(name,{}).get(f'site_result_{axis}') for axis in 'xyzr'] for name in names]
            table.cellWidget(8,1).set_points(sites,names)
            table.cellWidget(8,1).setToolTip('DB200 拍照结果坐标XYZR；与本软件世界坐标逐角点对照')
            table.resizeRowsToContents()
            for row in (0,1,8):table.setRowHeight(row,table.cellWidget(row,1).sizeHint().height()+16)
            table.item(3,1).setToolTip(path)
            table.item(5,1).setToolTip('所选单张图像的后台处理耗时：读取/解码、YOLO 检测和三维换算；首张含模型加载与初始化，不含排队时间。')
        else:
            phase=workspace.mech.phase
            output=workspace.current_prediction or {}
            prediction=output.get('prediction') or {};world=output.get('world_result') or {}
            status={'success':'识别完成','review':'需复核','partial':'部分结果','failed':'未识别'}.get(prediction.get('status'),'---')
            if output.get('error'):status='处理失败'
            elapsed=output.get('elapsed_s')
            elapsed_text=f'{float(elapsed):.2f} 秒' if elapsed is not None else '---'
            position=pallet_position(workspace.mech._selected_round)
            capture=[record.get(f'{phase}_capture_{axis}') for axis in 'xyzr']
            captured_at=record.get(phase+'_captured_at')
            if phase=='pick':
                signal, match_status = self._plc_signal_for_pick_photo(record, path)
                plc = signal or {}
                plc_capture = [plc.get('拍照位坐标' + axis) for axis in 'XYZR']
                plc_pick = [plc.get('拍照结果坐标' + axis) for axis in 'XYZ']
                captured_at=captured_at or record.get('started_at')
                pairs=[['当前排位',position,''],['拍照位 PLC 坐标','',''],
                    ['插取点坐标','',''],['图像文件',Path(path).name if path else None,''],
                    ['拍照时间',captured_at,''],['流程编号',record.get('run_id'),''],
                    ['来源','现场样本预览 · 不保存' if record.get('_sample_preview') else '实拍记录', match_status]]
                our_pick = None
                if world.get('world_ready') and prediction.get('success'):
                    our_pick = world['world_xyz_mm']
                elif not output:
                    our_pick = self._stored_pick_xyz(record, path)
                pose_cells=[(1,1,plc_capture,'XYZR'),(2,1,our_pick,'XYZ'),(2,2,plc_pick,'XYZ')]
                pairs += [['识别模型','holes.pt','---'],['识别状态',status,'---'],
                    ['处理耗时',elapsed_text,'---'],['三维状态',world.get('message'),'---'],
                    ['复核说明',output.get('error') or prediction.get('failure_reason') or '---','---']]
                spans=(0,1,3,4,5)
            else:
                monitoring_status={'ready':'候选估算完成','not_ready':'参考深度不可用'}.get(world.get('status'),'---')
                pairs=[['当前排位',position],['拍照位 PLC 坐标',''],
                    ['图像文件',Path(path).name if path else None],['拍照时间',captured_at],
                    ['横向估算状态',monitoring_status],['流程编号',record.get('run_id')],
                    ['来源','现场样本预览 · 不保存' if record.get('_sample_preview') else '实时数据']]
                pose_cells=[(1,1,capture,'XYZR')];spans=()
                from services.pallet_positions import monitoring_edge
                focus=monitoring_edge(workspace.mech._selected_round)
                pairs += [['识别模型','direct.pt'],['关注边缘','转正图左侧（右侧放置）' if focus=='left' else '转正图右侧（左侧放置）'],
                    ['比较基准','随货上车的下方托盘' if prediction.get('pallet_box') else '---'],['方向 / 单位','基准托盘宽度方向 / mm']]
                measured=world.get('objects') or []
                value=world.get('candidate_outward_mm');pixels=world.get('two_d_protrusion_px')
                estimate=f'约 {value:.2f}' if value is not None else '---'
                kind=world.get('selected_object_kind');index=world.get('selected_object_index')
                location=(f'货物第{index}层' if kind=='cargo' else f'上层托盘{index}') if kind and index else '---'
                decision='候选有外伸' if world.get('has_outward') else '候选未外伸' if world.get('has_outward') is False else '---'
                pairs += [['二维重点对象',location],['二维外伸(px)',f'{pixels:.2f}' if pixels is not None else '---'],
                    ['候选外伸估算(mm)',estimate],['候选判断',decision]]
                failures=[obj['key']+'：'+obj.get('message','') for obj in measured if not obj.get('success')]
                if record.get('manual_recorded_at'):
                    pairs += [['实际观测时间', record.get('manual_observed_at')],
                              ['人工实测记录', record.get('manual_note')], ['记录人', record.get('manual_operator')]]
                pairs += [['处理耗时',elapsed_text],['估算说明',world.get('message')],
                    ['处理说明',output.get('error') or '；'.join(failures) or prediction.get('failure_reason') or '---']]
            self._fill_table(table,pairs)
            if phase == 'pick' and signal:
                table.item(6,2).setToolTip(f'plc_db200_fork_send · ID {plc.get("id")} · {plc.get("received_at") or ""}')
            for row in spans:table.setSpan(row,1,1,2)
            for row,column,pose,axes in pose_cells:
                grid=table.cellWidget(row,column)
                if grid is None:grid=PoseCoordinatesGrid(table,axes=axes);table.setCellWidget(row,column,grid)
                grid.set_pose(pose)
                if phase == 'pick' and (row, column) in ((1, 1), (2, 2)):
                    source = '拍照位坐标 XYZR（R 为 PLC 原始值）' if row == 1 else '拍照结果坐标 XYZ'
                    raw_values = '  '.join(f'{a} {v}' for a, v in zip(axes, pose) if v is not None)
                    grid.setToolTip(f'所选照片对应的叉取信号 · {source} · {match_status}\n{raw_values}'.strip())
            table.resizeRowsToContents()
            for row in {r for r,_,_,_ in pose_cells}:table.setRowHeight(row,70)
            table.item(3 if phase=='pick' else 2,1).setToolTip(path)
            if self.center_tab_bar.currentIndex() in (3,4):
                self.comparison_title.setText(('托盘插孔识别' if phase=='pick' else '货物动态监测')+' · 结果与拍照记录')
                self.comparison_note.setText('holes.pt · 同步深度、标定及实际拍照位换算XYZ' if phase=='pick' else '二维最大外伸候选 · 内部深度换算 · 仅估算宽度方向(mm)')

    # ------------------------------------------------------------------ 表格刷新
    def _fill_table(self, table: QTableWidget, rows: list[list]) -> None:
        table.setRowCount(len(rows))
        for r, row in enumerate(rows):
            for c, value in enumerate(row):
                item = _cell(value, Qt.AlignmentFlag.AlignLeft)
                if c == 0 and table.objectName() == 'comparisonTable':
                    field_font = interface_font()
                    field_font.setPixelSize(13)
                    item.setFont(field_font)
                item.setToolTip('' if value is None else str(value))
                table.setItem(r, c, item)
        table.resizeRowsToContents()

    def _refresh_context_comparisons(self, reference: dict, radar: list, display: dict) -> None:
        """Keep the right panel useful in each tab without inventing site values."""
        def text(table, row, column):
            item = table.item(row, column) if row >= 0 else None
            return item.text() if item is not None and item.text() else '---'

        def fill(table, rows):
            self._fill_table(table, [[label, _fmt(ours) if ours is not None else '---',
                _fmt(site) if site is not None and site != '' else '---'] for label, ours, site in rows])

        site_guide = _format_points(reference.get('hik_guide_plc_coordinates') or [])
        self._refresh_camera_comparison(reference)

        transfer_reference = reference.get('transfer') if isinstance(reference.get('transfer'), dict) else {}
        fill(self.tb_transfer_compare, [
            ['最近发送时间', text(self.tb_transfer, 0, 0) if self.tb_transfer.rowCount() else '---', transfer_reference.get('sent_at')],
            ['数据组 / 步骤', ' / '.join(text(self.tb_transfer, 0, column) for column in (1, 2)) if self.tb_transfer.rowCount() else '---',
             transfer_reference.get('group_step')],
            ['发送内容', text(self.tb_transfer, 0, 4) if self.tb_transfer.rowCount() else '---', transfer_reference.get('payload')],
            ['ACK（记录）', text(self.tb_transfer, 0, 5) if self.tb_transfer.rowCount() else '---', transfer_reference.get('ack')],
            ['解析结果（记录）', text(self.tb_transfer, 0, 6) if self.tb_transfer.rowCount() else '---', transfer_reference.get('parse_status')],
        ])
        fill(self.tb_overview_compare, [
            ['当前流程', self.engine.current_run_id or '未开始', reference.get('workflow_run_id')],
            ['当前托盘', self.engine.current_pallet or '---', None],
            ['当前角点', self.engine.current_corner or '---', None],
            ['点云来源', '实时自动' if getattr(self.radar_preview, 'auto_mode', True) else '手动演示 · 不保存', reference.get('source')],
            ['处理状态', display.get('message') or ('已有自动记录' if radar else '等待现场点云'), reference.get('message')],
            ['海康引导坐标', '---', site_guide],
            ['现场参考', '已接入' if reference else '---', reference.get('coordinate_frame')],
        ])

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

        # The demo remains entirely in RAM; only automatic records are queried.
        automatic = getattr(self.radar_preview, 'auto_mode', True)
        radar = self.db.fetch("radar_measure", where="source_mode=%s", params=("automatic",),
                              order="measure_id DESC", limit=1) if automatic else []
        display = self._display_lidar_result
        if display:
            saved = self.db.fetch('radar_measure', where='measure_id=%s',
                                  params=(display['lidar_measure_id'],), limit=1) if display.get('lidar_measure_id') else []
            row = dict(saved[0]) if saved else {}
            # Private payloads contain RAM cloud arrays and never belong in JSON.
            public_result = {key: value for key, value in display.items() if not key.startswith('_')}
            row.update(build_result_fields(public_result))
            row.update(measure_id=display.get('lidar_measure_id'), run_id=display.get('workflow_run_id'),
                source_mode=display.get('input_source', 'automatic' if automatic else 'manual'),
                point_cloud_path=display.get('pcd_path'), scan_time=display.get('scan_time'),
                measured_at=display.get('measured_at') or row.get('measured_at'),
                processing_status=display.get('processing_status') or ('completed' if display.get('success') else 'failed'))
            radar = [row]
        r = radar[0] if radar else {}
        corners = _json_value(r.get('corners_json'), [])
        reference = _json_value(r.get('reference_result_json'), {})
        if not isinstance(reference, dict):
            reference = {}
        # Legacy hik_guide_json has no guaranteed site provenance and is ignored.
        site_guide = reference.get('hik_guide_plc_coordinates') or []
        normalized = build_result_fields(reference) if reference else {}
        states = {'queued': '等待处理', 'running': '正在计算', 'completed': '已完成',
                  'partial': '需复核', 'failed': '失败', 'preempted': '已中断，自动任务优先'}
        missing = '---'
        dims = lambda values, fallback: (' / '.join(str(value) if value is not None else fallback for value in values)
                                         if any(value is not None for value in values) else fallback)
        kind = lambda value, fallback: {1: '高低板', 0: '单板'}.get(value, fallback)
        flag = lambda value, fallback: {1: '有', 0: '无'}.get(value, fallback)
        def board_dims(values,low):
            if low:
                if values.get('high_low_board_flag')==0:return '---'
                keys=('rear_board_length','rear_board_width','rear_board_height')
            else:
                keys=('front_board_length','front_board_width','front_board_height')
                if values.get('high_low_board_flag')==0 or not any(values.get(key) is not None for key in keys):keys=('length','width','height')
            return dims([values.get(key) for key in keys],'---')
        stored_result = _json_value(r.get('algorithm_result_json'), {})
        pairs = [
            ['雷达角点坐标', '', ''],
            ['板型', kind(r.get('high_low_board_flag'), missing), kind(normalized.get('high_low_board_flag'), '---')],
            ['前挡板', flag(r.get('has_front_baffle'), missing), flag(normalized.get('has_front_baffle'), '---')],
            ['垫木', '---' if r.get('high_low_board_flag') == 0 else flag(r.get('has_dunnage'), missing),
             '---' if normalized.get('high_low_board_flag') == 0 else flag(normalized.get('has_dunnage'), '---')],
            ['单／高板\n长宽高\n(mm)', board_dims(r,False),board_dims(normalized,False)],
            ['低板\n长宽高\n(mm)',board_dims(r,True),board_dims(normalized,True)],
            ['方向偏角\n(°)', r.get('deflection_angle') if r.get('deflection_angle') is not None else missing,
             normalized.get('deflection_angle') if normalized.get('deflection_angle') is not None else '---'],
            ['补偿 AxE1', r.get('comp_axe1'), normalized.get('comp_axe1')],
            ['补偿 AxE2', r.get('comp_axe2'), normalized.get('comp_axe2')],
            ['补偿 Ay', r.get('comp_ay'), normalized.get('comp_ay')],
            ['处理状态', states.get(r.get('processing_status'), '等待点云'), reference.get('processing_status', '---')],
            ['处理耗时', _format_processing_time(display or stored_result), _format_processing_time(reference)],

            ['来源', '实时自动' if automatic else '手动演示 · 不保存', reference.get('source', '---')],
            ['记录 / 流程', f"{r.get('measure_id') or '---'} / {r.get('run_id') or '---'}" if automatic else '演示，不保存', '---'],
            ['扫描 / 完成', dims([r.get('scan_time'), r.get('measured_at')], '---'), reference.get('scan_time', '---')],
            ['点云文件', r.get('point_cloud_path') or '---', reference.get('pcd_path', '---')],
        ]
        if automatic and self.field_receiver and r.get('run_id') is not None:
            serial = self._vehicle_serials([r]).get(r['run_id'])
            pairs.append(['PLC 流水号', '', serial])
        self._fill_table(self.tb_radar, pairs)
        for column in (1, 2):
            if self.tb_radar.cellWidget(0, column) is None:
                self.tb_radar.setCellWidget(0, column, CornerCoordinatesGrid(self.tb_radar))
        corner_ids = display.get('corner_ids') or stored_result.get('corner_ids')
        self.tb_radar.cellWidget(0, 1).set_points(corners, corner_ids)
        self.tb_radar.cellWidget(0, 2).set_points(reference.get('corner_points_xyz_mm') or [], reference.get('corner_ids'))
        self.tb_radar.resizeRowsToContents()
        # Include the comparison table's item padding around all eight slots.
        self.tb_radar.setRowHeight(0, self.tb_radar.cellWidget(0, 1).sizeHint().height()+16)

        # 板面数据
        boards: list[list] = []
        detailed = display
        if not detailed and radar:
            try:detailed=json.loads(radar[0].get('algorithm_result_json') or '{}')
            except (ValueError,TypeError):detailed={}
        if detailed.get('boards'):
            for board in detailed['boards']:
                name=('低板' if board.get('board_label')=='label_3' else '高板' if detailed.get('is_high_low_board') else '单板')
                boards.append([name,_format_points(board.get('corners_xyz_mm') or []),
                               board.get('length_mm'),board.get('width_mm'),board.get('height_mean_mm')])
        elif radar:
            r=radar[0];corners=json.loads(r.get('corners_json') or '[]')
            boards.append(['底板',_format_points(corners),r.get('length'),r.get('width'),r.get('height')])
        self._fill_table(self.tb_board, boards)
        if boards:
            self.tb_board.setItem(0, 1, _point_cell(boards[0][1]))
            self.tb_board.resizeRowsToContents()

        # 海康：主图按对应流程/Pn显示，二维识别不冒充三维坐标。
        hik_rows = self.db.fetch('hik_photo',order='photo_id')
        pallet_rows = self.db.fetch('pallet_task',order='pallet_id')
        self._active_reference = reference
        self._sync_camera_workspace(hik_rows,pallet_rows)
        self._fill_table(self.tb_hik, [[
            h["corner_no"],
            h.get("result_x"), h.get("result_y"), h.get("result_z"), h.get("result_r"),
            h.get("capture_x"), h.get("capture_y"), h.get("capture_z"), h.get("capture_r"),
            h.get("captured_at"),
        ] for h in hik_rows])

        # 梅卡
        mech_rows = []
        for p in pallet_rows:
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
            t["sent_at"], t["group_code"], t["step_code"],
            "本地留档" if t.get("parse_status") == "仅本地记录" else "发送",
            _fmt(json.loads(t.get("payload_json") or "{}"))[:90],
            ("—" if t.get("parse_status") == "仅本地记录" else
             "已接收" if t.get("ack_received") else "等待"),
            t.get("parse_status"),
        ] for t in transfers])

        # 梅卡本机与DB200现场比对（偏差现算，不入库）
        try:
            comparisons = self.db.fetch("mech_db200_compare", order="compare_id DESC", limit=80)
            def _diff(ours, sites):
                if all(v is not None for v in ours + sites):
                    d = [round(ours[i] - sites[i], 3) for i in range(3)]
                    return d, round(sum(x * x for x in d) ** 0.5, 3)
                return None, None

            serials = self._vehicle_serials(comparisons)
            def _diff_row(c):
                our_cap = [c.get("our_capture_x"), c.get("our_capture_y"), c.get("our_capture_z")]
                site_cap = [c.get("site_capture_x"), c.get("site_capture_y"), c.get("site_capture_z")]
                cap_d, cap_norm = _diff(our_cap, site_cap)
                our = [c.get("our_x"), c.get("our_y"), c.get("our_z")]
                site = [c.get("site_x"), c.get("site_y"), c.get("site_z")]
                d, norm = _diff(our, site)
                return [
                    serials.get(c.get("run_id")), c.get("run_id"), c.get("pallet_id"),
                    Path(c.get("photo_path") or "").name or "---",
                    our_cap, site_cap, cap_d, cap_norm,
                    our, site, d, norm,
                ]
            self._fill_table(self.tb_compare, [_diff_row(c) for c in comparisons])
        except Exception as exc:
            self._log(f'[DB200比对] 刷新表格失败：{exc}')

        # 雷达本机扫描与 DB200 现场雷达的对应关系
        try:
            links = self.db.fetch("radar_db200_link", order="link_id DESC", limit=80)
            serials = self._vehicle_serials(links)
            self._fill_table(self.tb_radar_link, [[
                serials.get(link.get("run_id")), link.get("run_id"), link.get("measure_id"),
                link.get("scan_time"), link.get("db_received_at"), link.get("time_gap_s"),
            ] for link in links])
        except Exception as exc:
            self._log(f'[雷达对应] 刷新表格失败：{exc}')

        # 雷达角点本机 vs DB200 现场（偏差现算，不入库）
        try:
            radar_cmps = self.db.fetch("radar_db200_compare", order="compare_id DESC", limit=120)
            rows = []
            for c in radar_cmps:
                our = [c.get("our_x"), c.get("our_y"), c.get("our_z")]
                site = [c.get("site_x"), c.get("site_y"), c.get("site_z")]
                diff, norm = None, None
                if all(v is not None for v in our + site):
                    diff = [round(our[i] - site[i], 3) for i in range(3)]
                    norm = round(sum(x * x for x in diff) ** 0.5, 3)
                rows.append([c.get("run_id"), c.get("measure_id"),
                             f'P{c.get("corner_no")}' if c.get("corner_no") else "---",
                             our, site, diff, norm])
            self._fill_table(self.tb_radar_compare, rows)
        except Exception as exc:
            self._log(f'[雷达角点对比] 刷新表格失败：{exc}')

        # 海康角点本机 vs DB200 拍照结果坐标（偏差现算，不入库）
        try:
            hik_cmps = self.db.fetch("hik_db200_compare", order="compare_id DESC", limit=120)
            serials = self._vehicle_serials(hik_cmps)
            rows = []
            for c in hik_cmps:
                our = [c.get("our_x"), c.get("our_y"), c.get("our_z")]
                site = [c.get("site_x"), c.get("site_y"), c.get("site_z")]
                diff, norm = None, None
                if all(v is not None for v in our + site):
                    diff = [round(our[i] - site[i], 3) for i in range(3)]
                    norm = round(sum(x * x for x in diff) ** 0.5, 3)
                rows.append([serials.get(c.get("run_id")), c.get("run_id"),
                             f'P{c.get("corner_no")}' if c.get("corner_no") else "---",
                             Path(c.get("photo_path") or "").name or "---",
                             our, site, diff, norm])
            self._fill_table(self.tb_hik_compare, rows)
        except Exception as exc:
            self._log(f'[海康角点对比] 刷新表格失败：{exc}')

        # DB200 状态
        rows, history = self.db200.snapshot()
        self._fill_table(self.tb_db200, [[
            r["label"], r["start_flag"], r["done_flag"],
            r["payload"] if self.field_receiver else f"{r['step']} · {r['payload']}"
        ] for r in rows])
        # 梅卡信号链：等车次建立、照片到齐、算法出结果时各自推进，不轮询配对。
        if self.field_receiver:
            self._try_register_mech_group()
            self._try_bind_mech_pending()
        if self.field_receiver:
            status, detail = self.field_receiver.status()
            self.plc_status.setText(status)
            self.plc_status.setToolTip(f"{self.field_receiver.connection_info}\n{detail}".rstrip())
            if detail and self._plc_notice != detail:
                self._log(f"[DB200] {status}　{detail}")
            if detail or status.startswith("采集中"):
                self._plc_notice = detail
        else:
            pending = [r for r in rows if r["pending"]]
            self.btn_ack.setEnabled(bool(pending) and not self.rb_auto.isChecked())
        self._refresh_context_comparisons(reference, radar, display)
        self._apply_step_selection()
