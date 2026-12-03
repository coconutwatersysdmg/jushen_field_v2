"""Standalone radar processing controls; background inference never calls PLC motion."""
from __future__ import annotations
from pathlib import Path
import traceback
import numpy as np
from PySide6.QtCore import QObject, QThread, Qt, QTimer, Signal, Slot
from PySide6.QtWidgets import (QCheckBox, QHBoxLayout, QLabel, QProgressBar,
    QPushButton, QSpinBox, QVBoxLayout, QWidget)
from radar_cloud_view import LABEL_COLORS, LABEL_NAMES, RadarCloudView


class CloudLoader(QObject):
    loaded = Signal(str, object, object)
    failed = Signal(str, str)
    finished = Signal()

    def __init__(self, path, *, raw=False):
        super().__init__(); self.path = path; self.raw = raw

    @Slot()
    def run(self):
        try:
            if self.raw:
                from utils.pcd_preview import load_xyz
                xyz, labels = load_xyz(self.path), None
            elif Path(self.path).suffix.lower() != '.txt':
                raise ValueError('三维窗口只读取最终分割结果，不加载原始PCD')
            else:
                data = np.loadtxt(self.path, ndmin=2)
                xyz, labels = data[:, :3], data[:, 3].astype(np.int32)
            self.loaded.emit(self.path, xyz, labels)
        except Exception as exc:
            self.failed.emit(self.path, f'{type(exc).__name__}: {exc}')
        finally:
            self.finished.emit()


class ModelPrepareWorker(QObject):
    progress = Signal(int, str)
    ready = Signal(dict)
    failed = Signal(str)
    finished = Signal()

    @Slot()
    def run(self):
        try:
            from services.radar_runtime import get_radar_runtime
            self.ready.emit(get_radar_runtime().prepare(self.progress.emit))
        except Exception as exc:
            self.failed.emit(str(exc))
        finally:
            self.finished.emit()


class RadarProcessingWorker(QObject):
    progress = Signal(int, str)
    result = Signal(dict)
    finished = Signal()

    def __init__(self, path):
        super().__init__(); self.path = path

    @Slot()
    def run(self):
        try:
            self.progress.emit(1, '准备处理：复用常驻模型…')
            from services.radar_runtime import get_radar_runtime
            output = get_radar_runtime().process_file(self.path, progress=self.progress.emit, result_tag='radar_view')
            self.result.emit(output)
        except Exception as exc:
            self.result.emit(dict(success=False, pcd_path=self.path,
                message=f'雷达处理失败：{type(exc).__name__}: {exc}', traceback=traceback.format_exc()))
        finally:
            self.finished.emit()


class RadarWorkspace(QWidget):
    result_ready = Signal(dict)
    status_changed = Signal(str)
    processing_changed = Signal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._input_path = ''; self._loading = set(); self._threads = []
        self._segmented = None; self._result = {}; self._result_sig = None
        self._raw = None; self._display_raw = False
        self.processing = False
        self.auto_preview = True  # v2：收到 PCD 后自动显示原始点云
        self.auto_mode = False    # v2：演练/现场自动链路下隐藏手动 PCD 入口
        layout = QVBoxLayout(self); layout.setContentsMargins(4,4,4,4); layout.setSpacing(5)
        bar = QHBoxLayout()
        self.info = QLabel('选择PCD后开始处理，中间仅显示最终分割结果'); self.info.setObjectName('mutedLabel')
        self.info.setWordWrap(True)
        self.run_button = QPushButton('开始雷达处理'); self.run_button.setObjectName('primary')
        self.run_button.setEnabled(False); self.run_button.clicked.connect(self.start_processing)
        self.raw_button = QPushButton('查看原始点云')
        self.raw_button.setEnabled(False); self.raw_button.clicked.connect(self.toggle_raw_preview)
        bar.addWidget(self.info, 1); bar.addWidget(self.raw_button); bar.addWidget(self.run_button)
        layout.addLayout(bar)
        views = QHBoxLayout(); views.setSpacing(4)
        for title in ('立体','顶视','底视','前视','后视','左视','右视'):
            button = QPushButton(title); button.clicked.connect(lambda checked=False, title=title: self.view.set_view(title))
            views.addWidget(button)
        views.addWidget(QLabel('点大小'))
        size = QSpinBox(); size.setRange(1, 8); size.setValue(2); size.setMaximumWidth(58)
        size.valueChanged.connect(lambda value: self.view.set_point_size(value)); views.addWidget(size)
        layout.addLayout(views)
        labels = QHBoxLayout(); self.label_checks = []
        for key, (name, color) in enumerate(zip(LABEL_NAMES, LABEL_COLORS)):
            check = QCheckBox(name); check.setChecked(True)
            check.setStyleSheet(f'QCheckBox {{ color: {color}; font-weight: 700; }}')
            check.toggled.connect(lambda visible, key=key: self.view.set_label_visible(key, visible))
            labels.addWidget(check); self.label_checks.append(check)
        self.corner_check = QCheckBox('角点'); self.corner_check.setChecked(True)
        self.corner_check.toggled.connect(lambda visible: self.view.set_corners_visible(visible))
        labels.addWidget(self.corner_check); labels.addStretch(1)
        layout.addLayout(labels)
        self.view = RadarCloudView(self); layout.addWidget(self.view, 1)
        self.waiting = QLabel('选择PCD后点击「开始雷达处理」\n处理期间显示进度，完成后显示三维分割点云')
        self.waiting.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.waiting.setWordWrap(True); self.waiting.setObjectName('mutedLabel')
        self.waiting.setStyleSheet('background: #eaf2fa; padding: 20px;')
        layout.insertWidget(layout.indexOf(self.view), self.waiting, 1)
        self.view.hide()
        self.progress_bar = QProgressBar(); self.progress_bar.setRange(0, 100); self.progress_bar.setValue(0)
        self.progress_bar.setFormat('选择PCD后点击「开始雷达处理」'); layout.addWidget(self.progress_bar)
        self._model_preparing = False
        # v2：模型由雷达监听线程统一常驻，不在界面构造时抢占加载
        if getattr(self, 'auto_prepare_model', False):
            QTimer.singleShot(400, self.prepare_model)

    def set_auto_mode(self, enabled: bool) -> None:
        """演练/现场：PCD 由链路自动给出，不暴露手动选文件/手动处理入口。"""
        self.auto_mode = bool(enabled)
        self.auto_preview = not self.auto_mode  # 自动链路不预加载单色原图，直接等彩色分割结果
        self.raw_button.setVisible(not self.auto_mode)
        self.run_button.setVisible(not self.auto_mode)
        if self.auto_mode:
            self.info.setText('自动链路：ITL → 本机转 PCD → 点云识别，无需手动选 PCD')
            self.waiting.setText('雷达算法自动计算中\n完成后显示彩色分割点云，无需手动选择')
            self.progress_bar.setFormat('等待雷达链路自动计算结果')

    def prepare_model(self):
        if self._model_preparing:
            return
        self._model_preparing = True
        worker = ModelPrepareWorker()
        worker.progress.connect(self._preload_progress)
        worker.ready.connect(self._model_ready)
        worker.failed.connect(self._model_prepare_failed)
        self._start_worker(worker)

    @Slot(int, str)
    def _preload_progress(self, value, message):
        if not self.processing:
            self.progress_bar.setFormat(message)

    @Slot(dict)
    def _model_ready(self, metadata):
        self._model_preparing = False
        if not self.processing:
            name = metadata.get('gpu_name') or metadata.get('device') or 'CPU'
            self.progress_bar.setFormat(f'模型已常驻就绪 · {name}')

    @Slot(str)
    def _model_prepare_failed(self, message):
        self._model_preparing = False
        if not self.processing:
            self.progress_bar.setFormat('模型准备失败，点击处理可重试')
            self.status_changed.emit('模型准备失败：' + message)

    def _start_worker(self, worker):
        thread = QThread(self); worker.moveToThread(thread)
        thread.started.connect(worker.run)
        worker.finished.connect(thread.quit); worker.finished.connect(worker.deleteLater)
        pair = (thread, worker); self._threads.append(pair)
        def cleanup():
            if pair in self._threads:
                self._threads.remove(pair)
            thread.deleteLater()
        thread.finished.connect(cleanup)
        thread.start()

    def set_input_path(self, path, *, force=False):
        path = str(path or '')
        if self.processing and path != self._input_path:
            return
        if not force and path == self._input_path:
            return
        if path != self._input_path:
            self._segmented = None; self._result = {}; self._result_sig = None
            self._raw = None; self._display_raw = False; self.raw_button.setText('查看原始点云')
            self.view.clear_cloud(); self.view.hide(); self.waiting.show()
        self._input_path = path
        self.run_button.setEnabled(bool(path) and not self.processing)
        self.raw_button.setEnabled(bool(path) and not self.processing)
        if not path:
            self.info.setText('请先选择有效PCD文件'); return
        self.info.setText((f'自动链路：{Path(path).name} · 等待点云识别结果' if self.auto_mode
                           else f'已选择：{Path(path).name} · 点击开始处理'))
        if self.auto_preview and not self.processing and self._raw is None:
            self.toggle_raw_preview()

    def toggle_raw_preview(self):
        if self.processing or not self._input_path:
            return
        if self._display_raw:
            self._display_raw = False; self.raw_button.setText('查看原始点云')
            self._raw = None
            if self._segmented is None:
                self.view.clear_cloud()
                self.view.hide(); self.waiting.show()
                self.info.setText((f'自动链路：{Path(self._input_path).name} · 等待点云识别结果' if self.auto_mode
                                   else f'已选择：{Path(self._input_path).name} · 点击开始处理'))
            else:
                self._display_current()
        elif self._raw is not None:
            self._display_raw = True; self.raw_button.setText('返回分割结果'); self._display_current()
        else:
            self.raw_button.setEnabled(False)
            self.info.setText('正在读取原始点云预览…')
            self._load_cloud(self._input_path, raw=True)

    def _load_cloud(self, path, *, raw=False):
        if path in self._loading:
            return
        self._loading.add(path)
        worker = CloudLoader(path, raw=raw)
        worker.loaded.connect(self._cloud_loaded)
        worker.failed.connect(self._cloud_failed)
        self._start_worker(worker)

    @Slot(str, object, object)
    def _cloud_loaded(self, path, xyz, labels):
        self._loading.discard(path)
        if labels is None:
            if path != self._input_path or self.processing:
                return
            self._raw = (xyz, None)
            # 关键：原始点云加载慢，若分割结果已到，不能被它覆盖回单色。
            if self._segmented is not None:
                return
            self._display_raw = True
            self.raw_button.setText('返回分割结果'); self.raw_button.setEnabled(True)
        else:
            if path != self._result.get('segmented_cloud_path'):
                return
            self._segmented = (xyz, labels); self._display_raw = False
            self.raw_button.setText('查看原始点云')
        self._display_current()

    @Slot(str, str)
    def _cloud_failed(self, path, message):
        self._loading.discard(path)
        self.raw_button.setEnabled(bool(self._input_path) and not self.processing)
        self.info.setText('三维点云读取失败：' + message)
        self.status_changed.emit('三维点云读取失败：' + message)

    def _display_current(self, *args):
        cloud = self._raw if self._display_raw else self._segmented
        if cloud is None:
            return
        xyz, labels = cloud
        self.waiting.hide(); self.view.show()
        self.view.set_cloud(xyz, labels)
        for key, check in enumerate(self.label_checks):
            self.view.set_label_visible(key, check.isChecked())
        if labels is not None:
            self.view.show_corners(self._result.get('boards') or [])
            self.view.set_corners_visible(self.corner_check.isChecked())
        kind = '原始点云预览' if self._display_raw else '最终分割结果'
        self.info.setText(f'{kind} · {Path(self._input_path).name} · 全量 {len(xyz):,} 点')

    @Slot()
    def start_processing(self):
        if self.processing or not self._input_path:
            return
        guard = getattr(self, 'can_run', None)
        if callable(guard) and not guard():
            self.status_changed.emit('其他流程正在执行，请完成后再单独运行雷达处理')
            return
        self.processing = True; self.run_button.setEnabled(False); self.run_button.setText('处理中…')
        self.raw_button.setEnabled(False); self.raw_button.setText('查看原始点云')
        self._raw = None; self._display_raw = False
        self.view.clear_cloud()
        self.view.hide(); self.waiting.setText('正在处理点云…\n完成后自动显示最终三维分割结果'); self.waiting.show()
        self.processing_changed.emit(True)
        worker = RadarProcessingWorker(self._input_path)
        worker.progress.connect(self._progress)
        worker.result.connect(self._processing_result)
        self._progress(0, '正在启动雷达算法…')
        self._start_worker(worker)

    @Slot(int, str)
    def _progress(self, value, message):
        self.progress_bar.setValue(value); self.progress_bar.setFormat(message + '  %p%')
        self.status_changed.emit(message)

    @Slot(dict)
    def _processing_result(self, result):
        self.processing = False; self.run_button.setEnabled(bool(self._input_path)); self.run_button.setText('重新处理')
        self.raw_button.setEnabled(bool(self._input_path))
        self.processing_changed.emit(False)
        self.set_result(result)
        self._progress(100, '处理完成' if result.get('success') else '处理未完成，详见右侧结果')
        self.result_ready.emit(result)

    def set_result(self, result):
        result = dict(result or {})
        signature = (result.get('result_json_path'), result.get('segmented_cloud_path'), result.get('message'))
        if signature == self._result_sig or not result:
            return
        if result.get('pcd_path') and self._input_path and Path(result['pcd_path']).resolve() != Path(self._input_path).resolve():
            return
        self._result_sig = signature; self._result = result
        path = result.get('segmented_cloud_path')
        if path:
            self._load_cloud(str(path))

    def has_running_threads(self):
        return any(thread.isRunning() for thread, _ in self._threads)

    def closeEvent(self, event):
        if self.has_running_threads():
            event.ignore(); return
        self.view.shutdown()
        super().closeEvent(event)
