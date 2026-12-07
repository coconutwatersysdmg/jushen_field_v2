"""Native lidar workspace with independent automatic and ephemeral demo previews."""
from __future__ import annotations

from pathlib import Path
import traceback
import numpy as np
from PySide6.QtCore import QObject, QThread, Qt, Signal, Slot
from PySide6.QtWidgets import (
    QButtonGroup, QCheckBox, QFileDialog, QHBoxLayout, QLabel,
    QProgressBar, QPushButton, QSpinBox, QStackedWidget,
    QVBoxLayout, QWidget,
)
from lidar_cloud_view import LABEL_COLORS, LABEL_NAMES, LidarCloudView


class CloudLoader(QObject):
    loaded = Signal(str, str, object, object)
    failed = Signal(str, str, str)
    finished = Signal()

    def __init__(self, path, *, mode='automatic'):
        super().__init__()
        self.path, self.mode = path, mode

    @Slot()
    def run(self):
        try:
            if Path(self.path).suffix.lower() != '.txt':
                raise ValueError('分割预览需要 TXT 点云结果')
            data = np.loadtxt(self.path, ndmin=2)
            if data.shape[1] != 4:
                raise ValueError('最终分割点云必须包含 XYZ 和逐点标签')
            xyz, labels = data[:, :3], data[:, 3].astype(np.int32)
            self.loaded.emit(self.mode, self.path, xyz, labels)
        except Exception as exc:
            self.failed.emit(self.mode, self.path, f'{type(exc).__name__}: {exc}')
        finally:
            self.finished.emit()


class RadarProcessingWorker(QObject):
    """Standalone fallback follows the temporary, no-save demo contract."""
    progress = Signal(int, str)
    result = Signal(dict)
    finished = Signal()

    def __init__(self, path):
        super().__init__()
        self.path = path

    @Slot()
    def run(self):
        try:
            from services.lidar_runtime import get_lidar_runtime
            output = get_lidar_runtime().process_demo_file(self.path, progress=self.progress.emit)
            self.result.emit(output)
        except Exception as exc:
            self.result.emit(dict(success=False, input_source='manual', pcd_path=self.path,
                message=f'演示失败：{type(exc).__name__}: {exc}', traceback=traceback.format_exc()))
        finally:
            self.finished.emit()


class SourcePreview(QWidget):
    """Each source owns its cloud, camera, file, status and progress widgets."""
    def __init__(self, mode, parent=None):
        super().__init__(parent)
        self.mode = mode
        self.input_path = ''
        self.result = {}
        self.result_sig = None
        self.segmented = None
        self.processing = False
        self.view_name = '立体'
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        self.info = QLabel('实时自动 · 等待现场新点云' if mode == 'automatic' else '手动演示 · 选择 PCD 后演示，不保存结果')
        self.info.setObjectName('mutedLabel')
        self.info.setWordWrap(True)
        layout.addWidget(self.info)
        self.preview_stack = QStackedWidget()
        self.waiting = QLabel('等待新点云\n文件就绪后自动计算' if mode == 'automatic'
            else '选择 PCD 并演示\n演示结果仅保留在当前页面')
        self.waiting.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.waiting.setWordWrap(True)
        self.waiting.setObjectName('cloudPlaceholder')
        self.view = LidarCloudView(self)
        self.preview_stack.addWidget(self.waiting)
        self.preview_stack.addWidget(self.view)
        layout.addWidget(self.preview_stack, 1)
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        self.progress_bar.setFormat('等待自动点云' if mode == 'automatic' else '演示不写入数据库或结果文件')
        layout.addWidget(self.progress_bar)


class LidarWorkspace(QWidget):
    result_ready = Signal(dict)
    status_changed = Signal(str)
    processing_changed = Signal(bool)
    source_changed = Signal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._loading = set()
        self._threads = []
        self.auto_mode = True
        self.submit_processing = None
        from config import RADAR_PCD_DIR
        self._pcd_folder = Path(RADAR_PCD_DIR)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        source_bar = QHBoxLayout()
        source_bar.setSpacing(10)
        self.auto_radio = QPushButton('实时自动')
        self.manual_radio = QPushButton('手动演示')
        for button in (self.auto_radio,self.manual_radio):
            button.setCheckable(True)
            button.setObjectName('sourceMode')
            button.setMinimumWidth(98)
        self.source_group = QButtonGroup(self)
        self.source_group.addButton(self.auto_radio)
        self.source_group.addButton(self.manual_radio)
        self.auto_radio.setChecked(True)
        self.choose_button = QPushButton('选择PCD并演示')
        self.choose_button.setObjectName('primary')
        self.choose_button.setToolTip('选择一个 PCD 进行演示；不保存到数据库或结果文件')
        source_bar.addWidget(self.auto_radio)
        source_bar.addWidget(self.manual_radio)
        source_bar.addStretch(1)
        source_bar.addWidget(self.choose_button)
        layout.addLayout(source_bar)
        views = QHBoxLayout()
        views.setSpacing(5)
        views.addWidget(QLabel('视角'))
        self.view_group = QButtonGroup(self)
        self.view_buttons = {}
        for key,title in (('立体','立体'),('顶视','俯视'),('底视','仰视'),('前视','前视'),('后视','后视'),('左视','左视'),('右视','右视')):
            button = QPushButton(title)
            button.setObjectName('viewPreset')
            button.setCheckable(True)
            self.view_group.addButton(button)
            self.view_buttons[key] = button
            button.clicked.connect(lambda checked=False,key=key:self.select_view(key))
            views.addWidget(button)
        self.view_buttons['立体'].setChecked(True)
        views.addStretch(1)
        layout.addLayout(views)
        tools = QHBoxLayout()
        tools.setSpacing(8)
        tools.addWidget(QLabel('点大小'))
        self.point_size = QSpinBox()
        self.point_size.setRange(1, 8)
        self.point_size.setValue(2)
        self.point_size.setMaximumWidth(64)
        self.point_size.valueChanged.connect(lambda value: self.view.set_point_size(value))
        tools.addWidget(self.point_size)
        self.label_checks = []
        for key, (name, color) in enumerate(zip(('底盘', '车头', '高板', '低板', '连接'), LABEL_COLORS)):
            check = QCheckBox(name)
            check.setToolTip(LABEL_NAMES[key])
            check.setChecked(True)
            check.setStyleSheet(f'QCheckBox {{ color: {color}; }}')
            check.toggled.connect(lambda visible, key=key: self.view.set_label_visible(key, visible))
            tools.addWidget(check)
            self.label_checks.append(check)
        self.corner_check = QCheckBox('角点')
        self.corner_check.setChecked(True)
        self.corner_check.toggled.connect(lambda visible: self.view.set_corners_visible(visible))
        tools.addWidget(self.corner_check)
        tools.addStretch(1)
        layout.addLayout(tools)
        self.source_stack = QStackedWidget()
        self._pages = {mode: SourcePreview(mode, self) for mode in ('automatic', 'manual')}
        for page in self._pages.values():
            self.source_stack.addWidget(page)
        layout.addWidget(self.source_stack, 1)
        self.auto_radio.toggled.connect(lambda selected: self.set_auto_mode(True) if selected else None)
        self.manual_radio.toggled.connect(lambda selected: self.set_auto_mode(False) if selected else None)
        self.choose_button.clicked.connect(self.choose_file)

    @property
    def _page(self): return self._pages['automatic' if self.auto_mode else 'manual']
    @property
    def view(self): return self._page.view
    @property
    def info(self): return self._page.info
    @property
    def waiting(self): return self._page.waiting
    @property
    def progress_bar(self): return self._page.progress_bar
    @property
    def _input_path(self): return self._page.input_path
    @property
    def _result(self): return self._page.result
    @property
    def processing(self): return self._pages['manual'].processing

    def set_auto_mode(self, enabled: bool):
        enabled = bool(enabled)
        changed = enabled != self.auto_mode
        self.auto_mode = enabled
        radio = self.auto_radio if enabled else self.manual_radio
        radio.blockSignals(True)
        radio.setChecked(True)
        radio.blockSignals(False)
        self.source_stack.setCurrentWidget(self._page)
        self._sync_controls()
        if changed:
            self.source_changed.emit(enabled)

    def _sync_controls(self):
        self.choose_button.setEnabled(not self.processing)
        self.view.set_point_size(self.point_size.value())
        button = self.view_buttons[self._page.view_name]
        button.setChecked(True)

    def select_view(self, name):
        self._page.view_name = name
        self.view.set_view(name)
        self.view_buttons[name].setChecked(True)

    def choose_file(self):
        if self.processing:
            return
        path, _ = QFileDialog.getOpenFileName(self, '选择演示用 PCD 点云', str(self._pcd_folder), '点云文件 (*.pcd *.PCD)')
        if not path:
            return
        self.set_auto_mode(False)
        self.set_input_path(path, force=True, mode='manual')
        self.start_processing()

    def _start_worker(self, worker):
        thread = QThread(self)
        worker.moveToThread(thread)
        thread.started.connect(worker.run)
        worker.finished.connect(thread.quit)
        worker.finished.connect(worker.deleteLater)
        pair = (thread, worker)
        self._threads.append(pair)
        def cleanup():
            if pair in self._threads:
                self._threads.remove(pair)
            thread.deleteLater()
        thread.finished.connect(cleanup)
        thread.start()

    def set_input_path(self, path, *, force=False, mode=None):
        page = self._pages[mode] if mode else self._page
        path = str(path or '')
        if path == page.input_path:
            return
        page.input_path = path
        page.segmented = None
        page.result, page.result_sig = {}, None
        page.view.clear_cloud()
        page.preview_stack.setCurrentWidget(page.waiting)
        page.waiting.setText('等待点云识别结果' if page.mode == 'automatic' else '选择 PCD 后开始演示')
        page.info.setText(f"{'自动点云' if page.mode == 'automatic' else '手动演示'} · {Path(path).name}" if path else
            ('实时自动 · 等待现场新点云' if page.mode == 'automatic' else '手动演示 · 选择 PCD 后演示，不保存结果'))
        self._sync_controls()

    def _load_cloud(self, path, *, mode=None):
        mode = mode or ('automatic' if self.auto_mode else 'manual')
        key = (mode, path)
        if key in self._loading:
            return
        self._loading.add(key)
        worker = CloudLoader(path, mode=mode)
        worker.loaded.connect(self._cloud_loaded)
        worker.failed.connect(self._cloud_failed)
        worker.finished.connect(lambda: self._loading.discard(key))
        self._start_worker(worker)

    @Slot(str, str, object, object)
    def _cloud_loaded(self, mode, path, xyz, labels):
        page = self._pages[mode]
        if labels is None or path != page.result.get('segmented_cloud_path'):
            return
        page.segmented = (xyz, labels)
        self._display_current(page)

    @Slot(str, str, str)
    def _cloud_failed(self, mode, path, message):
        page = self._pages[mode]
        if path != page.result.get('segmented_cloud_path'):
            return
        page.info.setText('点云读取失败：' + message)
        self.status_changed.emit('点云读取失败：' + message)
        self._sync_controls()

    def _display_current(self, page=None):
        page = page or self._page
        cloud = page.segmented
        if cloud is None or cloud[1] is None:
            return
        xyz, labels = cloud
        page.view.set_cloud(xyz, labels)
        if hasattr(page.view,'set_result_metadata'):
            page.view.set_result_metadata(page.result)
        page.view.set_view(page.view_name)
        for key, check in enumerate(self.label_checks):
            page.view.set_label_visible(key, check.isChecked())
        page.view.set_point_size(self.point_size.value())
        if labels is not None:
            page.view.show_corners(page.result.get('boards') or [])
            page.view.set_corners_visible(self.corner_check.isChecked())
        page.preview_stack.setCurrentWidget(page.view)
        kind = '分割结果'
        page.info.setText(f'{kind} · {Path(page.input_path).name} · {len(xyz):,} 点' +
            (' · 仅本次演示' if page.mode == 'manual' else ''))
        self._sync_controls()

    @Slot()
    def start_processing(self):
        page = self._pages['manual']
        if page.processing or not page.input_path:
            return
        page.processing = True
        page.info.setText(f'演示计算中 · {Path(page.input_path).name} · 自动任务到达时优先处理')
        page.waiting.setText('演示计算中…\n完成后显示三维分割点云，不保存结果')
        if page.segmented is None:
            page.preview_stack.setCurrentWidget(page.waiting)
        self.processing_changed.emit(True)
        self._sync_controls()
        self.set_source_progress('manual', page.input_path, 0, '演示已提交，等待计算')
        if callable(self.submit_processing):
            try:
                self.submit_processing(page.input_path)
            except Exception as exc:
                self._processing_result(dict(success=False, message=str(exc), pcd_path=page.input_path))
            return
        worker = RadarProcessingWorker(page.input_path)
        worker.progress.connect(self._manual_progress)
        worker.result.connect(self._processing_result)
        self._start_worker(worker)

    def set_source_progress(self, mode, path, value, message):
        page = self._pages[mode]
        if path != page.input_path:
            return
        page.progress_bar.setValue(max(0, min(100, value)))
        page.progress_bar.setFormat(message + '  %p%')
        page.info.setText(f'{Path(path).name} · {message}')
        self.status_changed.emit(message)

    @Slot(int, str)
    def _progress(self, value, message):
        self.set_source_progress('automatic' if self.auto_mode else 'manual', self._input_path, value, message)

    @Slot(int, str)
    def _manual_progress(self, value, message):
        self.set_source_progress('manual', self._pages['manual'].input_path, value, message)

    @Slot(dict)
    def _processing_result(self, result):
        page = self._pages['manual']
        page.processing = False
        result = dict(result or {})
        result.setdefault('input_source', 'manual')
        result.setdefault('pcd_path', page.input_path)
        self.set_result(result, mode='manual')
        self.processing_changed.emit(False)
        self._sync_controls()
        self.result_ready.emit(result)

    def set_result(self, result, *, mode=None):
        result = dict(result or {})
        if not result:
            return
        mode = mode or result.get('input_source') or ('automatic' if self.auto_mode else 'manual')
        page = self._pages[mode]
        path = result.get('pcd_path') or page.input_path
        if path and page.input_path != path:
            self.set_input_path(path, mode=mode)
        signature = (path, result.get('result_json_path'), result.get('segmented_cloud_path'),
                     result.get('processing_status'), result.get('message'), id(result.get('_demo_cloud')))
        if signature == page.result_sig:
            return
        page.result_sig, page.result = signature, result
        if result.get('cancelled'):
            message = result.get('message') or '自动任务优先，演示已中断；可重新选择 PCD 演示'
            page.progress_bar.setFormat('演示已中断 · 可重新选择 PCD')
            page.info.setText(message)
            page.waiting.setText(message)
            self.status_changed.emit(message)
            return
        cloud = result.get('_demo_cloud')
        if cloud is not None:
            page.segmented = cloud
            self._display_current(page)
        elif result.get('segmented_cloud_path'):
            self._load_cloud(str(result['segmented_cloud_path']), mode=mode)
        state = result.get('processing_status')
        if state in ('queued', 'running'):
            message = '自动点云已到达，等待处理' if state == 'queued' and mode == 'automatic' else result.get('message') or '等待处理'
            page.progress_bar.setValue(0)
            page.progress_bar.setFormat(message)
            page.waiting.setText(message)
            page.info.setText(f'{Path(path).name} · {message}')
        elif result.get('success'):
            page.progress_bar.setValue(100)
            page.progress_bar.setFormat('演示完成 · 结果未保存' if mode == 'manual' else '自动处理完成')
        else:
            message = result.get('message') or '处理未完成，详见右侧说明'
            page.info.setText(message)
            page.waiting.setText(message)
            page.progress_bar.setFormat('演示未完成' if mode == 'manual' else '自动处理未完成')
        self._sync_controls()

    def has_running_threads(self):
        return any(thread.isRunning() for thread, _ in self._threads)

    def shutdown(self):
        for page in self._pages.values():
            page.view.shutdown()

    def closeEvent(self, event):
        if self.has_running_threads():
            event.ignore()
            return
        self.shutdown()
        super().closeEvent(event)
