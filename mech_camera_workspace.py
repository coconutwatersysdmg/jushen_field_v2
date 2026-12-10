"""Two linked Mech-Mind photo stages, ordered from the truck front, right first."""
from pathlib import Path
import uuid,json

from math import isfinite
from PySide6.QtCore import QObject, Qt, Signal, Slot, QSize, QRectF, QEvent, QTimer
from PySide6.QtGui import QImage, QColor, QPainter, QFontMetricsF
from PySide6.QtWidgets import (QFrame, QGridLayout, QLabel,
    QScrollArea, QVBoxLayout, QHBoxLayout, QPushButton, QComboBox, QWidget)

from services.camera_pose_runtime import image_signature
from services.hik_image_preview import CameraImagePreview, read_mech_preview
from services.hole_full_detector import WEIGHTS as PICK_WEIGHTS, configured_model_name
from services.pallet_positions import pallet_number,pallet_slot,pallet_position,monitoring_edge


# A set of fork events can be displayed before the PLC confirms its vehicle.
# It is never a database run_id.
_AWAITING_RADAR = object()


class PalletPhotoCard(QFrame):
    selected=Signal(int)

    def __init__(self,number,image_view_factory,parent=None):
        super().__init__(parent)
        self.number=number;self.setObjectName('palletPhotoCard');self.setMinimumWidth(140)
        self.setFixedHeight(220)
        layout=QVBoxLayout(self);layout.setContentsMargins(0,0,0,0);layout.setSpacing(0)
        self.setAccessibleName(pallet_position(number))
        self.image=image_view_factory();self.image.max_image_size=None;self.image.caption_space=0
        self.preview_key = None
        self.original_image = QImage()
        self.preview_error = ''
        self.image.selected.connect(lambda:self.selected.emit(self.number));layout.addWidget(self.image,1)
        self.state=QLabel('',self);self.state.hide()
        self.transfer = QLabel(self)
        self.transfer.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.transfer.setWordWrap(True)
        self.transfer.setObjectName('mutedLabel')
        self.transfer.hide()
        layout.addWidget(self.transfer)
        self.set_selected(False)

    def set_selected(self,selected):
        color='#6f94b0' if selected else '#d8e1e8'
        self.setStyleSheet(f'QFrame#palletPhotoCard {{background:transparent;border:1px solid {color};border-radius:5px;}}')

    def clear(self):
        self.preview_key = None
        self.original_image = QImage()
        self.preview_error = ''
        self.image.set_image(QImage());self.image.source_path=None;self.image.source_signature=None;self.state.setText('');self.state.setToolTip('')
        self.set_transfer('', '')

    def set_transfer(self, status, reason):
        self.transfer.setText(f'{status} · {reason}' if reason else status)
        self.transfer.setToolTip(reason or status)
        self.transfer.setVisible(bool(status))


class PalletStagePage(QWidget):
    selected=Signal(int)
    previewRequested=Signal()
    previewEnded=Signal()
    simulationRequested=Signal()

    def __init__(self,image_view_factory,parent=None):
        super().__init__(parent);self.cards={};self._image_view_factory=image_view_factory
        layout=QVBoxLayout(self);layout.setContentsMargins(4,4,4,0);layout.setSpacing(2)
        actions=QHBoxLayout()
        self.notice=QLabel('从车头向车尾 · 先右后左');self.notice.setObjectName('mutedLabel');self.notice.setWordWrap(True)
        actions.addWidget(self.notice,1)
        self.actions = actions
        self.preview_button=QPushButton('预览现场样本');self.preview_button.clicked.connect(self.previewRequested)
        self.simulation_button=QPushButton('模拟10排流程');self.simulation_button.setObjectName('primary')
        self.simulation_button.clicked.connect(self.simulationRequested)
        self.pause_button=QPushButton('暂停模拟');self.pause_button.hide()
        self.live_button=QPushButton('返回实时数据');self.live_button.hide();self.live_button.clicked.connect(self.previewEnded)
        actions.addWidget(self.simulation_button);actions.addWidget(self.pause_button)
        actions.addWidget(self.preview_button);actions.addWidget(self.live_button);layout.addLayout(actions)
        algorithm_row=QHBoxLayout()
        self.model_label=QLabel();self.model_label.setObjectName('mutedLabel');algorithm_row.addWidget(self.model_label)
        self.material=QComboBox()
        for text,value in (('自动复核','auto'),('木质','wood'),('白色塑料','white'),('黑色塑料','black')):self.material.addItem(text,value)
        self.material.hide()
        self.run_button=QPushButton('运行本页样本算法');self.run_button.setObjectName('primary');self.run_button.hide()
        algorithm_row.addStretch();algorithm_row.addWidget(self.run_button);layout.addLayout(algorithm_row)
        header=QGridLayout();header.setContentsMargins(0,2,12,2);header.setSpacing(2)
        header.setColumnStretch(0,0);header.setColumnStretch(1,1);header.setColumnStretch(2,1)
        for column,text in enumerate(('排数','左侧','右侧')):
            label=QLabel(text);label.setObjectName('mutedLabel');label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            if column==0:label.setMinimumWidth(46)
            header.addWidget(label,0,column)
        layout.addLayout(header)
        self.scroll=QScrollArea();self.scroll.setWidgetResizable(True);self.scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.scroll.viewport().installEventFilter(self)
        self.body=QWidget();self.grid=QGridLayout(self.body);self.grid.setContentsMargins(0,0,0,0)
        self.grid.setHorizontalSpacing(2);self.grid.setVerticalSpacing(0)
        self.grid.setColumnStretch(0,0);self.grid.setColumnStretch(1,1);self.grid.setColumnStretch(2,1)
        self.row_labels={}
        self.grid.setAlignment(Qt.AlignmentFlag.AlignTop)
        self.scroll.setWidget(self.body);layout.addWidget(self.scroll,1)

    def eventFilter(self,watched,event):
        if watched is self.scroll.viewport() and event.type()==QEvent.Type.Resize:self._fit_rows()
        return super().eventFilter(watched,event)

    def _fit_rows(self):
        height=max(120,self.scroll.viewport().height()//3)
        for card in self.cards.values():card.setFixedHeight(height)

    def set_count(self,count):
        row_count=(count+1)//2
        for row in list(self.row_labels):
            if row>=row_count:
                label=self.row_labels.pop(row);self.grid.removeWidget(label);label.deleteLater()
        for row in range(row_count):
            if row not in self.row_labels:
                label=QLabel(f'第 {row+1} 排');label.setAlignment(Qt.AlignmentFlag.AlignCenter)
                label.setObjectName('mutedLabel');label.setMinimumWidth(46)
                self.row_labels[row]=label;self.grid.addWidget(label,row,0)
        for number in list(self.cards):
            if number>count:
                card=self.cards.pop(number);self.grid.removeWidget(card);card.hide();card.deleteLater()
        for number in range(1,count+1):
            if number not in self.cards:
                card=PalletPhotoCard(number,self._image_view_factory)
                card.selected.connect(self.selected);self.cards[number]=card
                row,column=pallet_slot(number);self.grid.addWidget(card,row,column+1)
        self._fit_rows()


class MechCameraWorkspace(QObject):
    selectionChanged=Signal(str,dict)
    phaseChanged=Signal(str)
    previewRequested=Signal()
    simulationRequested=Signal()
    manualCaptureRequested = Signal(str, int, int)

    def __init__(self,processor,image_view_factory,parent=None,*,submit_job=None):
        super().__init__(parent);self.processor=processor
        self._scope=object();self._records={};self._jobs={};self._results={};self._received=set();self._selected_round=1
        self._phase='pick'
        self._preview_rows=None;self._preview_source=None;self._live_sync=([],None,3)
        self._preview_epoch=None
        self._preview_inference=set()
        self._preview_generation={'pick':0,'place':0}
        self._simulation_events=None;self._simulation_index=0;self._simulation_waiting=None;self._simulation_paused=False
        self.submit_job = submit_job or processor.submit
        self._pick_images = CameraImagePreview(self, read_mech_preview)
        self._pick_images.ready.connect(self._on_pick_preview)
        self._pick_images.failed.connect(self._on_pick_preview_failed)
        self.field_mode = False
        self.manual_capture_enabled = False
        self._simulation_timer=QTimer(self);self._simulation_timer.setSingleShot(True);self._simulation_timer.setInterval(700)
        self._simulation_timer.timeout.connect(self.advance_simulation)
        self.pages={}
        for phase,title in (('pick','托盘插孔识别'),('place','货物动态监测')):
            page=PalletStagePage(image_view_factory);page.selected.connect(self.select_round)
            if phase == 'place':
                self.observation_button = QPushButton('登记人工监测')
                page.actions.insertWidget(1, self.observation_button)
                self.manual_capture_bar = QWidget()
                controls = QHBoxLayout(self.manual_capture_bar)
                controls.setContentsMargins(0, 0, 0, 0)
                self.arm_manual_button = QPushButton('准备拍动态监测照片')
                self.cancel_manual_button = QPushButton('取消本次拍摄')
                self.arm_manual_button.clicked.connect(lambda: self._manual_action('arm'))
                self.cancel_manual_button.clicked.connect(lambda: self._manual_action('cancel'))
                self.manual_guidance = QLabel()
                self.manual_guidance.setWordWrap(True)
                controls.addWidget(self.arm_manual_button)
                controls.addWidget(self.cancel_manual_button)
                controls.addWidget(self.manual_guidance, 1)
                page.layout().insertWidget(1, self.manual_capture_bar)
                self.manual_capture_bar.hide()
            page.previewRequested.connect(self.previewRequested);page.previewEnded.connect(self.end_preview)
            page.simulationRequested.connect(self.simulationRequested);page.pause_button.clicked.connect(self.toggle_simulation_pause)
            self.pages[phase]=page
            page.model_label.setText(f'配置模型：{configured_model_name()}' if phase=='pick' else '识别模型：direct.pt · 横向估算(mm)')
            if phase == 'pick':
                page.model_label.setToolTip(str(PICK_WEIGHTS))
            page.run_button.clicked.connect(lambda checked=False,p=phase:self.run_preview_algorithm(p))
            page.material.currentIndexChanged.connect(lambda index,p=phase:self._material_changed(p))

    @property
    def preview_active(self):return self._preview_rows is not None

    @property
    def simulation_complete(self):
        return self._simulation_events is not None and self._simulation_index==len(self._simulation_events) and self._simulation_waiting is None

    def _begin_preview(self,source):
        self._simulation_timer.stop();self._simulation_events=None;self._simulation_waiting=None;self._simulation_paused=False
        if hasattr(self.processor,'cancel_mech_waiting'):self.processor.cancel_mech_waiting(preview_only=True)
        self._preview_source=str(Path(source).resolve());self._preview_rows=[];self._preview_epoch=uuid.uuid4().hex
        self._preview_inference=set()

    @staticmethod
    def _sample_row(number,sample,phases):
        row=dict(pallet_id=number,run_id=None,round_no=number,_sample_preview=True,sample_bundle=sample)
        for phase in phases:
            row[phase+'_photo_path']=sample['photo_path'];row[phase+'_captured_at']=sample.get('captured_at')
            pose=sample.get('capture_xyzr_mm_deg') or [None]*4
            row.update({f'{phase}_capture_{axis}':v for axis,v in zip('xyzr',pose)})
        return row

    def show_preview(self,samples,*,source):
        if not samples:raise ValueError('现场样本目录为空')
        self._begin_preview(source)
        for number,sample in enumerate(samples,1):
            self._preview_rows.append(self._sample_row(number,sample,self.pages))
        self.sync(*self._live_sync[:2],default_count=self._live_sync[2])

    def start_simulation(self,samples,*,source):
        if not samples:raise ValueError('模拟样本目录为空')
        self._begin_preview(source)
        self._preview_inference=set(self.pages)
        self._simulation_events=[(phase,number,sample) for number,sample in enumerate(samples[:20],1) for phase in ('pick','place')]
        self._simulation_index=0
        self.advance_simulation()

    def advance_simulation(self):
        if self._simulation_events is None or self._simulation_paused or self._simulation_waiting is not None:return
        if self._simulation_index>=len(self._simulation_events):self._update_simulation_controls();return
        phase,number,sample=self._simulation_events[self._simulation_index]
        self._simulation_index+=1;self._simulation_waiting=(phase,number)
        fields=self._sample_row(number,sample,(phase,))
        row=next((r for r in self._preview_rows if r['round_no']==number),None)
        if row is None:self._preview_rows.append(fields)
        else:row.update(fields)
        self.sync(*self._live_sync[:2],default_count=self._live_sync[2])
        # Arrivals update their own cards and jobs without moving the user's
        # selected phase, row, or scroll position.
        # Missing/invalid files must not stall the remaining simulated arrivals.
        if (phase,number) not in self._jobs:self._finish_simulation_event((phase,number))

    def toggle_simulation_pause(self):
        if self._simulation_events is None or self.simulation_complete:return
        self._simulation_paused=not self._simulation_paused
        self._simulation_timer.stop()
        if not self._simulation_paused and self._simulation_waiting is None:self._simulation_timer.start()
        self._update_simulation_controls()

    def _finish_simulation_event(self,key):
        if self._simulation_events is None or self._simulation_waiting!=key:return
        self._simulation_waiting=None
        if not self._simulation_paused and not self.simulation_complete:self._simulation_timer.start()
        self._update_simulation_controls()

    def _update_simulation_controls(self):
        for page in self.pages.values():
            active=self._simulation_events is not None
            page.pause_button.setVisible(active and not self.simulation_complete)
            page.pause_button.setText('继续模拟' if self._simulation_paused else '暂停模拟')
            page.run_button.setVisible(self.preview_active and (not active or self.simulation_complete))
            page.material.setEnabled(not active or self.simulation_complete)
            if active:
                phase,number,_=self._simulation_events[max(0,self._simulation_index-1)]
                state='完成' if self.simulation_complete else '已暂停' if self._simulation_paused else '模拟'
                page.notice.setText(f'{state} {self._simulation_index}/{len(self._simulation_events)} · {pallet_position(number)} · '+('插孔识别' if phase=='pick' else '动态监测'))

    def end_preview(self):
        if not self.preview_active:return
        self._simulation_timer.stop();self._simulation_events=None;self._simulation_waiting=None
        if hasattr(self.processor,'cancel_mech_waiting'):self.processor.cancel_mech_waiting(preview_only=True)
        self._preview_rows=None;self._preview_source=None
        self._preview_inference=set()
        self.sync(*self._live_sync[:2],default_count=self._live_sync[2])

    @property
    def phase(self):return self._phase

    @property
    def current_record(self):
        record = {} if self.awaiting_radar and self.phase == 'place' else dict(self._records.get(self._selected_round, {}))
        record.update(camera_kind=self.phase,round_no=self._selected_round,
                      photo_path=record.get(self.phase+'_photo_path') or '')
        return record

    @property
    def current_path(self):return self.current_record['photo_path']

    @property
    def awaiting_radar(self):
        return self._scope is _AWAITING_RADAR

    @property
    def current_output(self):
        from services.mech_field_samples import capture_context_signature
        output=self._results.get((self.phase,self._selected_round),{})
        record=self._records.get(self._selected_round,{})
        try:
            if output:
                job=output['job']
                if image_signature(job['path'])!=job['signature']:return {}
                if job.get('context_signature')!=capture_context_signature(record,self.phase):return {}
                if job.get('run_algorithm') and hasattr(self.processor,'mech_model_signature'):
                    expected=self.processor.mech_model_signature(self.phase,self.pages[self.phase].material.currentData())
                    if job.get('model_signature')!=expected:return {}
                return output
            if not self.preview_active:
                from services.mech_capture_store import saved_prediction
                expected=self.processor.mech_model_signature(self.phase,self.pages[self.phase].material.currentData()) if hasattr(self.processor,'mech_model_signature') else None
                return saved_prediction(record,self.phase,expected_model=expected)
        except (OSError,ValueError,KeyError):return {}
        return {}

    def set_phase(self,phase):
        if phase not in self.pages:raise ValueError('拍照阶段必须为 pick/place')
        if phase==self._phase:return
        scroll=self.pages[self._phase].scroll.verticalScrollBar().value()
        self._phase=phase;self.pages[phase].scroll.verticalScrollBar().setValue(scroll)
        self.phaseChanged.emit(phase);self._emit_selection()

    def shutdown(self):
        self._simulation_timer.stop();self._simulation_events=None;self._simulation_waiting=None
        self._pick_images.shutdown()
        for page in self.pages.values():page.close()

    def _emit_selection(self):self.selectionChanged.emit(self.current_path,self.current_record)

    def run_preview_algorithm(self,phase=None):
        if not self.preview_active:return
        if self._simulation_events is not None and not self.simulation_complete:return
        phase=phase or self.phase
        if hasattr(self.processor,'cancel_mech_waiting'):self.processor.cancel_mech_waiting(preview_only=True,phase=phase)
        self._preview_generation[phase]+=1
        self._preview_inference.add(phase)
        self.sync(*self._live_sync[:2],default_count=self._live_sync[2])

    def _material_changed(self,phase):
        if self.preview_active:self._preview_inference.discard(phase)
        self.sync(*self._live_sync[:2],default_count=self._live_sync[2])

    def select_round(self,number,*,ensure_visible=False):
        if number not in self.pages[self.phase].cards:return
        self._selected_round=number
        for page in self.pages.values():
            for key,card in page.cards.items():card.set_selected(key==number)
        if ensure_visible:
            page=self.pages[self.phase];page.scroll.ensureWidgetVisible(page.cards[number],10,10)
        self._update_manual_controls()
        self._emit_selection()

    def _manual_action(self, action):
        if (self.manual_capture_enabled and self.field_mode and not self.preview_active
                and self.phase == 'place' and isinstance(self._scope, int)):
            self.manualCaptureRequested.emit(action, self._scope, self._selected_round)

    def _update_manual_controls(self):
        live = self.manual_capture_enabled and self.field_mode and not self.preview_active
        self.manual_capture_bar.setVisible(live)
        if not self.manual_capture_enabled:
            return
        record = self._records.get(self._selected_round, {})
        state = record.get('_manual_capture_state')
        another = next((n for n, r in self._records.items() if n != self._selected_round
                        and r.get('_manual_capture_state') in ('preflight', 'armed')), None)
        truck = isinstance(self._scope, int) and live
        saved = bool(record.get('manual_recorded_at') or state == 'complete')
        self.arm_manual_button.setEnabled(truck and not saved and another is None
                                          and state in (None, '', 'cancelled', 'review'))
        self.cancel_manual_button.setEnabled(truck and state in ('preflight', 'armed'))
        transferable = state != 'available' or bool(record.get('_manual_capture_path'))
        self.observation_button.setEnabled(not self.awaiting_radar and not self.preview_active and not saved and transferable
                                           and state not in ('preflight', 'armed', 'preview'))
        if not live:
            return
        instructions = {
            'preflight': '等待目录清点完成后再拍',
            'armed': '可以手动拍摄本托盘的动态监测照片',
            'preview': '已为本托留图，正在拷贝',
            'available': '照片已到，点击“登记人工监测”填写记录',
            'review': '待核对 · ' + (record.get('_manual_capture_reason') or '照片归属未确认'),
            'cancelled': '本次拍摄已取消',
        }
        if not truck:
            message = '等待 PLC 确认车次'
        elif saved:
            message = '人工监测已登记'
        elif another is not None and state not in instructions:
            message = f'第 {another} 托正在准备或等待拍摄'
        else:
            message = instructions.get(state, '拍摄前请点“准备拍动态监测照片”')
        prefix = f'第 {self._selected_round} 托 · ' if truck else ''
        self.manual_guidance.setText(prefix + message)

    def receive_image(self,path):self._received.add(str(Path(path).resolve()))

    def select_path(self,path):
        target=Path(path).resolve();matches=[]
        for number,record in self._records.items():
            for phase in self.pages:
                if record.get(phase+'_photo_path') and Path(record[phase+'_photo_path']).resolve()==target:
                    matches.append((phase,number))
        if len(matches)!=1:return False
        phase,number=matches[0];self.set_phase(phase);self.select_round(number,ensure_visible=True);return True

    def reset_live_scope(self):
        self._pick_images.clear()
        self._live_sync = ([], None, 1)
        self._scope = None
        self._records.clear()
        self._jobs.clear()
        self._results.clear()
        self._received.clear()
        self._selected_round = 1
        self.end_preview()
        self._update_manual_controls()
        for page in self.pages.values():
            for card in page.cards.values():
                card.clear()

    def build_job(self,record,phase,path,signature,scope,number,*,run_algorithm,generation=0,previous=None):
        material=self.pages[phase].material.currentData()
        model_signature=(self.processor.mech_model_signature(phase,material)
            if run_algorithm and hasattr(self.processor,'mech_model_signature') else None)
        from services.mech_field_samples import capture_context_signature
        context=capture_context_signature(record,phase)
        identity=(scope,record.get('pallet_id'),record.get('_pick_event_key'),number,phase,str(path),signature,
                  run_algorithm,material,model_signature,context,generation)
        if previous and previous['identity'] == identity:
            return previous
        job=dict(device='mech',phase=phase,round_no=number,run_id=scope,path=str(path),
            signature=signature,identity=identity,token=uuid.uuid4().hex,record=dict(record,camera_kind=phase,photo_path=str(path)),
            run_algorithm=run_algorithm,material=material,model_signature=model_signature,context_signature=context)
        job['focus_edge']=monitoring_edge(number) if phase=='place' else None
        if record.get(phase+'_algorithm_image_signature')==signature and record.get(phase+'_algorithm_model_signature')==model_signature:
            try:
                saved_result=json.loads(record.get(phase+'_algorithm_result_json') or '{}')
                if saved_result.get('prediction'):job['cached_prediction']=saved_result['prediction']
            except (ValueError,TypeError):pass
        return job

    def _prepare_pick_preview(self, card, record, path, signature, prior):
        owner = record.get('_pick_event_key') or (record.get('run_id'), record.get('pallet_id'), card.number)
        key = (owner, str(path), signature)
        if card.preview_key == key:
            return
        old_key, original = prior or (card.preview_key, card.original_image)
        reusable = False
        if old_key and old_key[0] == owner and not original.isNull():
            try:
                # Archiving a claimed RGB preserves its name, size and capture-file mtime.
                reusable = old_key[2] == signature or (
                    record.get('_pick_event_key') and Path(old_key[1]).name.casefold() == path.name.casefold()
                    and image_signature(old_key[1], file_stat=path.stat()) == old_key[2])
            except OSError:
                pass
        if not reusable:
            card.clear()
        card.preview_key = key
        card.preview_error = ''
        card.image.source_path = str(path)
        card.image.source_signature = signature
        if reusable:
            card.original_image = original
            card.image.set_image(original)
        else:
            self._pick_images.submit(str(card.number), key, path, signature)

    @Slot(str, object, QImage)
    def _on_pick_preview(self, name, key, image):
        number = int(name)
        card = self.pages['pick'].cards.get(number)
        if not card or card.preview_key != key:
            return
        try:
            if image_signature(key[1]) != key[2]:
                return
        except OSError:
            return
        card.original_image = image
        card.preview_error = ''
        # A fast detector can finish before the original preview arrives.
        if card.image.image.isNull():
            card.image.set_image(image)

    @Slot(str, object, str)
    def _on_pick_preview_failed(self, name, key, reason):
        card = self.pages['pick'].cards.get(int(name))
        if card and card.preview_key == key and card.image.image.isNull():
            card.preview_error = reason
            card.set_transfer('原图读取失败', reason)

    def sync(self,rows,scope,*,default_count=3):
        self.pages['pick'].model_label.setText(f'配置模型：{configured_model_name()}')
        old_live_scope=self._live_sync[1]
        if not self.field_mode and old_live_scope is not None and old_live_scope!=scope and hasattr(self.processor,'cancel_mech_waiting'):
            self.processor.cancel_mech_waiting(scope=old_live_scope)
        self._live_sync=(rows,scope,default_count)
        if self.preview_active:rows=self._preview_rows;scope=('sample_preview',self._preview_source,self._preview_epoch)
        elif self.field_mode and scope is None:
            rows = [r for r in rows if r.get('_pick_pending_vehicle') and r.get('_pick_event_key')]
            if rows:
                scope = _AWAITING_RADAR
        selected_event = None
        pending_images = {}
        if scope!=self._scope:
            if self.awaiting_radar and isinstance(scope, int):
                selected_event = self._records.get(self._selected_round, {}).get('_pick_event_key')
                for number, record in self._records.items():
                    card = self.pages['pick'].cards[number]
                    if card.preview_key and not card.original_image.isNull():
                        pending_images[record['_pick_event_key']] = (card.preview_key, card.original_image)
            self._pick_images.clear()
            if not self.field_mode and self._scope!=self._live_sync[1] and hasattr(self.processor,'cancel_mech_waiting'):
                self.processor.cancel_mech_waiting(scope=self._scope)
            self._scope=scope;self._records={};self._jobs={};self._results={};self._selected_round=1
            for page in self.pages.values():
                for card in page.cards.values():card.clear()
        records={}
        for row in sorted(rows,key=lambda r:r.get('pallet_id') or 0):
            number=pallet_number(row.get('round_no'))
            if (self.preview_active or self.awaiting_radar
                    or (not row.get('_pick_pending_vehicle') and row.get('run_id')==scope)) and number is not None:
                record = dict(row)
                if selected_event and record.get('_pick_event_key') == selected_event:
                    self._selected_round = number
                if record.get('_manual_capture_state') == 'available' and not record.get('place_photo_path'):
                    record['place_photo_path'] = record.get('_manual_capture_path')
                    record['place_capture_meta_json'] = '{}'
                records[number] = record
        self._records=records
        count=max(24,pallet_number(default_count) or 1,max(records,default=0))
        for page in self.pages.values():page.set_count(count)
        if self._selected_round>count:self._selected_round=1
        known={str(Path(row[phase+'_photo_path']).resolve()) for row in rows for phase in self.pages if row.get(phase+'_photo_path')}
        self._received.difference_update(known)
        active=set()
        for number,record in records.items():
            for phase,page in self.pages.items():
                key=(phase,number);raw=record.get(phase+'_photo_path');card=page.cards[number]
                if self.awaiting_radar and phase != 'pick':
                    continue
                if not raw:continue
                path=Path(raw).resolve()
                if not path.is_file():
                    card.clear()
                    if self.field_mode and phase == 'pick':
                        card.preview_error = '本机未找到已登记的照片文件'
                    card.state.setToolTip('照片文件不存在')
                    continue
                try:
                    signature = image_signature(path)
                except OSError:
                    card.clear()
                    if self.field_mode and phase == 'pick':
                        card.preview_error = '本机照片暂时无法读取'
                    continue
                saved=record.get(phase+'_image_signature')
                if saved and saved!=signature:
                    card.clear()
                    if self.field_mode and phase == 'pick':
                        card.preview_error = '照片已更新，需核对采集记录'
                    card.state.setText('照片已更新，需核对采集记录')
                    continue
                active.add(key)
                live_pick = self.field_mode and not self.preview_active and phase == 'pick'
                if live_pick:
                    self._prepare_pick_preview(card, record, path, signature, pending_images.get(record.get('_pick_event_key')))
                run_algorithm=not self.preview_active or phase in self._preview_inference
                if self.field_mode and phase == 'place' and not self.preview_active:
                    # A manually attached observation photo only needs decoding.
                    run_algorithm = False
                if self.awaiting_radar or (phase == 'pick' and record.get('_pick_preview_only')):
                    run_algorithm = False
                try:
                    generation=self._preview_generation[phase] if self.preview_active else 0
                    job=self.build_job(record,phase,path,signature,None if self.awaiting_radar else scope,number,
                                       run_algorithm=run_algorithm,generation=generation,previous=self._jobs.get(key))
                except (ValueError,OSError,TypeError) as exc:
                    self._jobs.pop(key,None);self._results.pop(key,None)
                    if live_pick:
                        card.image.set_image(card.original_image)
                    else:
                        card.clear()
                    card.image.setToolTip(str(exc))
                    continue
                if self._jobs.get(key,{}).get('identity') == job['identity']:continue
                self._jobs[key]=job;self._results.pop(key,None)
                if live_pick:
                    card.image.set_image(card.original_image)
                else:
                    card.clear()
                card.state.setText('读取中')
                self.submit_job(job)
        for key in set(self._jobs)-active:
            self._jobs.pop(key,None);self._results.pop(key,None)
        for phase,page in self.pages.items():
            for number,card in page.cards.items():
                if (phase,number) not in active and not records.get(number,{}).get(phase+'_photo_path'):card.clear()
                if phase == 'pick':
                    record = records.get(number, {})
                    if card.preview_error and card.image.image.isNull():
                        card.set_transfer('原图读取失败', card.preview_error)
                    else:
                        card.set_transfer(record.get('_pick_transfer') or '', record.get('_pick_review_reason') or '')
            page.live_button.setVisible(self.preview_active)
            page.run_button.setVisible(self.preview_active)
            page.notice.setText('现场样本预览 · 临时排位，不保存' if self.preview_active else
                '已收到叉取信号，等待雷达确认流水号' if self.awaiting_radar and phase == 'pick' else
                '已收到图像，等待对应排位和拍照阶段' if self._received else '从车头向车尾 · 先右后左')
        self.select_round(self._selected_round)
        if self._simulation_waiting is not None and self._simulation_waiting not in self._jobs:
            self._finish_simulation_event(self._simulation_waiting)
        self._update_simulation_controls()

    def on_processed(self,payload,image):
        job=payload['job'];key=(job.get('phase'),job.get('round_no'))
        if self._jobs.get(key,{}).get('token')!=job.get('token'):return
        try:unchanged=image_signature(job['path'])==job['signature']
        except OSError:unchanged=False
        if not unchanged:
            self._jobs.pop(key,None);self._results.pop(key,None)
            card=self.pages[key[0]].cards[key[1]]
            card.clear()
            if self.field_mode and key[0] == 'pick':
                card.preview_error = '照片已更新，需核对采集记录'
                card.set_transfer('原图读取失败', card.preview_error)
            card.state.setText('照片已更新，需核对采集记录')
            self._finish_simulation_event(key)
            return
        from services.mech_field_samples import capture_context_signature
        try:context=capture_context_signature(self._records.get(key[1],{}),key[0])
        except (ValueError,OSError,TypeError):context=None
        if job.get('context_signature')!=context:
            self._jobs.pop(key,None);self._results.pop(key,None)
            card = self.pages[key[0]].cards[key[1]]
            if card.preview_key:
                card.image.set_image(card.original_image)
            else:
                card.clear()
            self._finish_simulation_event(key);return
        self._results[key]=payload
        card=self.pages[key[0]].cards[key[1]];card.image.source_path=job['path'];card.image.source_signature=job['signature']
        if card.preview_key and not job.get('run_algorithm') and not image.isNull():
            card.original_image = image
        card.image.set_image(card.original_image if card.preview_key and image.isNull() else image)
        prediction=payload.get('prediction') or {}
        state={'success':'识别完成','review':'需复核','partial':'部分结果','failed':'未识别'}.get(prediction.get('status'),'')
        card.state.setText('读取失败' if payload.get('error') else state)
        card.state.setToolTip(payload.get('error') or prediction.get('failure_reason') or job['path'])
        card.image.setToolTip(card.state.toolTip()+'；双击放大')
        if key==(self.phase,self._selected_round):self._emit_selection()
        self._finish_simulation_event(key)


class PoseCoordinatesGrid(QWidget):
    """One XYZR pose; no corner or pallet numbering in the numeric row."""
    def __init__(self,parent=None,*,axes='XYZR'):
        super().__init__(parent);self.axes=tuple(axes);self.display_values=('---',)*len(self.axes);self.setFixedHeight(54)
        self.setToolTip('XYZ：mm；R：度' if 'R' in self.axes else 'XYZ：mm')

    def sizeHint(self):return QSize(160,54)

    def set_pose(self,pose):
        values=list(pose or [])[:len(self.axes)];values+=[None]*(len(self.axes)-len(values))
        def fmt(value):
            try:return f'{float(value):g}' if value is not None and isfinite(float(value)) else '---'
            except (ValueError,TypeError,OverflowError):return '---'
        self.display_values=tuple(map(fmt,values));self.update()

    def paintEvent(self,event):
        painter=QPainter(self);font=self.font();font.setPixelSize(15)
        width=self.width()/len(self.axes);height=self.height()/2
        longest=max(self.display_values,key=len)
        while font.pixelSize()>8 and QFontMetricsF(font).horizontalAdvance(longest)>width-4:font.setPixelSize(font.pixelSize()-1)
        painter.setFont(font)
        for row,values in enumerate((self.axes,self.display_values)):
            for column,text in enumerate(values):
                rect=QRectF(column*width,row*height,width,height)
                painter.fillRect(rect,QColor('#edf1f5' if row==0 else '#ffffff'))
                painter.setPen(QColor('#e0e6ec'));painter.drawRect(rect)
                painter.setPen(QColor('#536172' if row==0 else '#28323e'));painter.drawText(rect,Qt.AlignmentFlag.AlignCenter,text)
