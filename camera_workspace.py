"""Separate Hik corner-photo board and Mech-Mind image gallery."""
from pathlib import Path
from math import isfinite
import json
import time
import uuid

from PySide6.QtCore import QObject,QPointF,QRectF,Qt,Signal,Slot
from PySide6.QtGui import QColor,QImage,QPainter,QPen
from PySide6.QtWidgets import QDialog,QGridLayout,QLabel,QVBoxLayout,QWidget

from mech_camera_workspace import MechCameraWorkspace
from lidar_view_overlays import board_kind
from services.camera_pose_runtime import CameraImageProcessor,image_signature,point_name
from services.hik_corner_groups import FLAT_SHOTS, STEPPED_SHOTS, hik_display_corner
from services.hik_image_preview import HikImagePreview


def _world_xyz(values):
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        return None
    try:
        if all(value is not None and isfinite(float(value)) for value in values):
            return values
    except (TypeError, ValueError, OverflowError):
        pass
    return None


class CornerImageView(QWidget):
    selected=Signal()

    def __init__(self,parent=None):
        super().__init__(parent);self.image=QImage();self.pixel=None
        self.point_id=None;self.side=None;self.chosen=False;self.max_image_size=(210,120)
        self.source_path=None;self.source_signature=None;self.caption_space=24
        self._detail_dialog = None
        self._detail_image = None
        self.setStyleSheet('background:transparent;')
        self.setMinimumSize(90,56);self.setToolTip('双击放大二维图像')

    def set_image(self,image,pixel=None):
        self.image=image;self.pixel=pixel;self.update()
        if self._detail_dialog is not None:
            if image.isNull():
                self._detail_dialog.close()
            else:
                self._detail_image.set_image(image, pixel)

    def image_rect(self):
        if self.image.isNull():return QRectF()
        available_w,available_h=self.width(),max(1,self.height()-self.caption_space)
        if self.max_image_size:
            available_w=min(available_w,self.max_image_size[0]);available_h=min(available_h,self.max_image_size[1])
        scale=min(available_w/self.image.width(),available_h/self.image.height())
        w,h=self.image.width()*scale,self.image.height()*scale
        x=self.width()-w if self.side=='left' else 0 if self.side=='right' else (self.width()-w)/2
        return QRectF(x,(self.height()-h)/2+(8 if self.caption_space else 0),w,h)

    def marker_position(self):
        if self.pixel is None or self.image.isNull():return None
        rect=self.image_rect()
        return QPointF(rect.left()+self.pixel[0]*rect.width()/self.image.width(),
                       rect.top()+self.pixel[1]*rect.height()/self.image.height())

    def paintEvent(self,event):
        painter=QPainter(self)
        if self.image.isNull():
            painter.setPen(QColor('#a0acb7'));painter.drawText(self.rect(),Qt.AlignmentFlag.AlignCenter,'---');return
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        painter.drawImage(self.image_rect(),self.image)
        if self.point_id:
            rect=self.image_rect();font=painter.font();font.setPixelSize(12);font.setBold(self.chosen);painter.setFont(font)
            painter.setPen(QColor('#315f85' if self.chosen else '#536b7c'))
            painter.drawText(QRectF(rect.left(),rect.top()-21,40,18),Qt.AlignmentFlag.AlignLeft,self.point_id)
        point=self.marker_position()
        if point is not None:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.setPen(QPen(QColor('#effff4'),.6));painter.setBrush(QColor('#00ce58'))
            painter.drawEllipse(point,2.4,2.4)

    def mousePressEvent(self,event):self.selected.emit();event.accept()

    def full_image(self):
        # Enlarge the accepted decoded frame, never re-read a mutable IPC file.
        return self.image

    def mouseDoubleClickEvent(self,event):
        if self.image.isNull() or isinstance(self.parentWidget(), QDialog):
            return
        if self._detail_dialog is not None:
            self._detail_dialog.raise_()
            self._detail_dialog.activateWindow()
            return
        dialog=QDialog(self)
        dialog.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        caption = ' · '.join(part for part in (self.point_id, Path(self.source_path).name if self.source_path else '') if part)
        dialog.setWindowTitle(caption or '二维图像')
        dialog.resize(1100,780)
        layout=QVBoxLayout(dialog);layout.setContentsMargins(8,8,8,8)
        view=CornerImageView(dialog);view.max_image_size=None;view.caption_space=0
        view.set_image(self.full_image(),self.pixel);layout.addWidget(view)
        self._detail_dialog, self._detail_image = dialog, view
        dialog.finished.connect(self._detail_closed)
        dialog.show()

    def _detail_closed(self):
        self._detail_dialog = self._detail_image = None


class CornerPhotoCard(QWidget):
    selected=Signal(str)

    def __init__(self,name,parent=None):
        super().__init__(parent);self.point_id=name;self.setObjectName('cornerPhotoCard')
        layout=QVBoxLayout(self);layout.setContentsMargins(0,0,0,0);layout.setSpacing(0)
        self.state=QLabel('---',self);self.state.hide()
        self.view=CornerImageView();layout.addWidget(self.view,1)
        self.view.point_id=name;self.view.side='left' if int(name[1:])%2 else 'right'
        self.view.selected.connect(lambda:self.selected.emit(name));self.set_selected(False)

    def set_selected(self,selected):
        self.view.chosen=selected;self.view.update()

    def clear(self):
        self.view.source_path = None
        self.view.source_signature = None
        self.view.set_image(QImage())
        self.state.setText('---')


class CameraBoardDiagram(QWidget):
    def __init__(self,parent=None):super().__init__(parent);self.kind='high_low';self.setFixedWidth(280)

    def paintEvent(self,event):
        painter=QPainter(self);painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        w,h=self.width(),self.height();left,right=44.,w-44.
        model_height=min(h*.9,560.);offset=(h-model_height)/2
        def py(fraction):return offset+model_height*fraction
        font=painter.font();font.setPixelSize(11);painter.setFont(font)
        high=self.kind=='high_low'
        points=[(.15,1),(.34,3),(.46,5),(.88,7)] if high else [(.25,1),(.78,3)]
        first=py(points[0][0])
        cab=QRectF(left+3,max(4,first-48),right-left-6,32)
        painter.setPen(QPen(QColor('#a8bac9'),1));painter.setBrush(QColor('#e7edf3'));painter.drawRoundedRect(cab,5,5)
        painter.setPen(QColor('#536b7d'));painter.drawText(cab,Qt.AlignmentFlag.AlignCenter,'车头')
        def deck(top,bottom,title,start,color,fill):
            rect=QRectF(left,py(top),right-left,model_height*(bottom-top))
            painter.setPen(QPen(QColor(color),1.5));painter.setBrush(QColor(fill));painter.drawRect(rect)
            painter.drawText(rect,Qt.AlignmentFlag.AlignCenter,title)
            for offset,(x,y,is_left) in enumerate(((left,py(top),True),(right,py(top),False),(left,py(bottom),True),(right,py(bottom),False))):
                painter.setPen(Qt.PenStyle.NoPen);painter.setBrush(QColor(color));painter.drawEllipse(QPointF(x,y),2.8,2.8)
                painter.setPen(QColor('#405b70'));painter.drawText(QRectF(x-35 if is_left else x+5,y-9,30,18),Qt.AlignmentFlag.AlignCenter,f'P{start+offset}')
        if high:
            deck(.15,.34,'高板',1,'#258466','#e5f3ec')
            deck(.46,.88,'低板',5,'#a77e2d','#fcf2d9')
        else:deck(.25,.78,'单板',1,'#258466','#e5f3ec')


class CameraWorkspace(QObject):
    selectionChanged=Signal(str,str,dict)
    contextChanged=Signal(str)
    captureProcessed=Signal(dict)
    precomputeDone=Signal(str)   # 图片到达即预识别完成（还没绑定数据库记录）

    def __init__(self,parent=None,processor=None):
        super().__init__(parent)
        self.processor=processor or CameraImageProcessor(self)
        self.processor.completed.connect(self._on_processed)
        self._field_mode = False
        self._pending_records = {}
        self._preview = HikImagePreview(self)
        self._preview.ready.connect(self._on_preview)
        self._scope=object();self._bindings={};self._results={};self._jobs={}
        self._received_hik=set()
        # 图片到达即预识别的结果缓存：签名 -> {'prediction':.., 'rgb':.., 'elapsed_s':..}
        # 不依赖 DB200/拍照位；等数据库记录到位时直接复用，秒补世界坐标。
        self._precomputed:dict[str,dict]={}
        self._selected_point='P1';self._kind='high_low'
        self._device='hik'
        self.hik_page=QWidget();hik_layout=QVBoxLayout(self.hik_page);hik_layout.setContentsMargins(8,8,8,8);hik_layout.setSpacing(8)
        self.hik_status=QLabel('---');self.hik_status.setObjectName('mutedLabel');hik_layout.addWidget(self.hik_status)
        board=QWidget();self.board_grid=QGridLayout(board);self.board_grid.setContentsMargins(0,0,0,0);self.board_grid.setSpacing(8)
        self.diagram=CameraBoardDiagram();self.cards={}
        for i in range(1,9):
            name=f'P{i}';card=CornerPhotoCard(name);card.selected.connect(self.select_point);self.cards[name]=card
        self._arrange();hik_layout.addWidget(board,1)
        self.mech=MechCameraWorkspace(self.processor,CornerImageView,self,submit_job=self._submit_capture)
        self.mech.selectionChanged.connect(self._on_mech_selection)
        self.mech.phaseChanged.connect(self._on_mech_phase)

    def _arrange(self):
        while self.board_grid.count():self.board_grid.takeAt(0)
        count=8 if self._kind=='high_low' else 4
        for index,(name,card) in enumerate(self.cards.items()):
            card.setVisible(index<count)
            if index<count:self.board_grid.addWidget(card,index//2,0 if index%2==0 else 2)
        self.board_grid.addWidget(self.diagram,0,1,count//2,1)
        self.board_grid.setColumnStretch(0,1);self.board_grid.setColumnStretch(1,0);self.board_grid.setColumnStretch(2,1)
        for row in range(4):self.board_grid.setRowStretch(row,1 if row<count//2 else 0)
        self.diagram.kind=self._kind;self.diagram.update()

    @property
    def device(self):return self._device

    @property
    def current_record(self):
        if self.device=='hik':return self._bindings.get(self._selected_point,{})
        return self.mech.current_record

    @property
    def current_prediction(self):return self._results.get(self._selected_point,{}) if self.device=='hik' else self.mech.current_output

    @property
    def current_path(self):
        return self.current_record.get('photo_path','') if self.device=='hik' else self.mech.current_path

    def hik_local_xyz(self, name):
        """Get this photo's local XYZ, or a status while the world point is unavailable."""
        record = self._bindings.get(name, {})
        if not record.get('photo_path'):
            return None, '', ''
        job = self._jobs.get(name)
        payload = self._results.get(name) or {}
        if not job or (payload.get('job') or {}).get('token') != job['token']:
            payload = {}
        world = payload.get('world_result') or {}
        if world.get('world_ready') and not payload.get('error'):
            xyz = _world_xyz(world.get('world_xyz_mm'))
            if xyz is not None:
                return xyz, '', ''

        # sync normally creates the job. History can be viewed before its worker
        # is scheduled, so validate a saved result against the same source inputs.
        if job:
            signature = job['signature']
            model = job.get('model_signature')
            calibration = job.get('geometry_signature')
        else:
            try:
                signature = image_signature(record['photo_path'])
            except OSError:
                return None, '原图不可读', record['photo_path']
            bound_signature = record.get('capture_image_signature') or record.get('pose_image_signature')
            if bound_signature and bound_signature != signature:
                return None, '原图已变更', record['photo_path']
            model = self.processor.model_signature
            calibration = None
            if record.get('world_calibration_signature') and hasattr(self.processor, 'geometry_signature'):
                try:
                    calibration = self.processor.geometry_signature(record)
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    return None, '标定待核对', str(exc)
        if (signature and model and calibration
                and record.get('pose_image_signature') == signature
                and record.get('pose_model_signature') == model
                and record.get('world_calibration_signature') == calibration):
            if record.get('world_coordinate_frame') == 'world':
                xyz = _world_xyz([record.get(f'result_{axis}') for axis in 'xyz'])
                if xyz is not None:
                    return xyz, '', ''
            saved = record.get('world_result_json')
            if isinstance(saved, str):
                try:
                    saved = json.loads(saved)
                except ValueError:
                    saved = None
            if isinstance(saved, dict):
                if saved.get('coordinate_frame') == 'world' and saved.get('world_ready'):
                    xyz = _world_xyz(saved.get('world_xyz_mm'))
                    if xyz is not None:
                        return xyz, '', ''
                if not payload:
                    world = saved
            if not payload and not world and record.get('pose_status') == 'not_detected':
                world = {'status': 'not_detected'}

        if payload.get('error'):
            return None, '图像处理失败', str(payload['error'])
        if world.get('status') == 'not_detected':
            return None, '未检测到角点', '本机识别未找到可换算三维坐标的角点像素。'
        if world:
            reason = str(world.get('message') or '等待同次拍摄的深度或有序点云。')
            short = {
                'geometry_required': '等待配套深度或点云',
                'rgb_geometry_registration_required': '缺少图像配准',
                'metric_depth_required': '缺少测量深度',
                'geometry_unit_required': '深度单位待确认',
            }.get(world.get('status'))
            if not short:
                first_line = reason.splitlines()[0]
                short = first_line if len(first_line) <= 18 else first_line[:17] + '…'
            return None, short, reason
        return None, '等待本机计算', '图像已关联，正在等待本机角点识别和三维换算。'

    def set_device(self,device):
        if device not in ('hik','mech'):raise ValueError('Unknown camera device')
        if device!=self._device:
            self._device=device;self.contextChanged.emit(device)

    def select_point(self,name):
        if name not in self.cards:return
        self._selected_point=name
        for key,card in self.cards.items():card.set_selected(key==name)
        self.selectionChanged.emit('hik',self.current_record.get('photo_path',''),dict(self.current_record))

    def receive_image(self,path,device):
        if device=='hik':
            full=str(Path(path).resolve())
            self._received_hik.add(full)
            self._precompute_hik(full)
        else:self.mech.receive_image(path)

    def _precompute_hik(self,path:str)->None:
        """图片一落地就跑像素识别（只要图，不等 DB200/拍照位），结果按签名缓存。

        这样 YOLO 这个慢步骤与 PLC 信号解耦：现场照片拷到本地就开始算，
        等 DB200 把 run_id/角点编号/拍照位写进 hik_photo 时，sync() 直接复用
        缓存的像素结果，只做毫秒级世界坐标换算并入库，不用再等几秒推理。
        """
        # 只预识别最近 24 小时的图：程序重启时 _poll_images 会把本地所有历史图
        # 重新报一遍，若不限窗口会把几千张老图全跑一遍 YOLO，白耗几分钟。
        try:
            if time.time()-Path(path).stat().st_mtime > 24*3600:
                return
            sig=image_signature(path)
        except OSError:
            return                                    # 文件还没写完，下一轮会再看到
        if sig in self._precomputed:
            return                                    # 已算过
        # 已经有正式 job（数据库记录先到位）或本图正在算，就不重复提交
        if any(j.get('signature')==sig for j in self._jobs.values()):
            return
        job=dict(device='hik',point_id='P1',path=path,signature=sig,
                 token=uuid.uuid4().hex,identity=f'precompute:{sig}',record={},
                 model_signature=self.processor.model_signature,precompute=True)
        self.processor.submit(job)
        self.hik_status.setText('已收到图像，正在预识别像素角点（不等拍照位）...')

    def _hik_job(self, record, name, path, signature, previous=None):
        try:
            geometry_signature=self.processor.geometry_signature(record) if hasattr(self.processor,'geometry_signature') else ''
        except (OSError, ValueError, KeyError, TypeError):
            # Missing calibration does not invalidate a bound photo or a pixel detection.
            geometry_signature=None
        # 图片到达即预识别的结果可复用：模型一致才用，避免换模型后套旧结果。
        # 这样 DB200 拍照位一到，只做毫秒级世界坐标换算，不用再等几秒 YOLO。
        pre=self._precomputed.get(signature)
        pre_ok=bool(pre and self.processor.model_signature and pre.get('model_signature')==self.processor.model_signature and pre.get('prediction'))
        identity=(str(path.resolve()),signature,record.get('photo_id'),record.get('run_id'),
                  self.processor.model_signature,geometry_signature,pre_ok)
        if previous and previous['identity'] == identity:
            return previous
        token=uuid.uuid4().hex
        # Preserve the stored point for capture/result identity checks, even if a
        # historical flat-bed shot is displayed on its corrected physical corner.
        job=dict(device='hik',point_id=point_name(record['corner_no']),display_point=name,path=str(path.resolve()),signature=signature,
                 token=token,identity=identity,record=record,model_signature=self.processor.model_signature,geometry_signature=geometry_signature)
        if pre_ok:
            job['cached_prediction']=pre['prediction']
        elif (self.processor.model_signature and record.get('pose_status') in ('completed','not_detected') and record.get('pose_image_signature')==signature
                and record.get('pose_model_signature')==self.processor.model_signature):
            try:job['cached_prediction']=json.loads(record.get('pose_pixel_json') or 'null')
            except (TypeError,ValueError):pass
        return job

    def _submit_capture(self, job):
        if self._field_mode and not job['record'].get('_sample_preview') and not job['record'].get('_pick_pending_vehicle'):
            record = job['record']
            key = (job['device'], record.get('photo_id') or record.get('pallet_id'), record.get('run_id'),
                   job.get('phase'), job['path'], job['signature'], job.get('model_signature'),
                   job.get('geometry_signature'), job.get('context_signature'))
            if job.get('background') and key in self._pending_records.values():
                return
            self._pending_records[job['token']] = key
        self.processor.submit(job)

    def submit_archived_capture(self, record, device, phase=None):
        if device == 'hik':
            point = point_name(record.get('corner_no'))
            if not point or not record.get('photo_id'):
                return
            path = Path(record['photo_path']).resolve()
            signature = image_signature(path)
            if record.get('capture_image_signature') not in (None, signature):
                return
            job = self._hik_job(record, point, path, signature)
            if (record.get('pose_status') in ('completed','not_detected')
                    and record.get('pose_image_signature') == signature
                    and record.get('pose_model_signature') == job['model_signature']
                    and record.get('world_calibration_signature') == job['geometry_signature']):
                return
        else:
            if phase not in ('pick','place') or not record.get('pallet_id'):
                return
            if self._field_mode and phase == 'place':
                return
            path = Path(record[phase + '_photo_path']).resolve()
            signature = image_signature(path)
            if record.get(phase + '_image_signature') not in (None, signature):
                return
            job = self.mech.build_job(record, phase, path, signature, record['run_id'],
                record['round_no'], run_algorithm=True)
            from services.mech_capture_store import saved_prediction
            if saved_prediction(record, phase, expected_model=job['model_signature']):
                return
        job['background'] = True
        self._submit_capture(job)

    def reset_live_scope(self, *, next_run=None):
        self._scope = None
        self._selected_point = 'P1'
        self._bindings.clear()
        self._jobs.clear()
        self._results.clear()
        self._received_hik.clear()
        self._precomputed.clear()
        self._preview.clear()
        for card in self.cards.values():
            card.clear()
        if not (self.mech.awaiting_radar and next_run is not None):
            self.mech.reset_live_scope()

    def sync(self,hik_rows,pallet_rows,*,run_id=None,mech_run_id=None,board_result=None,default_count=8,pallet_count=3,strict_scope=False):
        self._field_mode = self.mech.field_mode = strict_scope
        # Scope all cards to one explicit workflow; never mix different trucks.
        scope=run_id
        if scope is None and not strict_scope:
            available=[row.get('run_id') for row in hik_rows if row.get('run_id') is not None]
            available += [row.get('run_id') for row in pallet_rows if row.get('run_id') is not None]
            scope=max(available) if available else None
        if scope!=self._scope:
            if not strict_scope and not self.mech.preview_active:self.processor.cancel_waiting()
            self._scope=scope;self._bindings={};self._results={};self._jobs={}
            self._selected_point='P1'
            for card in self.cards.values():card.clear()
        selected=[row for row in hik_rows if row.get('run_id')==scope and (scope is not None or not strict_scope)]
        kind=board_kind(board_result or {})
        self.diagram.parentWidget().setVisible(not strict_scope or kind is not None)
        if kind is None:kind='high_low' if default_count==8 or any((point_name(row.get('corner_no')) or 'P0')>'P4' for row in selected) else 'single'
        if kind!=self._kind:self._kind=kind;self._arrange()
        latest={}
        for row in sorted(selected,key=lambda value:value.get('photo_id') or 0):
            name=point_name(row.get('corner_no') if self._kind == 'high_low' else hik_display_corner(row))
            if name and row.get('photo_path') and (self._kind=='high_low' or int(name[1:])<=4):latest[name]=dict(row)
        self._bindings=latest
        for name in self.cards:
            if name not in latest:
                self.cards[name].clear();self._jobs.pop(name,None);self._results.pop(name,None)
        conflicts=[]
        for name,record in latest.items():
            path=Path(record['photo_path'])
            if not path.is_file():
                self.cards[name].clear();self._jobs.pop(name,None);self._results.pop(name,None);continue
            try:
                signature=image_signature(path)
            except OSError:
                self.cards[name].clear();self._jobs.pop(name,None);self._results.pop(name,None);continue
            capture_signature=record.get('capture_image_signature') or record.get('pose_image_signature')
            if capture_signature and capture_signature!=signature:
                self.cards[name].clear();self._jobs.pop(name,None);self._results.pop(name,None);conflicts.append(name)
                self.cards[name].view.setToolTip('图像已改变，需关联本次拍照记录和实际PLC位置')
                continue
            job = self._hik_job(record, name, path, signature, self._jobs.get(name))
            if self._jobs.get(name,{}).get('identity') == job['identity']:
                continue
            self._jobs[name]=job
            self._results.pop(name,None)
            card = self.cards[name]
            preview_key = (scope, record.get('photo_id'), signature)
            job['preview_key'] = preview_key
            if card.view.source_signature != preview_key:
                card.clear()
                card.view.source_signature = preview_key
                card.view.source_path = job['path']
                self._preview.submit(name, preview_key, path, signature)
            else:
                card.view.set_image(card.view.image)
            card.state.setText('识别中')
            self._submit_capture(job)
        if self._kind == 'high_low':
            for name in ('P5', 'P6'):
                if name not in latest:
                    self.cards[name].state.setText('计划不拍')
        bound={str(Path(row['photo_path']).resolve()) for row in hik_rows if row.get('photo_path')}
        unbound=self._received_hik-bound
        stepped = self._kind == 'high_low'
        shot_order = ' → '.join(f'P{point}' for point in (STEPPED_SHOTS if stepped else FLAT_SHOTS))
        shot_label = f'高低板 · 实拍 {shot_order}，P5/P6 计划不拍' if stepped else f'平板 · 实拍 {shot_order}'
        self.hik_status.setText('图像已更新，等待本次拍照记录' if conflicts else '已收到图像，等待对应角点编号' if unbound else shot_label)
        if strict_scope and not board_result:
            self.hik_status.setText('')
        self.mech.sync(pallet_rows,scope if mech_run_id is None else mech_run_id,default_count=pallet_count)
        if self._kind=='single' and int(self._selected_point[1:])>4:self._selected_point='P1'
        if self.device=='hik':self.select_point(self._selected_point)

    def _on_mech_selection(self,path,record):
        if self.device=='mech':self.selectionChanged.emit('mech',path,record)

    def _on_mech_phase(self,phase):
        if self.device=='mech':self.contextChanged.emit('mech')

    @Slot(str, object, QImage)
    def _on_preview(self, name, key, image):
        job = self._jobs.get(name)
        if job and job.get('preview_key') == key:
            view = self.cards[name].view
            view.set_image(image, view.pixel)

    @Slot(dict)
    def _on_processed(self,payload):
        job=payload['job']
        if job.get('precompute'):
            # 图片先算的像素结果存起来，等 hik_photo 记录到位时直接复用。
            # 这里不写库：没有 run_id/角点编号/拍照位，写了也没法关联流程。
            if not payload.get('error') and job['path'] in self._received_hik:
                self._precomputed[job['signature']]=dict(
                    prediction=payload.get('prediction') or {},
                    elapsed_s=payload.get('elapsed_s'),
                    model_signature=job.get('model_signature'))
                self.precomputeDone.emit(f"{Path(job['path']).name}：像素角点预识别完成")
            return
        self._pending_records.pop(job.get('token'), None)
        if not job.get('record', {}).get('_pick_pending_vehicle'):
            self.captureProcessed.emit(payload)
        if job.get('background'):
            return
        image=QImage();rgb=payload.get('rgb')
        if rgb is not None:
            h,w,_=rgb.shape;image=QImage(rgb.data,w,h,rgb.strides[0],QImage.Format.Format_RGB888).copy()
        if job['device']=='mech':
            self.mech.on_processed(payload,image)
            return
        name=job.get('display_point', job['point_id'])
        if self._jobs.get(name,{}).get('token')!=job['token']:return
        self._results[name]=payload
        prediction=payload.get('prediction') or {};best=next(iter(prediction.get('detections') or []),{})
        view = self.cards[name].view
        view.set_image(view.image if not view.image.isNull() else image, best.get('pixel_xy'))
        self.cards[name].state.setText('失败' if payload.get('error') else '已识别' if best else '未检出')
        self.cards[name].state.setToolTip(payload.get('error') or prediction.get('message') or '')
        world=payload.get('world_result') or {}
        self.cards[name].view.setToolTip(payload.get('error') or world.get('message') or '双击放大二维图像')
        if name==self._selected_point:self.selectionChanged.emit('hik',job['path'],dict(job['record']))
        elif self.device == 'hik':self.contextChanged.emit('hik')

    def shutdown(self):
        self._preview.shutdown()
        self.processor.shutdown()
        self.hik_page.close();self.mech.shutdown()
