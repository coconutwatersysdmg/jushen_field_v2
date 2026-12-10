"""Bind the two Mech photo phases to one explicit workflow and loading position."""
import json
from math import isfinite
from pathlib import Path

from services.camera_pose_runtime import image_signature
from storage import now_text


def _positive_id(value,name):
    if isinstance(value,bool) or not isinstance(value,int) or value<=0:raise ValueError(name+'必须为正整数')
    return value


def _pose(values):
    if len(values)!=4 or not all(isfinite(float(v)) for v in values):raise ValueError('坐标必须为有限的 XYZR 数值')
    return [float(v) for v in values]


class MechCaptureStore:
    def __init__(self,db):self.db=db

    def record_observation(self, run_id, number, observed_at, operator, note, photo_path=None):
        """Record a manual observation without changing PLC completion or verticality."""
        from datetime import datetime
        from services.mech_field_samples import resolve_field_sample
        from config import CAMERA_MECH_DIR, CAMERA_MECH_SHARE, DATA_ROOT
        _positive_id(run_id,'车次')
        _positive_id(number,'托盘号')
        if not isinstance(observed_at, datetime) or not note.strip():
            raise ValueError('请填写实际观测时间和实测记录')
        if len(operator.strip()) > 100:
            raise ValueError('记录人姓名最多 100 个字符')
        if not self.db.fetch('vehicle_run', where='run_id=%s', params=(run_id,), limit=1):
            raise ValueError('选定车次不存在')
        rows = self.db.fetch('pallet_task', where='run_id=%s AND round_no=%s', params=(run_id,number), limit=2)
        if len(rows) > 1:
            raise ValueError('此排位有多条托盘记录，需先核对')
        old = rows[0] if rows else {}
        if old.get('manual_recorded_at'):
            raise ValueError('此托盘已有人工监测记录')
        fields = dict(manual_observed_at=observed_at, manual_recorded_at=now_text(),
                      manual_operator=operator.strip() or None, manual_note=note.strip())
        if photo_path:
            from services.vehicle_archive import SOURCE_DEFAULTS, archive_camera_capture, archived_mech_photo
            photo = Path(photo_path).resolve()
            if not photo.is_file():
                raise ValueError('选定的放置照片不存在')
            claimed = self.db.fetch('pallet_task', where='pick_photo_path=%s OR place_photo_path=%s',
                                    params=(str(photo), str(photo)), limit=2)
            if any(item.get('pick_photo_path') == str(photo) or
                   item.get('pallet_id') != old.get('pallet_id') for item in claimed):
                raise ValueError('这张照片已经属于叉取或其他托盘')
            owner = archived_mech_photo(photo)
            if owner:
                if (owner['phase'], owner['run_id'], owner['pallet_seq']) != ('place', run_id, number):
                    raise ValueError('这张照片已经归档到其他托盘或叉取阶段')
                try:
                    captured_at = datetime.strptime(owner['stamp'], '%Y%m%d_%H%M%S_%f')
                except ValueError:
                    captured_at = None
            else:
                if photo.is_relative_to(Path(DATA_ROOT).resolve()):
                    parts = photo.relative_to(Path(DATA_ROOT).resolve()).parts
                    if (photo.is_relative_to(Path(CAMERA_MECH_DIR).resolve() / '.pick-files')
                            or (len(parts) >= 4 and parts[1] == 'mech' and parts[2].startswith('托盘'))):
                        raise ValueError('请选择已归档到本托盘的放置原图')
                sample = resolve_field_sample(photo) or {}
                captured_at = sample.get('captured_at')
                files = [photo] + [Path(sample[key]) for key in
                    ('depth_path','flange_path','property_path','intri_path','extri_path') if sample.get(key)]
                color = next((p for p in photo.parents if p.name.endswith('-color')), None)
                stage = color.parent if color else photo.parent
                source = stage
                shared = False
                if photo.is_relative_to(Path(CAMERA_MECH_DIR).resolve()):
                    stage, source = Path(CAMERA_MECH_DIR), CAMERA_MECH_SHARE or None
                    shared = True
                elif photo.is_relative_to(Path(CAMERA_MECH_SHARE or SOURCE_DEFAULTS['mech'])):
                    stage = source = Path(CAMERA_MECH_SHARE or SOURCE_DEFAULTS['mech'])
                    shared = True
                paths = archive_camera_capture(self.db, run_id=run_id, device='mech',
                    event_key=f'manual-place-{run_id}-{number}', stamp=sample.get('timestamp') or photo.stem,
                    files=files, stage_root=stage, source_root=source, pallet_seq=number, phase='place',
                    shared_source=shared)
                photo = Path(paths[str(photo)])
            if old.get('place_photo_path') and Path(old['place_photo_path']).resolve() != photo:
                raise ValueError('本托盘已有另一张放置照片')
            fields.update(place_photo_path=str(photo), place_image_signature=image_signature(photo),
                          place_captured_at=captured_at)
        if old:
            self.db.update('pallet_task','pallet_id',old['pallet_id'],fields)
            return old['pallet_id']
        return self.db.insert('pallet_task', dict(fields,run_id=run_id,round_no=number,started_at=now_text()))

    def register(self,path,phase,*,run_id,row_no,side,capture_pose=None,site_pick_pose=None,captured_at=None,capture_meta=None,match_status=None):
        _positive_id(run_id,'流程编号');_positive_id(row_no,'排数')
        if phase not in ('pick','place'):raise ValueError('拍照阶段必须为 pick/place')
        if side not in ('left','right'):raise ValueError('位置必须明确为 left/right')
        if phase=='place' and site_pick_pose is not None:raise ValueError('动态监测仅接收照片和拍照 PLC 位置')
        path=Path(path).resolve()
        if not path.is_file():raise ValueError('梅卡照片文件不存在')
        number=(row_no-1)*2+(1 if side=='right' else 2)
        rows=self.db.fetch('pallet_task',where='run_id=%s AND round_no=%s',params=(run_id,number),order='pallet_id')
        rows=[r for r in rows if r.get('run_id')==run_id and r.get('round_no')==number]
        if len(rows)>1:raise ValueError('同一流程的该排位存在多条托盘记录，请核对关联')
        previous=rows[0] if rows else {}
        signature=image_signature(path)
        if previous.get(phase+'_photo_path'):
            if previous.get(phase+'_image_signature') is None:
                raise ValueError('原照片记录缺少版本签名，不能将现有 PLC 位置套用到当前照片；请核对采集记录')
            if Path(previous[phase+'_photo_path']).resolve()!=path or previous.get(phase+'_image_signature')!=signature:
                raise ValueError('该排位的此阶段已关联其他照片，请核对采集记录')
        fields={phase+'_photo_path':str(path),phase+'_image_signature':signature}
        if phase == 'pick' and match_status:
            fields.update(pick_source_captured_at=captured_at, pick_match_status=match_status)
        from services.mech_field_samples import resolve_field_sample
        bundle=capture_meta if capture_meta is not None else resolve_field_sample(path)
        if bundle is not None:
            if bundle.get('photo_path') and Path(bundle['photo_path']).resolve()!=path:raise ValueError('元数据对应的照片不同')
            fields[phase+'_capture_meta_json']=json.dumps(bundle,ensure_ascii=False,allow_nan=False)
            if capture_pose is None:
                pose=bundle.get('capture_xyzr_mm_deg')
                if pose and all(v is not None for v in pose):capture_pose=pose
        if phase == 'pick' and (captured_at or (bundle or {}).get('captured_at')):
            fields['pick_source_captured_at'] = captured_at or bundle['captured_at']
        if captured_at is not None:fields[phase+'_captured_at']=captured_at
        elif not previous.get(phase+'_captured_at'):fields[phase+'_captured_at']=(bundle or {}).get('captured_at') or now_text()
        if capture_pose is not None:
            for axis,value in zip('xyzr',_pose(capture_pose)):
                old=previous.get(f'{phase}_capture_{axis}')
                if old is not None and abs(float(old)-value)>1e-8:raise ValueError('照片已关联其他实际 PLC 拍照位置')
                fields[f'{phase}_capture_{axis}']=value
        if site_pick_pose is not None:
            if len(site_pick_pose)!=3 or not all(isfinite(float(v)) for v in site_pick_pose):raise ValueError('现场插取点需要 XYZ，不含 R')
            pose=[float(v) for v in site_pick_pose]
            if previous.get('pick_site_xyzr_json') and json.loads(previous['pick_site_xyzr_json'])[:3]!=pose:
                raise ValueError('照片已关联其他现场插取坐标')
            fields['pick_site_xyzr_json']=json.dumps(pose,allow_nan=False)
        from services.mech_field_samples import capture_context_signature
        updated=dict(previous,**fields)
        changed=(previous.get(phase+'_photo_path')!=str(path) or capture_context_signature(previous,phase)!=capture_context_signature(updated,phase))
        if changed:
            for key in ('algorithm_result_json','algorithm_model_signature','algorithm_image_signature'):fields[phase+'_'+key]=None
            if phase=='pick':fields.update({f'pick_result_{a}':None for a in 'xyzr'})
        if previous:
            pallet_id=previous['pallet_id'];self.db.update('pallet_task','pallet_id',pallet_id,fields)
        else:
            fields.update(run_id=run_id,round_no=number,started_at=now_text())
            pallet_id=self.db.insert('pallet_task',fields)
        return dict(previous,**fields,pallet_id=pallet_id)

    def save_prediction(self,payload):
        job=payload['job'];record=job.get('record') or {};phase=job.get('phase')
        if (job.get('device')!='mech' or phase not in ('pick','place') or not record.get('pallet_id')
                or record.get('_sample_preview') or not job.get('run_algorithm',True)):return False
        rows=self.db.fetch('pallet_task',where='pallet_id=%s',params=(record['pallet_id'],),limit=1)
        target=next((r for r in rows if r.get('pallet_id')==record['pallet_id']),None)
        if target is None:return False
        for key in ('run_id','round_no',phase+'_photo_path',phase+'_capture_meta_json'):
            if target.get(key)!=record.get(key):return False
        if any(target.get(phase+'_capture_'+a)!=record.get(phase+'_capture_'+a) for a in 'xyzr'):return False
        try:
            if Path(target[phase+'_photo_path']).resolve()!=Path(job['path']).resolve():return False
            if image_signature(job['path'])!=job['signature']:return False
            if target.get(phase+'_image_signature') not in (None,job['signature']):return False
            from services.pallet_vision_runtime import PalletVisionRuntime
            if job.get('model_signature')!=PalletVisionRuntime.model_signature(phase,job.get('material','auto')):return False
            from services.mech_field_samples import bundle_signature,resolve_field_sample
            if job.get('bundle_signature'):
                raw=target.get(phase+'_capture_meta_json')
                current=json.loads(raw) if raw else resolve_field_sample(job['path'])
                if bundle_signature(current)!=job['bundle_signature']:return False
        except (OSError,ValueError,KeyError):return False
        prediction=payload.get('prediction') or {};world=payload.get('world_result') or {}
        from services.mech_field_samples import capture_context_signature
        context=capture_context_signature(target,phase)
        if job.get('context_signature') not in (None,context):return False
        result=dict(prediction=prediction,world_result=world,elapsed_s=payload.get('elapsed_s'),error=payload.get('error'),
            context_signature=context,bundle_signature=job.get('bundle_signature'),material=job.get('material','auto'))
        values={phase+'_algorithm_result_json':json.dumps(result,ensure_ascii=False,allow_nan=False),
            phase+'_algorithm_model_signature':job.get('model_signature'),phase+'_algorithm_image_signature':job['signature']}
        if phase=='pick':
            xyz=world.get('world_xyz_mm') if world.get('world_ready') and prediction.get('success') else None
            values.update({'pick_result_'+a:float(xyz[i]) if xyz else None for i,a in enumerate('xyz')})
        self.db.update('pallet_task','pallet_id',record['pallet_id'],values)
        return True


def saved_prediction(record,phase,*,expected_model=None):
    """One validation path for gallery, sidebar and workflow consumers."""
    try:
        from services.mech_field_samples import capture_context_signature,record_bundle,bundle_signature
        from services.pallet_vision_runtime import PalletVisionRuntime
        result=json.loads(record.get(phase+'_algorithm_result_json') or '{}')
        if not result or not record.get(phase+'_photo_path'):return {}
        signature=image_signature(record[phase+'_photo_path'])
        if record.get(phase+'_algorithm_image_signature')!=signature:return {}
        if record.get(phase+'_image_signature') not in (None,signature):return {}
        version=expected_model or PalletVisionRuntime.model_signature(phase,result.get('material','auto'))
        if record.get(phase+'_algorithm_model_signature')!=version:return {}
        if result.get('context_signature')!=capture_context_signature(record,phase):return {}
        if result.get('bundle_signature')!=bundle_signature(record_bundle(record,phase)):return {}
        return result
    except (ValueError,TypeError,OSError,KeyError):return {}
