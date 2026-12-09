"""Explicit photo/point/workflow association; camera pixels remain 2D pixels."""
import json
from math import isfinite
from pathlib import Path
from services.camera_pose_runtime import image_signature,point_name
from storage import now_text


class CameraCaptureStore:
    def __init__(self,db):self.db=db

    def register_hik(self,path,point_id,*,run_id,capture_pose=None,captured_at=None,capture_meta=None,signal_fields=None):
        name=point_name(point_id)
        if name is None:raise ValueError('海康图像必须指定 P1～P8 角点编号')
        if not isinstance(run_id,int) or isinstance(run_id,bool) or run_id<=0:
            raise ValueError('海康图像必须指定现场对应的流程编号')
        path=Path(path).resolve()
        if not path.is_file():raise ValueError('海康图像文件不存在')
        values=dict(run_id=run_id,corner_no=int(name[1:]),photo_path=str(path),
                    captured_at=captured_at or now_text(),source_captured_at=captured_at)
        values['capture_image_signature']=image_signature(path)
        if signal_fields:
            values.update(signal_fields)
        if capture_meta is not None:values['capture_meta_json']=json.dumps(capture_meta,ensure_ascii=False,allow_nan=False)
        if capture_pose is not None:
            if len(capture_pose) not in (3,4):raise ValueError('拍照位需为 XYZ 或 XYZR')
            if not all(isfinite(float(value)) for value in capture_pose):raise ValueError('拍照位必须为有限数值')
            values.update({f'capture_{axis}':float(value) for axis,value in zip('xyzr',capture_pose)})
        return dict(values,photo_id=self.db.insert('hik_photo',values))

    def attach_plc_pose(self,photo_id,point_id,*,run_id,capture_pose):
        name=point_name(point_id)
        rows=self.db.fetch('hik_photo',where='photo_id=%s',params=(photo_id,),limit=1)
        row=next((r for r in rows if r.get('photo_id')==photo_id),None)
        if row is None or row.get('run_id')!=run_id or point_name(row.get('corner_no'))!=name:
            raise ValueError('PLC拍照位置与指定照片/角点/流程不一致')
        if len(capture_pose)!=4 or not all(isfinite(float(v)) for v in capture_pose):raise ValueError('拍照位置需要实际XYZR')
        for axis,value in zip('xyzr',capture_pose):
            previous=row.get(f'capture_{axis}')
            if previous is not None and abs(float(previous)-float(value))>1e-8:
                raise ValueError('该照片已关联其他拍照位置；新的拍照需建立新记录')
        self.db.update('hik_photo','photo_id',photo_id,{f'capture_{axis}':float(value) for axis,value in zip('xyzr',capture_pose)})

    def save_prediction(self,payload):
        job=payload['job'];row=job.get('record') or {}
        if job['device']!='hik' or not row.get('photo_id'):return False
        rows=self.db.fetch('hik_photo',where='photo_id=%s',params=(row['photo_id'],),limit=1)
        target=next((value for value in rows if value.get('photo_id')==row['photo_id']),None)
        if target is None:return False
        if (target.get('run_id')!=row.get('run_id') or point_name(target.get('corner_no'))!=job['point_id']
                or Path(target.get('photo_path') or '').resolve()!=Path(job['path']).resolve()):return False
        if any(target.get(f'capture_{axis}')!=row.get(f'capture_{axis}') for axis in 'xyzr'):return False
        if target.get('capture_meta_json')!=row.get('capture_meta_json'):return False
        try:
            if image_signature(job['path'])!=job['signature']:return False
        except OSError:return False
        if target.get('capture_image_signature') not in (None,job['signature']):return False
        prediction=payload.get('prediction') or {};best=next(iter(prediction.get('detections') or []),{})
        fields=dict(pixel_u=best.get('x'),pixel_v=best.get('y'),pose_confidence=best.get('confidence'),
            pose_elapsed_s=payload.get('elapsed_s'),pose_status='failed' if payload.get('error') else 'completed' if best else 'not_detected',
            pose_error=payload.get('error'),pose_pixel_json=json.dumps(prediction,ensure_ascii=False),
            pose_image_signature=job['signature'],pose_model_signature=job['model_signature'])
        world=payload.get('world_result') or {};xyz=world.get('world_xyz_mm') if world.get('world_ready') else None
        fields.update({f'result_{axis}':xyz[i] if xyz else None for i,axis in enumerate('xyz')})
        fields.update(world_result_json=json.dumps(world,ensure_ascii=False),world_calibration_signature=job.get('geometry_signature'),
                      world_coordinate_frame='world' if xyz else None,camera_geometry_status=world.get('status'))
        self.db.update('hik_photo','photo_id',row['photo_id'],fields)
        return True
