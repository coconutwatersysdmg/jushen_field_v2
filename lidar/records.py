"""Per-step records: a PCD is a measurement, not a new-vehicle event."""
from datetime import datetime
from pathlib import Path
import hashlib
import json
import re


def capture_time_from_name(path):
    """Use the recorder's timestamp, including milliseconds when present."""
    stem = Path(path).stem
    for pattern, fmt in (
        (r'(?<!\d)\d{4}(?:-\d{2}){5}(?:[-_]\d{3,6})?(?!\d)', '%Y-%m-%d-%H-%M-%S'),
        (r'(?<!\d)\d{8}_\d{6}(?:_\d{3,6})?(?!\d)', '%Y%m%d_%H%M%S'),
    ):
        match = re.search(pattern, stem)
        if match:
            value = match.group()
            base_len = 19 if fmt.startswith('%Y-') else 15
            if len(value) > base_len:
                fmt += value[base_len] + '%f'
            try:
                return datetime.strptime(value, fmt)
            except ValueError:
                continue
    return None


def source_identity(path):
    path=Path(path).resolve()
    if not path.is_file() or path.suffix.lower()!='.pcd':raise ValueError('请选择存在的 PCD 文件')
    stat=path.stat()
    captured_at = capture_time_from_name(path)
    stamp=captured_at or datetime.fromtimestamp(stat.st_mtime)
    token=f'{path}|{stat.st_size}|{stat.st_mtime_ns}'.encode('utf-8')
    return dict(pcd_path=str(path),source_file_name=path.name,scan_time=stamp.isoformat(),
                source_captured_at=captured_at.isoformat() if captured_at else None,
                file_signature=hashlib.sha256(token).hexdigest())


def _flag(value):
    return int(value) if isinstance(value,(bool,int)) and value in (0,1) else None


def build_result_fields(result):
    boards=result.get('boards') or [];first=boards[0] if boards else {}
    high=next((b for b in boards if b.get('board_label')=='label_2'),{})
    low=next((b for b in boards if b.get('board_label')=='label_3'),{})
    comp=result.get('manual_compensation') or {};dump=lambda v:json.dumps(v,ensure_ascii=False)
    corners=result.get('corner_points_xyz_mm') or []
    return dict(corners_json=dump(corners),rough_corners_json=dump(corners),
        high_low_board_flag=_flag(result.get('is_high_low_board')),
        has_front_baffle=_flag(result.get('has_front_board')),has_dunnage=_flag(result.get('has_temporary_support')),
        length=first.get('length_mm'),width=first.get('width_mm'),height=first.get('height_mean_mm'),
        front_board_length=high.get('length_mm') if low else None,
        front_board_width=high.get('width_mm') if low else None,
        front_board_height=high.get('height_mean_mm') if low else None,
        rear_board_length=low.get('length_mm'),rear_board_width=low.get('width_mm'),rear_board_height=low.get('height_mean_mm'),
        # Fixed truck_rotation is calibration; use measured board direction.
        deflection_angle=first.get('offset_angle_deg'),
        comp_axe1=comp.get('AxE1'),comp_axe2=comp.get('AxE2'),comp_ay=comp.get('Ay'),
        result_json_path=result.get('result_json_path'),segmented_cloud_path=result.get('segmented_cloud_path'),
        algorithm_result_json=dump(result))


class LidarRecordStore:
    def __init__(self, db):self.db=db

    def begin(self, path, *, source_mode, run_id=None, resume=False):
        if source_mode!='automatic':raise ValueError('手动演示不登记数据库记录')
        info=source_identity(path)
        # Snapshot the supplied workflow now. Never query latest at completion.
        values=dict(run_id=run_id,point_cloud_path=info['pcd_path'],scan_time=info['scan_time'],
                    source_captured_at=info['source_captured_at'],
                    source_mode=source_mode,source_file_name=info['source_file_name'],
                    file_signature=info['file_signature'],processing_status='queued')
        existing = (self.db.fetch('radar_measure', where='run_id=%s AND point_cloud_path=%s AND file_signature=%s',
                                  params=(run_id, info['pcd_path'], info['file_signature']),
                                  order='measure_id DESC', limit=1) if resume and run_id else [])
        measure_id = existing[0]['measure_id'] if existing else self.db.insert('radar_measure',values)
        return dict(info,measure_id=measure_id,run_id=run_id,source_mode=source_mode)

    def running(self, job):
        self.db.update('radar_measure','measure_id',job['measure_id'],{'processing_status':'running'})

    def complete(self, job, result):
        if result.get('pcd_path') and Path(result['pcd_path']).resolve()!=Path(job['pcd_path']).resolve():
            raise ValueError('点云结果与提交文件不一致，未写入其它记录')
        fields=build_result_fields(result)
        status='completed' if result.get('success') else 'partial' if result.get('boards') else 'failed'
        fields.update(processing_status=status,processing_error=None if result.get('success') else result.get('message'),
                      measured_at=datetime.now().isoformat(timespec='milliseconds'))
        self.db.update('radar_measure','measure_id',job['measure_id'],fields)

    def fail(self, job, message):
        self.db.update('radar_measure','measure_id',job['measure_id'],dict(processing_status='failed',
            processing_error=str(message),measured_at=datetime.now().isoformat(timespec='milliseconds')))

    def attach_reference(self, measure_id, payload, *, run_id=None):
        """Future communication adapter: save a packet against an explicit step.

        Accept raw dictionaries without guessing PLC offsets or coordinate
        transforms. Canonical fields, when supplied, appear beside computed data.
        """
        if not isinstance(payload,dict):raise ValueError('现场参考数据须为字典')
        rows=self.db.fetch('radar_measure',where='measure_id=%s',params=(int(measure_id),),limit=1)
        if not rows:raise ValueError('未找到对应的雷达处理记录')
        if run_id is not None and rows[0].get('run_id')!=run_id:
            raise ValueError('现场数据与目标装车流程不一致，未写入')
        data=json.dumps(payload,ensure_ascii=False,allow_nan=False)
        values={'reference_result_json':data}
        if 'hik_guide_plc_coordinates' in payload:
            guide=payload['hik_guide_plc_coordinates']
            if not isinstance(guide,list) or not all(isinstance(p,(list,tuple,dict)) for p in guide):
                raise ValueError('现场海康引导坐标须为坐标列表')
            values['hik_guide_json']=json.dumps(guide,ensure_ascii=False,allow_nan=False)
        self.db.update('radar_measure','measure_id',int(measure_id),values)
