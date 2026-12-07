"""Read timestamp-matched Mech-Vision RGB-D bundles; never guess live loading slots."""
from pathlib import Path
from datetime import datetime
import json,math,re,hashlib
from functools import lru_cache

STAMP=re.compile(r'^rgb_image_(\d{8}_\d{6}_\d{3})$')


def default_demo_folder():
    return Path(__file__).resolve().parents[2]/'jushen_field_data'/'mech_demo_10rows'


@lru_cache(maxsize=512)
def _cached_json(path,size,mtime):return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def _json(path):
    stat=path.stat();return _cached_json(str(path.resolve()),stat.st_size,stat.st_mtime_ns)


def _capture_pose(raw):
    # Mech-Vision saved flange pose: XYZ in m followed by quaternion WXYZ.
    if not isinstance(raw,list) or len(raw)!=7:return None
    values=list(map(float,raw))
    if not all(math.isfinite(v) for v in values):raise ValueError('拍照位姿包含无效数值')
    qw,qx,qy,qz=values[3:];norm=math.sqrt(qw*qw+qx*qx+qy*qy+qz*qz)
    if abs(norm-1)>.01:raise ValueError('拍照位姿四元数无效')
    qw,qx,qy,qz=(q/norm for q in (qw,qx,qy,qz))
    # Do not hide tilt by silently reducing a six-axis pose to four-axis XYZR.
    yaw=math.degrees(2*math.atan2(qz,qw)) if max(abs(qx),abs(qy))<1e-6 else None
    if yaw is not None:yaw=(yaw+180)%360-180
    return [v*1000 for v in values[:3]]+[yaw]


def load_field_samples(folder):
    root=Path(folder).resolve()
    if not root.is_dir():raise ValueError('请选择现场样本目录或 -color 文件夹')
    color=next((p for p in (root,*root.parents) if p.name.endswith('-color')),None)
    # Keep sibling depth/pose/calibration lookup at the acquisition root, even
    # when a user selects the color directory or one of its dated subfolders.
    colors=[color] if color else sorted(root.glob('*-color'))
    photo_root=root if color else None
    if color:root=color.parent
    rows=[];seen=set()
    for color in colors:
        if not color.is_dir():continue
        serial=color.name[:-6]
        calibration=sorted(p for p in root.glob(serial+'-EyeInHand-*') if p.is_dir())
        if len(calibration)>1:raise ValueError('同一相机存在多套标定，请选择只含本次标定的样本目录')
        intri=calibration[0]/'intri_param.json' if calibration else None
        extri=calibration[0]/'extri_param.json' if calibration else None
        intri_data=_json(intri) if intri and intri.is_file() else None
        extri_data=_json(extri) if extri and extri.is_file() else None
        for photo in sorted((photo_root or color).rglob('*')):
            match=STAMP.fullmatch(photo.stem)
            if not photo.is_file() or photo.suffix.lower() not in ('.jpg','.jpeg','.png','.bmp') or not match:continue
            stamp=match.group(1)
            if (serial,stamp) in seen:raise ValueError('同一相机和时间戳存在多份原始彩色图，不能自动选择')
            seen.add((serial,stamp))
            depths=[p for p in (root/(serial+'-depth')).rglob('*') if p.is_file() and p.stem=='depth_image_'+stamp and p.suffix.lower() in ('.png','.tiff','.tif')]
            if len(depths)>1:raise ValueError('同一时间戳存在多份深度图，不能自动选择')
            depth=next((p for p in depths if p.is_file()),None)
            poses=list((root/(serial+'-flange_pose')).rglob(f'flange_pose_{stamp}.json'))
            if len(poses)>1:raise ValueError('同一时间戳存在多份拍照位姿，不能自动选择')
            pose=poses[0] if poses else root/(serial+'-flange_pose')/f'flange_pose_{stamp}.json'
            properties=root/'properties'/f'property_{stamp}.json'
            raw_pose=_json(pose) if pose.is_file() else None
            rows.append(dict(photo_path=str(photo),timestamp=stamp,camera_id=serial,
                depth_path=str(depth) if depth else None,flange_path=str(pose) if pose.is_file() else None,
                property_path=str(properties) if properties.is_file() else None,
                captured_at=datetime.strptime(stamp,'%Y%m%d_%H%M%S_%f').isoformat(timespec='milliseconds'),
                flange_pose_xyz_wxyz_m=raw_pose,capture_xyzr_mm_deg=_capture_pose(raw_pose),
                properties=_json(properties) if properties.is_file() else None,site_pick_xyz_mm=None,
                intri_path=str(intri) if intri and intri.is_file() else None,
                extri_path=str(extri) if extri and extri.is_file() else None,
                intri_param=intri_data,extri_param=extri_data))
    if not rows:raise ValueError('未找到原始 rgb_image_时间戳 图像；可选择采集根目录、-color 文件夹或其日期子目录')
    return sorted(rows,key=lambda row:(row['timestamp'],row['camera_id']))


def resolve_field_sample(photo):
    photo=Path(photo).resolve()
    color=next((p for p in photo.parents if p.name.endswith('-color')),None)
    if color is None:return None
    match=STAMP.fullmatch(photo.stem)
    if not match:return None
    root=color.parent;serial=color.name[:-6];stamp=match.group(1)
    copies=[p for p in color.rglob(photo.stem+'.*') if p.suffix.lower() in ('.jpg','.jpeg','.png','.bmp')]
    if len(copies)!=1:raise ValueError('同一时间戳原始彩色照片不唯一')
    calibration=[p for p in root.glob(serial+'-EyeInHand-*') if p.is_dir()]
    if len(calibration)>1:raise ValueError('同一相机存在多套标定')
    intri=calibration[0]/'intri_param.json' if calibration else None
    extri=calibration[0]/'extri_param.json' if calibration else None
    depths=[p for p in (root/(serial+'-depth')).rglob('depth_image_'+stamp+'.*') if p.suffix.lower() in ('.png','.tif','.tiff')]
    poses=list((root/(serial+'-flange_pose')).rglob('flange_pose_'+stamp+'.json'))
    if len(depths)>1 or len(poses)>1:raise ValueError('同一时间戳深度或拍照位不唯一')
    pose=poses[0] if poses else None;raw=_json(pose) if pose else None
    prop=root/'properties'/('property_'+stamp+'.json')
    return dict(photo_path=str(photo),timestamp=stamp,camera_id=serial,
        depth_path=str(depths[0]) if depths else None,flange_path=str(pose) if pose else None,
        property_path=str(prop) if prop.is_file() else None,properties=_json(prop) if prop.is_file() else None,
        captured_at=datetime.strptime(stamp,'%Y%m%d_%H%M%S_%f').isoformat(timespec='milliseconds'),
        flange_pose_xyz_wxyz_m=raw,capture_xyzr_mm_deg=_capture_pose(raw),site_pick_xyz_mm=None,
        intri_path=str(intri) if intri and intri.is_file() else None,extri_path=str(extri) if extri and extri.is_file() else None,
        intri_param=_json(intri) if intri and intri.is_file() else None,extri_param=_json(extri) if extri and extri.is_file() else None)


def bundle_signature(bundle):
    if not bundle:return None
    if not isinstance(bundle,dict):raise ValueError('同步采集元数据必须为字典')
    info={key:bundle.get(key) for key in ('camera_id','timestamp','intri_param','extri_param','flange_pose_xyz_wxyz_m')}
    for key in ('depth_path','intri_path','extri_path','flange_path'):
        path=Path(bundle[key]) if bundle.get(key) else None
        if path and path.is_file():
            stat=path.stat();info[key]=[str(path.resolve()),stat.st_size,stat.st_mtime_ns]
        else:info[key]=None
    return hashlib.sha256(json.dumps(info,sort_keys=True,allow_nan=False).encode()).hexdigest()


def record_bundle(record,phase):
    if record.get('sample_bundle'):return record['sample_bundle']
    raw=record.get(phase+'_capture_meta_json')
    value=json.loads(raw) if raw else resolve_field_sample(record[phase+'_photo_path']) if record.get(phase+'_photo_path') else None
    if value is not None and not isinstance(value,dict):raise ValueError('同步采集元数据格式错误')
    return value


def capture_context_signature(record,phase):
    info=dict(pose=[str(record.get(phase+'_capture_'+a)) for a in 'xyzr'],
        metadata=record.get(phase+'_capture_meta_json'),bundle=bundle_signature(record_bundle(record,phase)))
    return hashlib.sha256(json.dumps(info,sort_keys=True).encode()).hexdigest()
