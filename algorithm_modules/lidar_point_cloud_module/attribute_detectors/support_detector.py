"""Temporary transition support classifier for XYZ(mm)+labels 0..4.

Returns present / absent / review / not_applicable. No file or array is edited.
Folder numbers are never used as an inference feature.
"""
from dataclasses import asdict, dataclass
from pathlib import Path
import numpy as np
from .geometry_features import measure_transition


@dataclass(frozen=True)
class SupportConfig:
    plane_inlier_fraction: float = .80
    normal_concentration: float = .80
    max_step_face_angle_deg: float = 20.
    min_spread_residual_mm: float = 35.
    object_min_length_mm: float = 80.
    object_min_width_mm: float = 150.
    object_min_height_mm: float = 60.
    object_min_voxels: int = 30
    min_valid_normals: int = 50
    min_valid_normal_fraction: float = .20
    max_deck_plane_error_mm: float = 80.

    def __post_init__(self):
        for value in (self.plane_inlier_fraction,self.normal_concentration,self.min_valid_normal_fraction):
            if not np.isfinite(value) or not 0 < value <= 1:
                raise ValueError('比例阈值必须在 (0,1] 范围内')
        for value in (self.max_step_face_angle_deg,self.min_spread_residual_mm,self.object_min_length_mm,
                      self.object_min_width_mm,self.object_min_height_mm,self.max_deck_plane_error_mm):
            if not np.isfinite(value) or value <= 0:
                raise ValueError('角度和长度阈值必须为有限正数')
        if self.object_min_voxels < 1 or self.min_valid_normals < 1:
            raise ValueError('有效点数阈值必须为正整数')


def load_txt(path):
    a=np.loadtxt(Path(path),dtype=np.float64,ndmin=2,encoding='utf-8-sig')
    if a.shape[1]!=4:
        raise ValueError('TXT 必须是四列 x y z label；坐标单位为毫米')
    return a[:,:3],a[:,3]


def classify_measurements(features, config=None):
    c=config or SupportConfig()
    f=features
    result=dict(category='review',has_temporary_support=None,requires_review=True,
                features=f,config=asdict(c))
    if max(f['high_plane_error_mm'],f['low_plane_error_mm']) > c.max_deck_plane_error_mm:
        return dict(result,reason='高板或低板高度基准不可靠，需要复核')
    patches=[p for p in f['outside_patches'] if p['points']>=c.object_min_voxels
             and p['length_mm']>=c.object_min_length_mm and p['width_mm']>=c.object_min_width_mm
             and p['height_mm']>=c.object_min_height_mm]
    # A local block must not be diluted by a much larger, flat step wall.
    if patches:
        return dict(result,category='present',has_temporary_support=True,requires_review=False,
                    evidence='connected_3d_protrusion',reason='连接面以外存在连续、具有实际长宽高的局部结构')
    n=f['middle_normals']
    if (n['concentration'] is None or n['valid_normals']<c.min_valid_normals
            or n['valid_fraction']<c.min_valid_normal_fraction):
        return dict(result,reason='可靠法向量不足，不把缺失证据直接判为没有')
    flat=f['middle_plane_inlier_fraction']>=c.plane_inlier_fraction
    concentrated=n['concentration']>=c.normal_concentration
    upright=f['face_angle_deg']<=c.max_step_face_angle_deg
    # The upper/lower lips are retained in footprint reports but are not allowed
    # to turn an otherwise dominant plain riser into a temporary object.
    if flat and concentrated and upright:
        return dict(result,category='absent',has_temporary_support=False,requires_review=False,
                    evidence='dominant_plain_riser',reason='连接处主体可由近竖直的单一薄连接面解释，法向方向集中')
    spread=f['middle_residual_p90_mm']>=c.min_spread_residual_mm
    wide_outside=f['outside_patch_max_width_mm']>=c.object_min_width_mm
    if spread and wide_outside and (not flat or not concentrated or not upright):
        return dict(result,category='present',has_temporary_support=True,requires_review=False,
                    evidence='multisurface_geometry',reason='单一台阶面不能解释连接处，存在连续的突出面或多面结构')
    return dict(result,evidence='ambiguous',reason='平面、投影与法向证据不足以一致判断，需要复核')


def detect_support(xyz, labels, config=None):
    c=config or SupportConfig()
    xyz=np.asarray(xyz,dtype=np.float64)
    labels=np.asarray(labels)
    if (xyz.ndim!=2 or xyz.shape[1]!=3 or len(xyz)==0 or labels.shape!=(len(xyz),)
            or not np.isfinite(xyz).all() or not np.isfinite(labels).all()
            or not np.isin(labels,range(5)).all()):
        raise ValueError('输入必须是有限 XYZ 及整数标签 0～4')
    if np.count_nonzero(labels==2)>=100 and np.count_nonzero(labels==3)==0 and np.count_nonzero(labels==4)==0:
        return dict(category='not_applicable',has_temporary_support=None,requires_review=False,
                    reason='仅观察到单板，没有高低板连接处',config=asdict(c))
    try:
        features=measure_transition(xyz,labels)
    except ValueError as error:
        return dict(category='review',has_temporary_support=None,requires_review=True,
                    reason=str(error),config=asdict(c))
    return classify_measurements(features,c)
