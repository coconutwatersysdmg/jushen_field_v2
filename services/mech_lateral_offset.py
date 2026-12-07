"""2D-prioritized, one-direction overhang estimate using own-object depth.

Reference pixels supply color-camera Z only. The selected side boundary stays
at its detected image position. Only rotation enters the relative distance;
the absolute world origin/translation cancels. Nearby-depth borrowing is an
approximation, and a 2D ranking is not a certified metric ranking.
"""
import numpy as np
import cv2


def _box(raw):
    b=np.asarray(raw,float)
    if b.shape!=(4,) or not np.isfinite(b).all() or b[2]<=b[0] or b[3]<=b[1]:raise ValueError('检测区域无效')
    return b


def select_2d_candidate(prediction,side):
    if side not in ('left','right'):raise ValueError('缺少明确的左/右关注侧')
    b=_box(prediction.get('pallet_box'));objects=prediction.get('objects') or []
    if not any(obj.get('kind')=='cargo' for obj in objects):raise ValueError('未检出基准托盘上方的货物')
    candidates=[]
    for obj in objects:
        if obj.get('kind') not in ('cargo','upper_pallet'):continue
        q=_box(obj['box']);value=b[0]-q[0] if side=='left' else q[2]-b[2]
        candidates.append((obj,float(value)))
    return max(candidates,key=lambda pair:pair[1])


def _object_reference(projection,box,side):
    b=_box(box)
    if projection._zmap is None:projection._register_depth()
    if projection._upright_zmap is None:
        projection._upright_zmap=cv2.rotate(projection._zmap,cv2.ROTATE_90_CLOCKWISE) if projection.rotated else projection._zmap
    zmap=projection._upright_zmap;w,h=b[2]-b[0],b[3]-b[1]
    inset=min(4.,.02*w);band=min(200.,max(30.,.22*w))
    xa=b[0]+inset if side=='left' else b[2]-band
    xb=b[0]+band if side=='left' else b[2]-inset
    x0,x1=max(0,int(np.ceil(xa))),min(zmap.shape[1],int(np.floor(xb))+1)
    y0,y1=max(0,int(np.ceil(b[1]+.06*h))),min(zmap.shape[0],int(np.floor(b[3]-.06*h))+1)
    depth=zmap[y0:y1,x0:x1].astype(float)
    if depth.size==0:raise ValueError('目标内部没有可搜索的深度区域')
    valid=np.isfinite(depth)&(depth>0)
    values=np.where(valid,depth,0)
    count=cv2.boxFilter(valid.astype(float),-1,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    total=cv2.boxFilter(values,-1,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    square=cv2.boxFilter(values*values,-1,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    variance=np.maximum(0,square/np.maximum(count,1)-(total/np.maximum(count,1))**2)
    stable=valid&(count>=6)&(variance<=10.**2)
    if stable.sum()<9:raise ValueError('该目标内部缺少连续稳定的参考深度')
    # Search coherent foreground depth layers. Hole/back-wall layers and tiny
    # isolated nearer points cannot replace the object's visible front patch.
    layer=None
    for start in np.unique(np.floor(depth[stable]/10))*10:
        mask=stable&(depth>=start)&(depth<=start+20.)
        if mask.sum()<9:continue
        n,labels,stats,_=cv2.connectedComponentsWithStats(mask.astype(np.uint8),8)
        keep=np.zeros(mask.shape,bool)
        for label in range(1,n):
            if stats[label,cv2.CC_STAT_AREA]>=9:keep|=labels==label
        if keep.any():layer=keep;break
    if layer is None:raise ValueError('该目标内部深度仅有孤立点，未采用')
    yy,xx=np.mgrid[y0:y1,x0:x1];edge_x=b[0] if side=='left' else b[2];center_y=(b[1]+b[3])/2
    dy,dx=np.nonzero(layer);distance=(xx[dy,dx]-edge_x)**2+(yy[dy,dx]-center_y)**2
    best=int(np.argmin(distance));ref=np.array([xx[dy[best],dx[best]],yy[dy[best],dx[best]]],float)
    patch=layer&((xx-ref[0])**2+(yy-ref[1])**2<=3.**2);samples=depth[patch]
    if len(samples)<3:raise ValueError('参考点周围表面深度不足')
    spread=float(np.percentile(samples,90)-np.percentile(samples,10))
    if spread>15.:raise ValueError('参考点周围深度跨层，未采用')
    z=float(np.median(samples));edge=[float(edge_x),float(ref[1])]
    return dict(reference_depth_mm=z,reference_pixel_upright=ref.tolist(),edge_pixel_upright=edge,
        depth_samples=int(len(samples)),depth_spread_p90_p10_mm=spread,
        depth_borrowed=bool(abs(ref[0]-edge_x)>.5),reference_distance_px=float(np.sqrt(distance[best])),
        search_region_upright=[x0,y0,x1,y1])


def _ray(projection,pixel):
    source=projection.source_pixel(pixel)
    ray=np.r_[cv2.undistortPoints(source.reshape(1,1,2),projection.Kc,projection.dc).reshape(2),1.]
    if not np.isfinite(ray).all():raise ValueError('像素射线换算无效，请检查标定')
    return ray


def measure_lateral_candidate(prediction,bundle,rgb_size,rotated,capture_pose=None,*,focus_edge=None):
    side=focus_edge
    result=dict(world_ready=False,status='not_ready',coordinate_frame='plc_base',unit='mm',focus_edge=side,
        method='two_d_candidate_lateral_depth_estimate',selection_basis='largest_focused_2d_protrusion',
        candidate_offset_mm=None,candidate_outward_mm=None,selected_object_key=None,objects=[],
        reference_object_keys=[],max_outward_mm=None,observed_max_outward_mm=None,max_outward_complete=False,
        has_outward=None,contains_plane_estimates=False,
        approximation='own-object reference depth at fixed side pixel; 2D candidate is not a certified 3D maximum')
    try:
        if not prediction.get('pallet_box'):raise ValueError(prediction.get('failure_reason') or '缺少随货托盘基准')
        selected,pixel_offset=select_2d_candidate(prediction,side)
        result.update(selected_object_key=selected['key'],selected_object_kind=selected['kind'],selected_object_index=selected.get('index'),
            two_d_protrusion_px=pixel_offset,two_d_candidates_count=len(prediction['objects']))
        from services.mech_depth_projection import CalibratedDepth
        projection=CalibratedDepth(bundle,rgb_size,rotated,capture_pose)
        try:baseline=_object_reference(projection,prediction['pallet_box'],side)
        except ValueError as exc:raise ValueError('基准托盘：'+str(exc)) from exc
        baseline.update(box=prediction['pallet_box'],object_class=prediction.get('baseline_class'))
        result['baseline']=baseline;result['reference_object_keys'].append('baseline')
        try:target=_object_reference(projection,selected['box'],side)
        except ValueError as exc:raise ValueError('二维候选对象：'+str(exc)) from exc
        result['reference_object_keys'].append(selected['key'])
        rotation=projection.Tworld_color[:3,:3]
        box=_box(prediction['pallet_box']);y=baseline['edge_pixel_upright'][1]
        # A direction needs two image rays but only ONE internal reference Z.
        # Neither the opposite baseline edge nor its depth needs to be valid.
        delta=(_ray(projection,[box[2],y])-_ray(projection,[box[0],y]))*baseline['reference_depth_mm']
        lateral=rotation@delta;lateral[2]=0;length=float(np.linalg.norm(lateral))
        if length<1e-6:raise ValueError('无法确定基准托盘的水平宽度方向')
        lateral/=length;camera_axis=rotation.T@lateral
        base_value=float(camera_axis@_ray(projection,baseline['edge_pixel_upright']))*baseline['reference_depth_mm']
        target_value=float(camera_axis@_ray(projection,target['edge_pixel_upright']))*target['reference_depth_mm']
        signed=base_value-target_value if side=='left' else target_value-base_value
        if abs(signed)<1e-8:signed=0.
        outward=max(0.,signed)
        target.update(key=selected['key'],kind=selected['kind'],index=selected.get('index'),box=selected['box'],
            selected=True,success=True,offset_mm=signed,outward_mm=outward,estimated_from_reference_depth=True,
            left_offset_mm=signed if side=='left' else None,right_offset_mm=signed if side=='right' else None,
            message='保留检测边界，仅借用本目标内部深度，估算宽度方向分量')
        result.update(world_ready=True,status='ready',objects=[target],candidate_offset_mm=signed,candidate_outward_mm=outward,
            lateral_axis_world=lateral.tolist(),has_outward=bool(outward>0),observed_max_outward_mm=outward,
            worst_object_key=selected['key'] if outward>0 else None,worst_object_kind=selected['kind'] if outward>0 else None,
            worst_object_index=selected.get('index') if outward>0 else None,
            message='二维筛选最大外伸候选；仅估算该对象对基准托盘的横向距离，未验证其他对象的三维排序')
        if len(prediction['objects'])==1:result.update(max_outward_mm=outward,max_outward_complete=True)
    except (ValueError,KeyError,TypeError,OSError,cv2.error) as exc:result['message']=str(exc)
    return result
