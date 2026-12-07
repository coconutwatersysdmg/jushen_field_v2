"""Keep the RGB midpoint ray fixed; borrow only a nearby surface's color Z.

This is a bounded local-depth approximation, not a fitted pallet plane. A
stable foreground patch is preferred over a deeper hole/background patch.
"""
import numpy as np
import cv2

RADIUS_STEP_PX=4
MAX_RADIUS_PX=96
LAYER_TOLERANCE_MM=15.
MIN_PATCH_POINTS=5


def locate_with_nearby_depth(projection,prediction):
    center=np.asarray([prediction['center_x'],prediction['center_y']],float)
    source=projection.source_pixel(center)
    if projection._zmap is None:projection._register_depth()
    zmap=cv2.rotate(projection._zmap,cv2.ROTATE_90_CLOCKWISE) if projection.rotated else projection._zmap
    boxes=[]
    for key in ('hole_L','hole_R'):
        box=(prediction.get(key) or {}).get('box')
        if box is not None:
            b=np.asarray(box,float)
            if b.shape!=(4,) or not np.isfinite(b).all() or b[2]<=b[0] or b[3]<=b[1]:raise ValueError('插孔区域无效')
            boxes.append(b)
    radius=MAX_RADIUS_PX
    if len(boxes)==2:radius=min(MAX_RADIUS_PX,max(24,int(np.ceil(1.5*np.median([b[3]-b[1] for b in boxes])))))
    cx,cy=center
    x0,x1=max(0,int(np.floor(cx-radius))),min(zmap.shape[1],int(np.ceil(cx+radius))+1)
    y0,y1=max(0,int(np.floor(cy-radius))),min(zmap.shape[0],int(np.ceil(cy+radius))+1)
    yy,xx=np.mgrid[y0:y1,x0:x1];depth=zmap[y0:y1,x0:x1].astype(float)
    distance2=(xx-cx)**2+(yy-cy)**2
    allowed=distance2<=radius**2
    if len(boxes)==2:
        hh=float(np.median([b[3]-b[1] for b in boxes]))
        # Search at the hole row, excluding the load above and the stationary
        # white carrier below. No material classification is involved.
        low=max(b[1] for b in boxes)+.2*hh;high=min(b[3] for b in boxes)-.2*hh
        if high<=low:low,high=cy-.3*hh,cy+.3*hh
        allowed&=(yy>=low)&(yy<=high)
        opening=np.zeros(allowed.shape,bool)
        for b in boxes:
            margin=min(.1*(b[2]-b[0]),.2*hh)
            opening|=(xx>b[0]+margin)&(xx<b[2]-margin)&(yy>b[1]+margin)&(yy<b[3]-margin)
        # The central web can overlap both detector boxes on wooden pallets.
        # Keep this narrow midpoint corridor; a nearer stable patch can still
        # supersede its depth when the corridor sees through to a rear wall.
        web=np.abs(xx-cx)<=max(3.,.2*hh)
        allowed&=~opening|web
    valid=allowed&np.isfinite(depth)&(depth>0)
    if valid.sum()<MIN_PATCH_POINTS:raise ValueError(f'中点周围{radius}px内没有可靠托盘深度')
    values=np.where(valid,depth,0).astype(np.float64)
    count=cv2.boxFilter(valid.astype(np.float64),-1,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    total=cv2.boxFilter(values,-1,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    square=cv2.boxFilter(values*values,-1,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    variance=np.maximum(0,square/np.maximum(count,1)-(total/np.maximum(count,1))**2)
    stable=valid&(count>=MIN_PATCH_POINTS)&(variance<=10.**2)
    if stable.sum()<MIN_PATCH_POINTS:raise ValueError('圆形邻域内没有连续稳定的托盘表面深度')
    sorted_z=np.sort(depth[stable]);minimum=None
    for start in np.r_[0,np.flatnonzero(np.diff(sorted_z)>1.)+1]:
        z=float(sorted_z[start]);member=stable&(depth>=z)&(depth<=z+LAYER_TOLERANCE_MM)
        if member.sum()>=MIN_PATCH_POINTS:
            components,labels,stats,_=cv2.connectedComponentsWithStats(member.astype(np.uint8),8)
            keep=np.zeros(member.shape,bool)
            for label in range(1,components):
                if stats[label,cv2.CC_STAT_AREA]>=MIN_PATCH_POINTS:keep|=labels==label
            if keep.any():minimum=z;layer=keep;break
    if minimum is None:raise ValueError('邻域深度只有孤立点或跨层噪声，未采用')
    center_x,center_y=round(cx),round(cy)
    in_roi=(x0<=center_x<x1 and y0<=center_y<y1)
    center_patch=valid&(distance2<=3.**2);center_samples=depth[center_patch]
    center_value=float(np.median(center_samples)) if len(center_samples)>=MIN_PATCH_POINTS else None
    layer_value=float(np.median(depth[layer]))
    direct=bool(in_roi and valid[center_y-y0,center_x-x0] and center_value is not None
        and abs(depth[center_y-y0,center_x-x0]-center_value)<=LAYER_TOLERANCE_MM
        and np.percentile(center_samples,90)-np.percentile(center_samples,10)<=LAYER_TOLERANCE_MM
        and abs(center_value-layer_value)<=30.)
    if direct:
        reference=center.copy();search_radius=0
    else:
        reference=None
        for search_radius in [*range(RADIUS_STEP_PX,radius,RADIUS_STEP_PX),radius]:
            eligible=layer&(distance2<=search_radius**2)
            if not eligible.any():continue
            dy,dx=np.nonzero(eligible);best=np.argmin(distance2[dy,dx])
            reference=np.array([xx[dy[best],dx[best]],yy[dy[best],dx[best]]],float);break
        if reference is None:raise ValueError('圆形搜索范围内没有可采用的表面参考点')
    patch=center_patch if direct else layer&((xx-reference[0])**2+(yy-reference[1])**2<=3.**2)
    samples=depth[patch]
    if len(samples)<3:raise ValueError('参考点周围稳定深度不足')
    spread=float(np.percentile(samples,90)-np.percentile(samples,10))
    if spread>LAYER_TOLERANCE_MM:raise ValueError('参考点附近深度跨层，未采用')
    z=float(np.median(samples))
    # Crucially, the ray uses ORIGINAL source pixels, never the reference
    # point's pixels. Color-camera depth cannot be substituted for world Z.
    ray=cv2.undistortPoints(source.reshape(1,1,2),projection.Kc,projection.dc).reshape(2)
    camera=np.r_[ray,1.]*z;world=projection.Tworld_color@np.r_[camera,1.]
    return dict(world_xyz_mm=world[:3].tolist(),camera_xyz_mm=camera.tolist(),source_rgb_pixel=source.tolist(),
        original_midpoint_upright=center.tolist(),reference_pixel_upright=reference.tolist(),
        reference_rgb_pixel=projection.source_pixel(reference).tolist(),reference_depth_mm=z,
        depth_samples=int(len(samples)),depth_borrowed=not bool(direct),search_radius_px=int(search_radius),
        max_search_radius_px=radius,depth_spread_p90_p10_mm=spread,
        method='fixed_midpoint_circular_reference_depth',approximation='nearby_color_depth_on_original_midpoint_ray')
