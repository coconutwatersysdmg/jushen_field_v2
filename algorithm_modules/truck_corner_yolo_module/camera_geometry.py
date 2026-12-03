"""Spatially filtered camera XYZ and explicit same-pose multi-frame stability checks."""
import math
import numpy as np


class GeometryNotReady(ValueError):
    def __init__(self,code,message):super().__init__(message);self.code=code


def _scale(unit,scale_mm=None):
    if unit=='mm':return 1.
    if unit=='m':return 1000.
    if unit=='raw' and scale_mm is not None and math.isfinite(float(scale_mm)) and float(scale_mm)>0:return float(scale_mm)
    raise GeometryNotReady('geometry_unit_required','请明确三维数据单位；raw格式还需每个原始单位对应的毫米数')


def map_geometry_pixel(pixel,rgb_size,geometry_size,registration=None,aligned_to_rgb=False):
    u,v=map(float,pixel);rw,rh=map(int,rgb_size);gw,gh=map(int,geometry_size)
    if not all(math.isfinite(x) for x in (u,v)) or not(0<=u<rw and 0<=v<rh):raise ValueError('角点必须是原始RGB图像内的像素')
    if registration is None:
        if not aligned_to_rgb or (rw,rh)!=(gw,gh):
            raise GeometryNotReady('rgb_geometry_registration_required','需要RGB到深度/点云网格的真实配准；不按分辨率比例猜测对应位置')
        mapped=(u,v)
    elif callable(registration):mapped=registration((u,v),(rw,rh),(gw,gh))
    else:
        field=np.asarray(registration)
        if field.shape!=(rh,rw,2):raise ValueError('配准表必须为原始RGB高度×宽度×2，对应点云网格(u,v)')
        x0,y0=int(math.floor(u)),int(math.floor(v));x1,y1=min(x0+1,rw-1),min(y0+1,rh-1)
        dx,dy=u-x0,v-y0
        samples=[(field[y0,x0],(1-dx)*(1-dy)),(field[y0,x1],dx*(1-dy)),
                 (field[y1,x0],(1-dx)*dy),(field[y1,x1],dx*dy)]
        mapped=np.zeros(2,dtype=float)
        for point,weight in samples:
            if weight<=0:continue
            if not np.all(np.isfinite(point)):raise GeometryNotReady('registration_hole','该角点缺少有效RGB到点云对应关系')
            mapped+=point*weight
    mapped=np.asarray(mapped,dtype=float)
    if mapped.shape!=(2,) or not np.all(np.isfinite(mapped)) or not(0<=mapped[0]<gw and 0<=mapped[1]<gh):
        raise GeometryNotReady('registration_outside_geometry','配准后的角点不在有效三维图像内')
    return mapped


def _intrinsic_rays(intrinsics,uv,geometry_size):
    if not intrinsics:raise GeometryNotReady('intrinsics_required','毫米深度转XYZ需要该相机在此分辨率下的真实内参')
    if 'placeholder' in str(intrinsics.get('status','')).lower() or 'placeholder' in str(intrinsics.get('parameter_status','')).lower():
        raise GeometryNotReady('calibration_not_ready','占位内参不能用于现场三维坐标')
    size=intrinsics.get('image_size_px') or intrinsics.get('resolution')
    if isinstance(size,dict):size=[size.get('width'),size.get('height')]
    if size is None or list(map(int,size))!=list(map(int,geometry_size)):raise ValueError('内参分辨率必须匹配深度网格，不能复用其他尺寸的参数')
    if 'K' in intrinsics:K=np.asarray(intrinsics['K'],dtype=float)
    else:K=np.array([[intrinsics['fx'],0,intrinsics['cx']],[0,intrinsics['fy'],intrinsics['cy']],[0,0,1]],dtype=float)
    if K.shape!=(3,3) or not np.all(np.isfinite(K)) or min(K[0,0],K[1,1])<=0 or not np.allclose(K[2],[0,0,1]):raise ValueError('相机内参K无效')
    distortion=np.asarray(intrinsics.get('distortion',[]),dtype=float).reshape(-1)
    if not np.all(np.isfinite(distortion)):raise ValueError('畸变参数无效')
    model=intrinsics.get('distortion_model','opencv')
    if len(distortion) and np.any(distortion):
        import cv2
        if model=='fisheye':rays=cv2.fisheye.undistortPoints(np.asarray(uv,dtype=float).reshape(-1,1,2),K,distortion).reshape(-1,2)
        elif model in {'opencv','brown_conrady'}:rays=cv2.undistortPoints(np.asarray(uv,dtype=float).reshape(-1,1,2),K,distortion).reshape(-1,2)
        else:raise GeometryNotReady('distortion_model_not_supported','此畸变模型需由对应相机SDK转换')
        return np.column_stack([rays,np.ones(len(rays))])
    return np.linalg.solve(K,np.column_stack([uv,np.ones(len(uv))]).T).T


class CameraCoordinateProjector:
    def __init__(self,window_radius_px=3,min_points=6,max_spatial_rms_mm=3.,max_extrapolation_px=.75):
        self.radius=int(window_radius_px);self.min_points=int(min_points)
        self.max_rms=float(max_spatial_rms_mm);self.max_extrapolation=float(max_extrapolation_px)
        if self.radius<1 or self.min_points<3 or min(self.max_rms,self.max_extrapolation)<0:raise ValueError('无效的空间过滤参数')

    def project(self,pixel_xy,rgb_size_px,*,xyz_map=None,depth=None,intrinsics=None,geometry_unit=None,
                scale_mm=None,registration=None,aligned_to_rgb=False):
        if xyz_map is not None:
            grid=np.asarray(xyz_map)
            if grid.ndim!=3 or grid.shape[2]!=3:raise ValueError('有序点云必须为H×W×3，不能把无序点云直接重排')
        elif depth is not None:
            grid=np.asarray(depth)
            if grid.ndim!=2 or grid.dtype in (np.uint8,np.bool_):raise GeometryNotReady('metric_depth_required','彩色/8位深度预览不能作为真实距离')
        else:raise GeometryNotReady('geometry_required','需要同步的真实深度或有序XYZ点云')
        h,w=grid.shape[:2]
        mapped=map_geometry_pixel(pixel_xy,rgb_size_px,[w,h],registration,aligned_to_rgb)
        scale=_scale(geometry_unit,scale_mm)
        cx,cy=np.floor(mapped+.5).astype(int);r=self.radius
        x0,x1=max(0,cx-r),min(w,cx+r+1);y0,y1=max(0,cy-r),min(h,cy+r+1)
        yy,xx=np.mgrid[y0:y1,x0:x1];uv=np.column_stack([xx.ravel(),yy.ravel()]).astype(float)
        if xyz_map is not None:points=np.asarray(grid[y0:y1,x0:x1],dtype=float).reshape(-1,3)*scale
        else:
            z=np.asarray(grid[y0:y1,x0:x1],dtype=float).ravel()*scale
            points=_intrinsic_rays(intrinsics,uv,[w,h])*z[:,None]
        valid=np.all(np.isfinite(points),axis=1)&(points[:,2]>0)&(np.linalg.norm(points,axis=1)<100000.)
        uv,points=uv[valid],points[valid]
        if len(points)<self.min_points:raise GeometryNotReady('insufficient_valid_geometry','角点附近有效三维点不足')
        # Reject separated surfaces instead of averaging foreground and background.
        order=np.argsort(points[:,2]);groups=np.split(order,np.flatnonzero(np.diff(points[order,2])>40.)+1)
        groups=[g for g in groups if len(g)>=self.min_points]
        if len(groups)>1:
            center=np.flatnonzero((uv[:,0]==cx)&(uv[:,1]==cy))
            groups=[g for g in groups if len(center) and center[0] in g]
            if len(groups)!=1:raise GeometryNotReady('ambiguous_surface','角点处有多个深度表面，不能稳定选择')
        if groups:
            keep=max(groups,key=len);uv,points=uv[keep],points[keep]
        center=np.median(points,axis=0);dist=np.linalg.norm(points-center,axis=1)
        med=np.median(dist);mad=1.4826*np.median(np.abs(dist-med))
        keep=dist<=med+4*max(mad,1.)
        uv,points=uv[keep],points[keep]
        design=np.column_stack([(uv-mapped)/r,np.ones(len(uv))]);keep=np.ones(len(uv),dtype=bool)
        for _ in range(4):
            if keep.sum()<self.min_points or np.linalg.matrix_rank(design[keep])<3:raise GeometryNotReady('degenerate_geometry','局部三维点不足或接近一条线')
            coeff=np.linalg.lstsq(design[keep],points[keep],rcond=None)[0]
            residual=np.linalg.norm(points-design@coeff,axis=1)
            med=np.median(residual[keep]);mad=1.4826*np.median(np.abs(residual[keep]-med))
            next_keep=residual<=max(1.,med+3.5*max(mad,.1))
            if np.array_equal(next_keep,keep):break
            keep=next_keep
        if keep.sum()<self.min_points or np.linalg.matrix_rank(design[keep])<3:raise GeometryNotReady('insufficient_inliers','局部异常值过滤后有效点不足')
        coeff=np.linalg.lstsq(design[keep],points[keep],rcond=None)[0]
        rms=float(np.sqrt(np.mean(np.sum((points[keep]-design[keep]@coeff)**2,axis=1))))
        if rms>self.max_rms or keep.sum()/len(points)<.6:raise GeometryNotReady('noisy_geometry','局部三维数据不稳定，需重新采集')
        import cv2
        hull=cv2.convexHull(uv[keep].astype(np.float32))
        if cv2.pointPolygonTest(hull,tuple(map(float,mapped)),True)<-self.max_extrapolation:
            raise GeometryNotReady('unsupported_corner_pixel','角点不在有效点支持范围，拒绝远距离外推')
        xyz=coeff[2]
        if not np.all(np.isfinite(xyz)) or xyz[2]<=0:raise GeometryNotReady('invalid_camera_point','三维估计无效')
        return dict(success=True,camera_xyz_mm=xyz.tolist(),coordinate_frame='camera',coordinate_unit='mm',
            rgb_pixel_xy=list(map(float,pixel_xy)),geometry_pixel_xy=mapped.tolist(),
            method='organized_xyz_local_fit' if xyz_map is not None else 'metric_depth_intrinsic_local_fit',
            quality=dict(valid_points=int(len(points)),inlier_points=int(keep.sum()),spatial_rms_mm=rms,
                         spatially_filtered=True,temporal_checked=False),stable=None)


def aggregate_camera_points(results,min_frames=3,max_spread_mm=5.):
    good=[r for r in results if r.get('camera_point_ready') and r.get('camera_xyz_mm') is not None]
    if len(good)<min_frames:raise GeometryNotReady('insufficient_frames','需要同一相机、同一角点、固定拍照位姿下的至少三次有效采集')
    for key in ('camera_id','point_id','pose_id','coordinate_frame'):
        values={str(r.get(key) or '') for r in good}
        if len(values)!=1 or '' in values:raise ValueError('稳定性计算不能混用不同相机、角点、坐标系或拍照位姿')
    ids=[str(r.get('capture_id') or '') for r in good]
    if '' in ids or len(ids)!=len(set(ids)):raise ValueError('不能把同一次采集重复计入稳定性计算')
    xyz=np.asarray([r['camera_xyz_mm'] for r in good],dtype=float)
    if not np.all(np.isfinite(xyz)):raise ValueError('三维样本存在NaN/Inf')
    center=np.median(xyz,axis=0);distance=np.linalg.norm(xyz-center,axis=1)
    med=np.median(distance);mad=1.4826*np.median(np.abs(distance-med))
    limit=min(float(max_spread_mm),max(1.,med+3.5*mad));keep=distance<=limit
    if keep.sum()<min_frames or keep.sum()/len(xyz)<.6:raise GeometryNotReady('unstable_camera_point','多帧坐标分散，暂不输出稳定三维点')
    center=np.median(xyz[keep],axis=0);spread=float(np.max(np.linalg.norm(xyz[keep]-center,axis=1)))
    if spread>max_spread_mm:raise GeometryNotReady('unstable_camera_point','多帧坐标离散度超过允许范围')
    return dict(success=True,stable=True,camera_point_ready=True,camera_xyz_mm=center.tolist(),coordinate_frame=good[0]['coordinate_frame'],
                coordinate_unit='mm',camera_id=good[0]['camera_id'],point_id=good[0]['point_id'],pose_id=good[0]['pose_id'],
                quality=dict(temporal_checked=True,valid_frames=len(good),inlier_frames=int(keep.sum()),max_spread_mm=spread))
