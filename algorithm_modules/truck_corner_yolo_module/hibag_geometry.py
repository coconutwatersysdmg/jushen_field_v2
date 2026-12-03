"""Project synchronized rectified-depth samples into the original RGB camera."""
import numpy as np
from .camera_geometry import GeometryNotReady


class HibagCameraProjector:
    def __init__(self,window_radius_px=8.,min_points=6,max_spatial_rms_mm=3.,max_nearest_px=4.,max_extrapolation_px=1.5):
        self.radius=float(window_radius_px);self.min_points=int(min_points)
        self.max_rms=float(max_spatial_rms_mm);self.max_nearest=float(max_nearest_px);self.max_extrapolation=float(max_extrapolation_px)
        if min(self.radius,self.max_rms,self.max_nearest)<=0 or self.min_points<3:raise ValueError('无效的HIBAG空间过滤参数')

    def project(self,frame,pixel_xy):
        import cv2
        pixel=np.asarray(pixel_xy,dtype=float);height,width=frame.rgb_bgr.shape[:2]
        if pixel.shape!=(2,) or not np.all(np.isfinite(pixel)) or not(0<=pixel[0]<width and 0<=pixel[1]<height):raise ValueError('HIBAG角点必须位于原始RGB图像内')
        xyz=frame.xyz_map_depth_mm().reshape(-1,3)
        valid=np.all(np.isfinite(xyz),axis=1)&(xyz[:,2]>0)
        indices=np.flatnonzero(valid);xyz=xyz[valid].astype(float)
        if len(xyz)<self.min_points:raise GeometryNotReady('insufficient_valid_geometry','HIBAG有效深度点不足')
        c=frame.calibration
        # The embedded transform is rectified-left -> RGB, not WORLD.
        xyz=xyz@c['R_rgb_from_depth'].T+c['t_rgb_from_depth_mm']
        positive=xyz[:,2]>0;xyz,indices=xyz[positive],indices[positive]
        uv=cv2.projectPoints(xyz.reshape(-1,1,3),np.zeros(3),np.zeros(3),c['rgb_K'],c['rgb_distortion'])[0].reshape(-1,2)
        squared=np.sum((uv-pixel)**2,axis=1)
        local=np.isfinite(squared)&(squared<=self.radius**2)
        xyz,uv,indices=xyz[local],uv[local],indices[local]
        if len(xyz)<self.min_points:raise GeometryNotReady('insufficient_rgb_depth_support','RGB角点附近没有足够的对应深度点')
        # Z-buffer: retain the nearer sample where multiple surfaces project to
        # the same RGB pixel, rather than blending foreground and background.
        cell=np.floor(uv+.5).astype(np.int64);order=np.argsort(xyz[:,2],kind='stable')
        _,unique=np.unique(cell[order],axis=0,return_index=True);chosen=order[unique]
        xyz,uv,indices=xyz[chosen],uv[chosen],indices[chosen]
        nearest=int(np.argmin(np.sum((uv-pixel)**2,axis=1)));nearest_distance=float(np.linalg.norm(uv[nearest]-pixel))
        if nearest_distance>self.max_nearest:raise GeometryNotReady('rgb_depth_hole','RGB角点处缺少接近的深度支持，拒绝远距离补点')
        surface=np.abs(xyz[:,2]-xyz[nearest,2])<=40.
        xyz,uv,indices=xyz[surface],uv[surface],indices[surface]
        if len(xyz)<self.min_points:raise GeometryNotReady('insufficient_surface_support','角点最近深度表面的有效点不足')
        n=len(xyz);rng=np.random.default_rng(42);best=None;best_score=(-1,-float('inf'))
        for _ in range(64):
            sample=xyz[rng.choice(n,3,replace=False)];normal=np.cross(sample[1]-sample[0],sample[2]-sample[0]);length=np.linalg.norm(normal)
            if length<1e-8:continue
            normal/=length;residual=np.abs((xyz-sample[0])@normal);keep=residual<=min(1.5,self.max_rms)
            if keep.sum()<self.min_points:continue
            score=(int(keep.sum()),-float(np.mean(residual[keep])))
            if score>best_score:best_score=score;best=keep
        if best is None or best.sum()/n<.6:raise GeometryNotReady('ambiguous_depth_surface','角点周围有多个表面或深度噪声，无法稳定估计')
        points=xyz[best];pixels=uv[best];center=points.mean(0)
        _,singular,vectors=np.linalg.svd(points-center,full_matrices=False)
        if len(singular)<3 or singular[1]<1e-5:raise GeometryNotReady('degenerate_geometry','角点附近深度点接近一条线')
        normal=vectors[-1];residual=(points-center)@normal;rms=float(np.sqrt(np.mean(residual**2)))
        if rms>self.max_rms:raise GeometryNotReady('noisy_geometry','角点附近三维平面残差过大')
        hull=cv2.convexHull(pixels.astype(np.float32))
        if cv2.pointPolygonTest(hull,tuple(map(float,pixel)),True)<-self.max_extrapolation:
            raise GeometryNotReady('unsupported_corner_pixel','角点在有效深度支持区域外，不能稳定外推')
        ray=cv2.undistortPoints(pixel.reshape(1,1,2),c['rgb_K'],c['rgb_distortion']).reshape(2)
        ray=np.r_[ray,1.];denominator=float(normal@ray)
        if abs(denominator)<.05:raise GeometryNotReady('grazing_surface','观察射线与表面接近平行，深度估计不稳定')
        point=ray*(float(normal@center)/denominator)
        if not np.all(np.isfinite(point)) or point[2]<=0 or abs(point[2]-np.median(points[:,2]))>40:
            raise GeometryNotReady('invalid_camera_point','射线和平面交点不受局部深度支持')
        projected=cv2.projectPoints(point.reshape(1,1,3),np.zeros(3),np.zeros(3),c['rgb_K'],c['rgb_distortion'])[0].reshape(2)
        reprojection=float(np.linalg.norm(projected-pixel))
        if reprojection>.05:raise GeometryNotReady('reprojection_failed','相机XYZ回投影未通过一致性检查')
        cloud_height,cloud_width=frame.depth_raw.shape
        iy,ix=np.unravel_index(indices[best],(cloud_height,cloud_width))
        return dict(success=True,camera_xyz_mm=point.tolist(),coordinate_frame='camera_rgb_optical',coordinate_unit='mm',
            rgb_pixel_xy=pixel.tolist(),depth_support_pixel_mean=[float(ix.mean()),float(iy.mean())],
            method='hibag_embedded_calibration_rgb_ray_local_plane',stable=None,
            quality=dict(valid_points=n,inlier_points=int(best.sum()),spatial_rms_mm=rms,
                nearest_depth_sample_px=nearest_distance,reprojection_error_px=reprojection,
                spatially_filtered=True,temporal_checked=False),
            calibration_source='same_hibag_RGBD_CALIB',calibration_profile=c['profile'])
