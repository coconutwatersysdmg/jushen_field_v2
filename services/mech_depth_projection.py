"""Registered depth sampling shared by point location and metric edge comparison."""
from pathlib import Path
import json
import numpy as np
import cv2
from services.mech_geometry import DEFAULT_PROFILE,pose_matrix,decode_depth,_intrinsic


class MissingDepthError(ValueError):pass


class CalibratedDepth:
    def __init__(self,bundle,rgb_size,rotated,capture_pose=None):
        if not bundle or not bundle.get('depth_path'):raise ValueError('缺少同次采集的深度及标定数据')
        if not bundle.get('intri_param') or not bundle.get('extri_param'):
            profile=json.loads(DEFAULT_PROFILE.read_text(encoding='utf-8-sig'))
            if bundle.get('camera_id') not in (None,profile['camera_id']):raise ValueError('相机编号与当前标定不一致')
            bundle={**profile,**{k:v for k,v in bundle.items() if v is not None}}
        self.bundle=bundle;self.rgb_size=tuple(rgb_size);self.rotated=rotated;self._zmap=None;self._upright_zmap=None;self._surface_cache={}
        intri=bundle['intri_param'];extri=bundle['extri_param']
        expected_rgb=bundle.get('color_image_size') or intri.get('intrinsic_2d_camera',{}).get('image_size')
        if expected_rgb is None and DEFAULT_PROFILE.is_file():
            profile=json.loads(DEFAULT_PROFILE.read_text(encoding='utf-8-sig'))
            if profile.get('camera_id')==intri.get('camera_id'):expected_rgb=profile.get('color_image_size')
        if not expected_rgb or tuple(expected_rgb)!=self.rgb_size:raise ValueError('彩色原图尺寸与标定分辨率不一致或未配置，不能套用内参')
        if bundle.get('depth_unit','mm')!='mm':raise ValueError('深度单位与毫米接口不一致')
        for key,data_key in (('intri_path','intri_param'),('extri_path','extri_param'),('flange_path','flange_pose_xyz_wxyz_m')):
            if bundle.get(key) and json.loads(Path(bundle[key]).read_text(encoding='utf-8-sig'))!=bundle.get(data_key):
                raise ValueError('标定或拍照位文件已更新，请重新接收同步数据包')
        if intri.get('camera_id') not in (None,bundle.get('camera_id')):raise ValueError('标定与数据相机编号不一致')
        if extri.get('depthToCloud_offset'):raise ValueError('当前标定含非空分区补偿，需厂商转换接口')
        self.depth=decode_depth(bundle['depth_path'])
        expected=extri.get('segment_params',{}).get('image_size')
        if expected and tuple(expected)!=(self.depth.shape[1],self.depth.shape[0]):raise ValueError('深度尺寸与标定不一致')
        self.Kd,self.dd=_intrinsic(intri['intrinsic_3d_camera']);self.Kc,self.dc=_intrinsic(intri['intrinsic_2d_camera'])
        self.Tcd=pose_matrix(intri['intrinsic_cam3d_in_cam2d']);Tdest=pose_matrix(extri['depthInBase'])
        if extri.get('is_eye_in_hand'):
            raw=bundle.get('flange_pose_xyz_wxyz_m')
            if raw is not None:
                Tcapture=pose_matrix(raw)
                if capture_pose is not None:
                    for i,value in enumerate(capture_pose[:3]):
                        if value is not None and abs(float(value)-Tcapture[i,3])>.5:raise ValueError('PLC拍照位与同步文件位姿不一致')
                    if len(capture_pose)>3 and capture_pose[3] is not None:
                        a=np.deg2rad(float(capture_pose[3]));R=np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1.]])
                        if not np.allclose(R,Tcapture[:3,:3],atol=.005):raise ValueError('PLC拍照姿态与同步文件不一致')
            else:
                if capture_pose is None or len(capture_pose)!=4 or not np.isfinite(capture_pose).all():raise ValueError('缺少实际PLC拍照位XYZR')
                x,y,z,r=capture_pose;a=np.deg2rad(r);Tcapture=np.eye(4)
                Tcapture[:3,:3]=[[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]];Tcapture[:3,3]=[x,y,z]
            Tdest=Tcapture@Tdest
        self.Tworld_color=Tdest@np.linalg.inv(self.Tcd)

    def source_pixel(self,point):
        uv=np.asarray(point,dtype=float)
        if self.rotated:uv=np.array([uv[1],self.rgb_size[1]-1-uv[0]])
        if uv.shape!=(2,) or not np.isfinite(uv).all() or not (0<=uv[0]<self.rgb_size[0] and 0<=uv[1]<self.rgb_size[1]):
            raise ValueError('测量位置不在彩色原图内')
        return uv

    def _register_depth(self):
        width,height=self.rgb_size;zmap=np.full((height,width),np.inf,np.float32)
        # Bounded-memory reprojection: z-buffer retains the nearest visible
        # surface, never fills missing depth with an assumed pixel scale.
        for start in range(0,self.depth.shape[0],128):
            block=self.depth[start:start+128];yy,xx=np.nonzero(np.isfinite(block)&(block>0))
            if not len(xx):continue
            yy=yy+start;zz=self.depth[yy,xx].astype(float)
            pixels=np.column_stack((xx,yy)).astype(float)
            rays=cv2.undistortPoints(pixels.reshape(-1,1,2),self.Kd,self.dd).reshape(-1,2)
            points=np.column_stack((rays*zz[:,None],zz))@self.Tcd[:3,:3].T+self.Tcd[:3,3]
            points=points[points[:,2]>0]
            if not len(points):continue
            uv,_=cv2.projectPoints(points,np.zeros(3),np.zeros(3),self.Kc,self.dc)
            uv=uv.reshape(-1,2);valid=np.isfinite(uv).all(axis=1)
            uv=uv[valid];points=points[valid];xy=np.rint(uv).astype(np.int64)
            valid=(xy[:,0]>=0)&(xy[:,0]<width)&(xy[:,1]>=0)&(xy[:,1]<height)
            xy=xy[valid];np.minimum.at(zmap.ravel(),xy[:,1]*width+xy[:,0],points[valid,2])
        self._zmap=zmap

    def world_point(self,point,*,depth_point=None):
        uv=self.source_pixel(point);query=self.source_pixel(depth_point if depth_point is not None else point)
        if self._zmap is None:self._register_depth()
        x,y=query;radius=3
        x0,x1=max(0,int(np.floor(x-radius))),min(self.rgb_size[0],int(np.ceil(x+radius))+1)
        y0,y1=max(0,int(np.floor(y-radius))),min(self.rgb_size[1],int(np.ceil(y+radius))+1)
        zz=self._zmap[y0:y1,x0:x1];yy,xx=np.mgrid[y0:y1,x0:x1]
        valid=np.isfinite(zz)&((xx-x)**2+(yy-y)**2<=radius**2)
        values=zz[valid]
        if len(values)<3:raise MissingDepthError('边缘附近缺少可靠表面深度')
        if np.percentile(values,90)-np.percentile(values,10)>25:raise ValueError('边缘附近深度跨层，需复核')
        ray=cv2.undistortPoints(uv.reshape(1,1,2),self.Kc,self.dc).reshape(2)
        world=self.Tworld_color@np.r_[np.r_[ray,1.]*np.median(values),1.]
        return dict(world_xyz_mm=world[:3].tolist(),source_rgb_pixel=uv.tolist(),depth_samples=len(values),surface_depth_mm=float(np.median(values)))

    def edge_points(self,box,edge):
        x1,y1,x2,y2=map(float,box)
        if x2<=x1 or y2<=y1:raise ValueError('检测框尺寸无效')
        x=x1 if edge=='left' else x2
        inset=min(4.,(x2-x1)*.02);qx=x+inset if edge=='left' else x-inset
        points=[];reasons=[]
        for fraction in (.2,.35,.5,.65,.8):
            y=y1+(y2-y1)*fraction
            try:points.append(self.world_point([x,y],depth_point=[qx,y]))
            except MissingDepthError as exc:
                try:points.append(self._edge_plane_point([x,y],box,edge))
                except ValueError as plane_exc:reasons.append(str(exc)+'；'+str(plane_exc))
            except ValueError as exc:reasons.append(str(exc))
        if len(points)<2:raise ValueError('边缘有效采样不足：'+('；'.join(sorted(set(reasons))) or '缺少深度'))
        return points

    def _surface_depth(self,box):
        key=tuple(box)
        if key not in self._surface_cache:
            x1,y1,x2,y2=box;values=[]
            for fx in (.3,.5,.7):
                for fy in (.2,.5,.8):
                    try:values.append(self.world_point([x1+(x2-x1)*fx,y1+(y2-y1)*fy])['surface_depth_mm'])
                    except ValueError:pass
            if len(values)<3:raise ValueError('无法确认同一目标内部的表面深度')
            self._surface_cache[key]=float(np.median(values))
        return self._surface_cache[key]

    def _edge_plane_point(self,point,box,edge):
        """Bounded extrapolation of a RGB boundary onto observed local surface.

        Depth cameras commonly lose a narrow strip at silhouettes. A supported
        local plane can recover its RGB ray intersection; unsupported surfaces
        remain unavailable. The estimation and residual are retained explicitly.
        """
        if self._zmap is None:self._register_depth()
        if self._upright_zmap is None:self._upright_zmap=cv2.rotate(self._zmap,cv2.ROTATE_90_CLOCKWISE) if self.rotated else self._zmap
        zmap=self._upright_zmap
        x1,y1,x2,y2=map(float,box);x,y=point
        span=min(x2-x1,max(24.,min(120.,.15*(x2-x1))))
        ya=max(0,int(max(y1,y-max(8.,min(40.,.04*(y2-y1))))))
        yb=min(zmap.shape[0],int(min(y2,y+max(8.,min(40.,.04*(y2-y1)))))+1)
        xa=max(0,int(x1 if edge=='left' else x2-span));xb=min(zmap.shape[1],int(x1+span if edge=='left' else x2)+1)
        patch=zmap[ya:yb,xa:xb];yy,xx=np.nonzero(np.isfinite(patch))
        if len(xx)<30:raise ValueError('同一目标边缘内侧缺少局部平面支持')
        xx=xx+xa;yy=yy+ya;zz=zmap[yy,xx].astype(float)
        if np.ptp(xx)<5 or np.ptp(yy)<5:raise ValueError('局部深度覆盖不足，不能外推边缘')
        select=np.linspace(0,len(xx)-1,min(800,len(xx))).astype(int);xx,yy,zz=xx[select],yy[select],zz[select]
        uv=np.column_stack((yy,self.rgb_size[1]-1-xx)) if self.rotated else np.column_stack((xx,yy))
        rays=cv2.undistortPoints(uv.astype(float).reshape(-1,1,2),self.Kc,self.dc).reshape(-1,2)
        points=np.column_stack((rays*zz[:,None],zz));rng=np.random.default_rng(17);best=np.zeros(len(points),bool)
        for _ in range(32):
            a,b,c=points[rng.choice(len(points),3,replace=False)];normal=np.cross(b-a,c-a);length=np.linalg.norm(normal)
            if length<1e-8:continue
            normal/=length;mask=np.abs((points-a)@normal)<=4.
            if mask.sum()>best.sum():best=mask
        if best.sum()<max(30,.65*len(points)):raise ValueError('局部深度不支持稳定平面，不能外推边缘')
        fitted=points[best];center=fitted.mean(axis=0)
        reference=self._surface_depth(box)
        if abs(np.median(fitted[:,2])-reference)>max(35.,min(150.,.06*reference)):
            raise ValueError('局部平面与同一目标内部深度不一致，不能使用背景平面')
        _,_,vectors=np.linalg.svd(fitted-center,full_matrices=False);normal=vectors[-1]
        residual=np.abs((fitted-center)@normal)
        if abs(normal[2])<.2 or np.percentile(residual,95)>5:raise ValueError('局部平面倾斜或残差过大，不能外推边缘')
        uv=self.source_pixel(point);ray=np.r_[cv2.undistortPoints(uv.reshape(1,1,2),self.Kc,self.dc).reshape(2),1.]
        denominator=float(normal@ray)
        if abs(denominator)<1e-6:raise ValueError('边缘射线与局部平面平行')
        z=float(normal@center)/denominator
        if z<=0 or abs(z-np.median(fitted[:,2]))>max(50,.1*z):raise ValueError('边缘平面外推距离不可靠')
        world=self.Tworld_color@np.r_[ray*z,1.]
        return dict(world_xyz_mm=world[:3].tolist(),source_rgb_pixel=uv.tolist(),depth_samples=int(best.sum()),
            estimated_from_plane=True,plane_residual_p95_mm=float(np.percentile(residual,95)),
            method='rgb_boundary_intersection_with_supported_local_depth_plane')
