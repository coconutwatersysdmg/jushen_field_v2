"""Bounded reader for the uncompressed RKH 1.1 HIBAG records verified on field captures.

Unknown encodings/layouts are rejected rather than guessed. Nothing is extracted
to the input folder. Camera calibration always comes from the same record.
"""
from dataclasses import dataclass
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
import numpy as np


class HibagFormatError(ValueError):pass


def _text(value):return bytes(value).split(b'\0',1)[0].decode('utf-8',errors='replace')


def _K(element):
    a=element.attrib
    return np.array([[float(a['fx']),0,float(a['cx'])],[0,float(a['fy']),float(a['cy'])],[0,0,1]],dtype=float)


def parse_calibration(xml_bytes,rgb_size,depth_size,profile=None):
    root=ET.fromstring(xml_bytes)
    matches=[]
    for node in root:
        camera,rgb=node.find('Camera'),node.find('RGB_Camera')
        if camera is None or rgb is None:continue
        if [int(rgb.get('img_w')),int(rgb.get('img_h'))]!=list(rgb_size):continue
        if [int(camera.get('img_w')),int(camera.get('img_h'))]!=list(depth_size):continue
        if profile and node.tag!=profile:continue
        kdepth=_K(node.find('Left_correct/Intrins'));krgb=_K(node.find('RGB/Intrins'))
        a=node.find('RGB/Distort');dist=np.array([float(a.get(k,'0')) for k in ('k1','k2','p1','p2','k3')]) if a is not None else np.zeros(5)
        rotation=node.find('Left_correct_2_RGB/RotMat');translation=node.find('Left_correct_2_RGB/TVec')
        if rotation is None or translation is None:raise HibagFormatError('HIBAG缺少校正深度相机到RGB的变换')
        R=np.array([[float(rotation.get(f'r{i}{j}')) for j in range(3)] for i in range(3)])
        t=np.array([float(translation.get(f't{i}')) for i in range(3)])
        if not np.all(np.isfinite(np.r_[kdepth.ravel(),krgb.ravel(),dist,R.ravel(),t])):raise HibagFormatError('HIBAG标定参数不是有限数值')
        if min(kdepth[0,0],kdepth[1,1],krgb[0,0],krgb[1,1])<=0 or not np.allclose(R.T@R,np.eye(3),atol=2e-4) or abs(np.linalg.det(R)-1)>2e-4:
            raise HibagFormatError('HIBAG内参或旋转矩阵无效')
        matches.append(dict(profile=node.tag,depth_K=kdepth,rgb_K=krgb,rgb_distortion=dist,R_rgb_from_depth=R,t_rgb_from_depth_mm=t))
    if not matches:raise HibagFormatError('找不到与当前RGB和深度分辨率匹配的内嵌标定')
    base=matches[0]
    for other in matches[1:]:
        if any(not np.allclose(base[k],other[k],rtol=1e-7,atol=1e-6) for k in ('depth_K','rgb_K','rgb_distortion','R_rgb_from_depth','t_rgb_from_depth_mm')):
            raise HibagFormatError('同分辨率存在多组不同标定，请明确选择profile')
    base['compatible_profiles']=[m['profile'] for m in matches]
    return base


@dataclass
class HibagFrame:
    path: Path
    rgb_bgr: np.ndarray
    depth_raw: np.ndarray
    depth_scale_mm: float
    calibration: dict
    metadata: dict

    def xyz_map_depth_mm(self):
        z=self.depth_raw.astype(np.float32)*np.float32(self.depth_scale_mm)
        y,x=np.indices(z.shape,dtype=np.float32);K=self.calibration['depth_K']
        xyz=np.stack([(x-K[0,2])/K[0,0]*z,(y-K[1,2])/K[1,1]*z,z],axis=-1)
        xyz[z<=0]=np.nan
        return xyz

    def calibration_summary(self):
        result={k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in self.calibration.items()}
        result.update(source='embedded_hibag_RGBD_CALIB',depth_scale_mm=self.depth_scale_mm,
                      rgb_size_px=[self.rgb_bgr.shape[1],self.rgb_bgr.shape[0]],
                      depth_size_px=[self.depth_raw.shape[1],self.depth_raw.shape[0]])
        return result


def read_hibag(path,*,profile=None):
    path=Path(path).expanduser().resolve(strict=True)
    if path.stat().st_size>512*1024*1024:raise HibagFormatError('HIBAG超出当前单帧读取限制')
    content=path.read_bytes();data=memoryview(content)
    if len(data)<176 or bytes(data[:4])!=b'RKH\0':raise HibagFormatError('不是受支持的HIBAG/RKH文件')
    header,version=struct.unpack_from('<II',data,4);count=struct.unpack_from('<I',data,44)[0]
    if header!=176 or version!=0x00010100 or not 1<=count<=64:raise HibagFormatError('不支持此HIBAG头版本，请使用相应版本SDK读取')
    blocks={};timestamp=None;pos=header
    for _ in range(count):
        if pos+72>len(data):raise HibagFormatError('HIBAG分块头不完整')
        kind,flags,size,raw,ts=struct.unpack_from('<IIQQQ',data,pos)
        if flags!=0 or size!=raw:raise HibagFormatError('此HIBAG采用未支持的压缩编码，需要对应厂商SDK')
        start=pos+72;end=start+size
        if end>len(data):raise HibagFormatError('HIBAG分块越界或数据被截断')
        if kind in blocks:raise HibagFormatError('当前只支持单帧HIBAG，不能猜测重复分块的配对')
        blocks[kind]=data[start:end];pos=end
        if kind==1:timestamp=ts
    if pos!=len(data):raise HibagFormatError('HIBAG尾部存在未解释的数据')
    if not all(k in blocks for k in (1,2,10)):raise HibagFormatError('HIBAG缺少图像、内嵌标定或深度尺度')
    frame=blocks[1]
    if len(frame)<36:raise HibagFormatError('HIBAG图像记录不完整')
    images={};cursor=36;number=struct.unpack_from('<I',frame,0)[0]
    if not 1<=number<=8:raise HibagFormatError('HIBAG图像数量无效')
    for _ in range(number):
        if cursor+104>len(frame):raise HibagFormatError('HIBAG图像描述头被截断')
        pixel,w,h=struct.unpack_from('<III',frame,cursor)
        raw_size=struct.unpack_from('<Q',frame,cursor+16)[0];size=struct.unpack_from('<Q',frame,cursor+32)[0]
        start=cursor+104;end=start+size
        if min(w,h)<1 or max(w,h)>32768 or end>len(frame) or raw_size!=size:raise HibagFormatError('HIBAG图像尺寸/编码无效')
        buffer=frame[start:end]
        if pixel==0x011000B8:
            if size!=w*h*2 or 'depth' in images:raise HibagFormatError('HIBAG深度数据尺寸或数量无效')
            images['depth']=np.frombuffer(buffer,dtype='<u2').reshape(h,w)
        elif pixel in (0x02180021,0x02180014,0x02180015):
            if size!=w*h*3 or 'rgb' in images:raise HibagFormatError('HIBAG彩色图数据尺寸或数量无效')
            rgb=np.frombuffer(buffer,dtype=np.uint8)
            rgb=rgb.reshape(3,h,w).transpose(1,2,0) if pixel==0x02180021 else rgb.reshape(h,w,3)
            images['rgb']=np.ascontiguousarray(rgb if pixel==0x02180015 else rgb[:,:,::-1])
        else:raise HibagFormatError(f'暂不支持HIBAG像素格式0x{pixel:08x}，不能猜测颜色/深度编码')
        cursor=end
    if cursor!=len(frame) or not {'depth','rgb'}<=images.keys():raise HibagFormatError('HIBAG图像记录未完整解析，或缺少RGB/深度')
    params=blocks[10]
    if len(params)<36:raise HibagFormatError('HIBAG单位参数块不完整')
    nparams=struct.unpack_from('<I',params,0)[0]
    if len(params)!=36+nparams*428:raise HibagFormatError('未支持的HIBAG参数布局')
    scale=None
    for i in range(nparams):
        start=36+i*428;name=_text(params[start:start+128]);typ=struct.unpack_from('<I',params,start+128)[0]
        if name=='LSLProfileCoordZUnit':
            if typ!=3:raise HibagFormatError('未支持的HIBAG深度单位字段类型')
            scale=struct.unpack_from('<f',params,start+132)[0]
    if scale is None or not np.isfinite(scale) or not 0<scale<100:raise HibagFormatError('缺少有效的原始深度到毫米转换尺度')
    calib=blocks[2]
    if len(calib)<100:raise HibagFormatError('HIBAG标定记录不完整')
    xml_len=struct.unpack_from('<I',calib,0)[0]
    if len(calib)!=100+xml_len:raise HibagFormatError('HIBAG内嵌标定长度无效')
    try:calibration=parse_calibration(bytes(calib[100:]),[images['rgb'].shape[1],images['rgb'].shape[0]],
                                    [images['depth'].shape[1],images['depth'].shape[0]],profile)
    except (ET.ParseError,AttributeError,KeyError,TypeError) as error:raise HibagFormatError('HIBAG标定结构不受支持') from error
    device=blocks.get(8);serial=_text(calib[4:100])
    model=_text(device[32:64]) if device is not None and len(device)>=64 else None
    return HibagFrame(path,images['rgb'],images['depth'],float(scale),calibration,
        dict(capture_id=path.stem,camera_id=serial,camera_model=model,source_timestamp_ms=timestamp,
             format='RKH-1.1-uncompressed',raw_rgb_is_rectified=False,
             depth_coordinate_frame='camera_left_rectified_optical',output_coordinate_frame='camera_rgb_optical'))
