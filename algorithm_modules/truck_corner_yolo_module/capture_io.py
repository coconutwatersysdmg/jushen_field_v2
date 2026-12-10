"""Read grouped field exports without treating a colored depth preview as metric depth."""
from pathlib import Path
import json
import numpy as np


def read_image(path):
    import cv2
    path=Path(path)
    image=cv2.imdecode(np.fromfile(path,dtype=np.uint8),cv2.IMREAD_UNCHANGED)
    if image is None:raise ValueError(f'无法读取图片：{path}')
    return image


def load_hik_batch_xyz(capture, rgb_size, intrinsics):
    """Read a field HALCON XYZ TIFF and verify its scale and pixel registration."""
    import cv2

    xyz_path = capture.get('xyz_map_path')
    if not xyz_path or Path(xyz_path).suffix.lower() not in ('.tif', '.tiff'):
        raise ValueError('缺少同拍 XYZ 浮点 TIFF')
    if not capture.get('depth_path'):
        raise ValueError('缺少同拍 Depth，无法核实 XYZ 的毫米尺度')

    # The TIFF stores (X, Y, Z) in its three file channels. OpenCV decodes
    # color TIFFs in reverse channel order. Preserve signed floating-point data.
    bgr = read_image(xyz_path)
    if bgr.dtype != np.float32 or bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError('XYZ TIFF 需要三个浮点坐标通道')
    xyz = bgr[:, :, ::-1]
    height, width = xyz.shape[:2]
    depth = read_image(capture['depth_path'])
    if (list(rgb_size) != [width, height] or depth.shape != (height, width)
            or depth.dtype != np.uint16):
        raise ValueError('强度图、三通道 XYZ 与 16 位 Depth 的网格不一致')

    # Inspect independent samples from across the shot. A matching array size
    # alone cannot distinguish camera/world coordinates or prove millimetres.
    ys = np.arange(0, height, max(1, height // 64))
    xs = np.arange(0, width, max(1, width // 64))
    u, v = np.meshgrid(xs, ys)
    points = xyz[v, u]
    raw = depth[v, u]
    valid = np.isfinite(points).all(axis=2) & (points[:, :, 2] > 0) & (raw > 0)
    points = points[valid].astype(float)
    pixels = np.column_stack((u[valid], v[valid]))
    if len(points) < 6 or np.linalg.matrix_rank(pixels - pixels.mean(axis=0)) < 2:
        raise ValueError('同拍有效 XYZ/Depth 样本不足，无法核实配准和单位')
    # Field HIBAG LSLProfileCoordZUnit is 0.025 mm/count. This export must
    # independently agree with the capture's Depth before it can use that unit.
    if np.quantile(np.abs(points[:, 2] - raw[valid] * 0.025), 0.95) > 0.05:
        raise ValueError('XYZ 的 Z 与同拍 Depth 毫米尺度不符')
    k = np.array([[intrinsics['fx'], 0., intrinsics['cx']],
                  [0., intrinsics['fy'], intrinsics['cy']], [0., 0., 1.]])
    dist = np.asarray(intrinsics.get('distortion', []), dtype=float)
    uv, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), k, dist if dist.size else None)
    residual = np.linalg.norm(uv.reshape(-1, 2) - pixels, axis=1)
    if not np.isfinite(residual).all() or np.quantile(residual, 0.95) > 1.:
        raise ValueError('XYZ 经本机 RGB 标定回投后与原图像素不符')
    return xyz


def scan_capture_folder(folder):
    folder=Path(folder).expanduser().resolve(strict=True)
    files={p.stem.casefold():p for p in folder.iterdir() if p.is_file()}
    captures=[]
    bag_stems=set()
    for path in sorted(folder.iterdir()):
        if path.is_file() and path.suffix.lower()=='.hibag':
            captures.append(dict(capture_id=path.stem,hibag_path=str(path)))
            bag_stems.add(path.stem.casefold())
    for path in sorted(folder.iterdir()):
        if not path.is_file() or not path.stem.casefold().endswith('_rgb'):continue
        if path.suffix.lower() not in {'.jpg','.jpeg','.png','.bmp','.tif','.tiff'}:continue
        capture_id=path.stem[:-4]
        if capture_id.casefold() in bag_stems:continue
        depth=files.get((capture_id+'_Depth').casefold())
        cloud=files.get((capture_id+'_PointCloud').casefold())
        captures.append(dict(capture_id=capture_id,rgb_path=str(path),
            depth_path=str(depth) if depth else None,pointcloud_path=str(cloud) if cloud else None))
    return captures


def load_organized_ply(path,grid_shape):
    """Preserve every vertex, including NaN/zero entries, to retain pixel indexing."""
    if grid_shape is None:raise ValueError('PLY需要明确的点云网格尺寸，不能猜测二维像素对应关系')
    height,width=map(int,grid_shape)
    types={'float':'f4','float32':'f4','double':'f8','float64':'f8','uchar':'u1','uint8':'u1',
           'char':'i1','int8':'i1','short':'i2','ushort':'u2','int':'i4','uint':'u4'}
    with Path(path).open('rb') as stream:
        if stream.readline().strip()!=b'ply':raise ValueError('无效的PLY文件')
        fmt=None;count=None;properties=[];element=None
        for _ in range(256):
            line=stream.readline()
            if not line:raise ValueError('PLY文件头不完整')
            parts=line.decode('ascii').strip().split()
            if not parts:continue
            if parts[0]=='format':fmt=parts[1]
            elif parts[0]=='element':
                element=parts[1]
                if element=='vertex':count=int(parts[2])
            elif parts[0]=='property' and element=='vertex':
                if len(parts)!=3 or parts[1] not in types:raise ValueError('不支持该PLY顶点属性格式')
                properties.append((parts[2],types[parts[1]]))
            elif parts[0]=='end_header':break
        else:raise ValueError('PLY文件头过长')
        if count!=height*width or min(height,width)<1:raise ValueError('PLY点数与点云网格尺寸不一致，无法建立像素索引')
        if not {'x','y','z'}.issubset(name for name,_ in properties):raise ValueError('PLY缺少XYZ')
        if fmt in {'binary_little_endian','binary_big_endian'}:
            endian='<' if fmt=='binary_little_endian' else '>'
            dtype=np.dtype([(name,endian+kind) for name,kind in properties])
            values=np.fromfile(stream,dtype=dtype,count=count)
            if len(values)!=count:raise ValueError('PLY顶点数据不完整')
            xyz=np.column_stack([values[axis] for axis in ('x','y','z')])
        elif fmt=='ascii':
            names=[name for name,_ in properties]
            xyz=np.loadtxt(stream,max_rows=count,usecols=[names.index(axis) for axis in ('x','y','z')],ndmin=2)
            if len(xyz)!=count:raise ValueError('PLY顶点数据不完整')
        else:raise ValueError('不支持的PLY格式')
    return xyz.reshape(height,width,3)


def load_xyz_map_json(path, shape=None):
    """现场 XYZ 导出：JSON 按坐标网格解析；图片/其他格式返回 None 不报错。

    2026-12-09 现场截图确认 XYZ 目录里是彩色图片（有缩略图），不是 JSON。
    图片只留作配套文件存路径，不参与几何计算；世界坐标改用 Depth+PLY 或
    手眼标定换算。只有 .json / 无后缀且能解析成 JSON 的才当坐标图。
    """
    path = Path(path)
    if path.suffix.lower() not in ('', '.json', '.txt'):
        return None
    try:
        raw=json.loads(path.read_text(encoding='utf-8-sig'))
    except (ValueError, UnicodeDecodeError, OSError):
        return None
    data=raw
    shape=None
    if isinstance(raw,dict):
        shape=raw.get('shape') or raw.get('resolution') or shape
        for key in ('xyz_map','xyz','data','points','vertices'):
            if key in raw:
                data=raw[key]
                break
        else:
            raise ValueError('XYZ JSON 缺少坐标数组字段（xyz_map/xyz/data/points/vertices）')
    xyz=np.asarray(data,dtype=float)
    if xyz.ndim==1:
        if xyz.size%3:raise ValueError('XYZ JSON 一维数组长度不是 3 的倍数')
        xyz=xyz.reshape(-1,3)
    if xyz.ndim!=3 or xyz.shape[-1]!=3:
        if shape and xyz.ndim==2 and xyz.shape[-1]==3:
            height,width=map(int,shape[:2])
            if xyz.shape[0]==height*width:
                xyz=xyz.reshape(height,width,3)
        elif shape and xyz.ndim==1 and xyz.size==int(shape[0])*int(shape[1])*3:
            height,width=map(int,shape[:2])
            xyz=xyz.reshape(height,width,3)
        else:
            raise ValueError('XYZ JSON 无法还原为按像素索引的 (高,宽,3) 网格')
    return xyz


def load_capture_geometry(capture):
    depth=capture.get('depth');preview=False;shape=capture.get('pointcloud_grid_shape')
    if capture.get('depth_path'):
        path=Path(capture['depth_path'])
        depth=np.load(path,allow_pickle=False) if path.suffix.lower()=='.npy' else read_image(path)
    if depth is not None:
        depth=np.asarray(depth)
        if depth.ndim not in (2,3):raise ValueError('深度图维度无效')
        shape=tuple(depth.shape[:2]);preview=depth.ndim!=2 or depth.dtype==np.uint8
    xyz=capture.get('xyz_map')
    if xyz is None and capture.get('xyz_map_path'):
        xyz=load_xyz_map_json(capture['xyz_map_path'],shape)  # 图片返回 None，继续走 PLY/Depth
    cloud=capture.get('pointcloud_path')
    if xyz is None and cloud:
        cloud=Path(cloud)
        xyz=np.load(cloud,allow_pickle=False) if cloud.suffix.lower()=='.npy' else load_organized_ply(cloud,shape)
    if xyz is not None:xyz=np.asarray(xyz)
    return dict(xyz_map=xyz,depth=None if preview else depth,
                depth_preview_only=preview,geometry_grid_shape=list(xyz.shape[:2]) if xyz is not None else list(shape) if shape else None)
