"""Read grouped field exports without treating a colored depth preview as metric depth."""
from pathlib import Path
import numpy as np


def read_image(path):
    import cv2
    path=Path(path)
    image=cv2.imdecode(np.fromfile(path,dtype=np.uint8),cv2.IMREAD_UNCHANGED)
    if image is None:raise ValueError(f'无法读取图片：{path}')
    return image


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
    cloud=capture.get('pointcloud_path')
    if xyz is None and cloud:
        cloud=Path(cloud)
        xyz=np.load(cloud,allow_pickle=False) if cloud.suffix.lower()=='.npy' else load_organized_ply(cloud,shape)
    if xyz is not None:xyz=np.asarray(xyz)
    return dict(xyz_map=xyz,depth=None if preview else depth,
                depth_preview_only=preview,geometry_grid_shape=list(xyz.shape[:2]) if xyz is not None else list(shape) if shape else None)
