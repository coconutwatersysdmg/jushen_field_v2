"""Offline 2D corner recognition and optional camera XYZ conversion; no device control."""
from pathlib import Path
import argparse,json
from .detector import CornerPoseDetector
from .workflow import build_capture_plan,save_json
from .camera_pipeline import CameraCornerPipeline
from .capture_io import scan_capture_folder


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    choice=parser.add_mutually_exclusive_group(required=True)
    choice.add_argument('--image',type=Path)
    choice.add_argument('--hibag',type=Path,help='包含RGB、真实深度和内嵌标定的单帧HIBAG')
    choice.add_argument('--radar-json',type=Path)
    choice.add_argument('--captures-dir',type=Path,help='包含*_RGB、*_Depth、*_PointCloud采集组的目录')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--device',default=None)
    parser.add_argument('--depth',type=Path)
    parser.add_argument('--pointcloud',type=Path)
    parser.add_argument('--intrinsics',type=Path,help='该三维网格分辨率下的真实相机内参JSON；缺少时保持待配置')
    parser.add_argument('--registration-map',type=Path,help='RGB像素到有序点云网格(u,v)的.npy配准表')
    parser.add_argument('--geometry-unit',choices=('mm','m','raw'))
    parser.add_argument('--scale-mm',type=float)
    parser.add_argument('--aligned-to-rgb',action='store_true',default=None,help='仅在RGB与三维网格已真实对齐且尺寸一致时使用')
    args=parser.parse_args()
    if args.output.exists():raise FileExistsError('不覆盖已有结果：'+str(args.output))
    if args.radar_json:result=build_capture_plan(json.loads(args.radar_json.read_text(encoding='utf-8-sig')))
    elif args.hibag:
        result=CameraCornerPipeline(CornerPoseDetector(device=args.device)).recognize_hibag(args.hibag)
    elif args.captures_dir or args.depth or args.pointcloud:
        pipeline=CameraCornerPipeline(CornerPoseDetector(device=args.device))
        options=dict(intrinsics=args.intrinsics,registration=args.registration_map,
                     geometry_unit=args.geometry_unit,scale_mm=args.scale_mm,aligned_to_rgb=args.aligned_to_rgb)
        if args.captures_dir:result=pipeline.recognize_folder(args.captures_dir,**options)
        else:
            capture=dict(capture_id=args.image.stem,rgb_path=str(args.image),depth_path=str(args.depth) if args.depth else None,
                         pointcloud_path=str(args.pointcloud) if args.pointcloud else None)
            result=pipeline.recognize_capture(capture,**options)
    else:result=CornerPoseDetector(device=args.device).predict(args.image)
    save_json(args.output,result)
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
