卡车角点模型与相机三维模块

当前 model/best.pt 为2026-12-03重点角点微调模型。推理沿用原图输入、imgsz=960、rect=True、conf=0.1、iou=0.45；自动等比例缩放和补边，返回原始RGB像素坐标。读取Pose关键点，不取检测框中心。模型按需加载、复用，导入模块不会操作设备。

独立流程：原始RGB → YOLO二维角点 → 对应深度/有序点云 → 相机XYZ(mm) → 可选固定拍照位姿多帧稳定性检查。
本次范围到相机坐标。保留旧的GuidedCornerWorkflow、软件兼容适配器和雷达引导接口，不修改其他模块、WORLD转换、PLC或运动流程。

现场文件格式
scan_capture_folder(folder) 自动按同一前缀配对：
  HiBag_..._RGB.jpg
  HiBag_..._Depth.bmp
  HiBag_..._PointCloud.ply
允许缺失某类文件，结果会标明缺项。PLY读取保留无效点的原始索引，不删除NaN/零点后错误重排。

已核对 test1/角点测试20261021/转换后：6组；RGB=3200×1944；Depth.bmp=1264×1152、uint8三通道；PLY=1456128个XYZ点，等于1264×1152。
该Depth.bmp按深度预览处理，不能将灰度/颜色当毫米。实际三维入口读取配套PLY。RGB和点云网格分辨率不同，需要真实RGB→点云网格对应关系；代码不会按宽高比例猜测配准，也不会使用软件中其他相机的占位内参。

接口
from algorithm_modules.truck_corner_yolo_module import CameraCornerPipeline,scan_capture_folder
pipeline = CameraCornerPipeline()
captures = scan_capture_folder(r"现场导出目录")
result = pipeline.recognize_capture(captures[0])
当前未填写配准/单位时：detection_success表示二维结果；camera_point_ready=False、camera_xyz_mm=None，status/message说明三维所缺参数。

实际参数准备好后：
result = pipeline.recognize_capture(
    capture,
    geometry_unit="mm",
    registration=rgb_to_pointcloud_uv_map,
)
配准表为原始RGB高×宽×2的.npy/数组，内容是点云网格(u,v)，由相机SDK或真实标定生成；也支持回调 registration(pixel_xy,rgb_size_px,geometry_size_px)。相机坐标直接来自有序XYZ点云，不需要另填针孔内参。
只有在RGB与三维网格已真实对齐、尺寸也一致时，才可显式 aligned_to_rgb=True。

对于真正的二维数值深度图（16位PNG、浮点深度、.npy）：还需传 intrinsics，包含 K 或 fx/fy/cx/cy、resolution=[宽,高]、distortion及真实标定状态。内参分辨率匹配深度网格；支持常规OpenCV/Brown或显式fisheye模型。
geometry_unit 可为mm/m；raw时必须同时给出scale_mm（每个原始数值单位对应的毫米数）。config.json中实际单位、intrinsics、registration均暂留null，未填入虚构标定数值。

三维质量
局部窗口剔除无效值和离群点，进行亚像素位置的局部XYZ拟合，报告内点数量与空间残差。多表面无法选择、有效点不足、局部残差过大或需要远距离外推时，不输出有效三维点。
单帧返回空间过滤后的XYZ，stable=None，未宣称完成时间稳定性验证。
recognize_stable(captures, ...) 要求至少3次不同采集；每条记录须含相同camera_id、point_id、pose_id，capture_id和RGB文件不能重复。仅用于同一角点、相机固定不动时的重复采集；不同机器人位置或不同角点应分别建立pose_id/point_id。输出多帧中值、离群帧剔除、离散度及stable状态。

纯离线命令（在软件根目录）：
python -m algorithm_modules.truck_corner_yolo_module --image "原始照片.jpg" --output "二维结果.json"
python -m algorithm_modules.truck_corner_yolo_module --captures-dir "现场导出目录" --output "采集组结果.json"
可选 --device cpu、--intrinsics "真实内参.json"、--registration-map "真实配准表.npy"、--geometry-unit mm、--scale-mm 数值。
旧 --radar-json 引导计划导出命令保持可用。

依赖沿用torch、ultralytics、numpy、opencv-python。没有增加硬件连接或自动采图；现场三维精度仍需实际配准、真实数据和固定拍照位姿验收。


2026-12-03更新：优先直接读取.hibag
pipeline.recognize_hibag(r"HiBag_....hibag")
也支持 pipeline.recognize_capture(r"HiBag_....hibag")、含hibag_path的采集字典，以及recognize_folder。
不需要转换JPG/BMP/PLY，不落盘中间图片。同文件自动解析RGB、16位真实深度、深度毫米尺度、内嵌RGB/校正左相机内参、RGB畸变和校正左→RGB变换。
输出坐标系明确为camera_rgb_optical，XYZ毫米：+X向图像右、+Y向图像下、+Z向相机前方；不是WORLD或机械臂坐标。
深度按校正左相机内参恢复三维，经文件内旋转平移投影到原始RGB，进行可见性和局部平面过滤，并通过RGB角点射线求三维交点。不是按RGB/深度分辨率比例对应像素。
三维深度孔洞、无局部支撑、多表面或噪声过大时保留二维点，三维给出未就绪状态；单帧不声称通过时间稳定性验证。
当前读取器明确支持现场已核对的RKH1.1未压缩单帧、16位深度、RGB平面/打包格式。遇到未知版本、压缩或像素格式会报错，不猜测解析；此时需要相应厂商SDK适配。
旧的RGB/PLY接口继续保留。同目录同前缀同时有HIBAG与导出图片时只处理HIBAG，避免重复。
单文件命令：
python -m algorithm_modules.truck_corner_yolo_module --hibag "采集.hibag" --output "角点相机XYZ.json"
目录命令仍为 --captures-dir "现场目录" --output "结果.json"。
HIBAG内嵌相机参数是该采集数据的工厂标定，和相机到WORLD/机械臂的安装外参是两回事。本次没有设置或修改WORLD/手眼标定，也没有联动硬件。
