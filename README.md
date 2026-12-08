# 现场装车作业系统

## 启动

双击外层或本目录的 `启动软件.bat`，使用软件自带 `.venv`；打开前确保 MySQL80 服务运行。
启动默认最大化；点击标题栏的还原按钮后，窗口居中，宽高约为屏幕可用区域的 70%，并保留界面所需最小尺寸。
`启动软件.bat --check` 仅检查启动导入，不连接设备或改数据库。
数据库连接支持 `JUSHEN_MYSQL_HOST/PORT/DB/USER/PASSWORD` 环境变量。

## 当前功能

- 雷达：工控机共享目录监听 → ITL 转 PCD → 卡车提取 → RANSAC 板型判断 → 单板/高低板各自模型 → 投影、边线与高度拟合 → 真实角点及尺寸结果。
- 角点精定位：最新 YOLO Pose → 图像小绿点 → 同步深度与实际 PLC 拍照 XYZR → 世界 XYZ；暂用 `camera_config/hik_hand_eye.json` 标定。
- 托盘插孔识别、货物动态监测：两页按 12 排左右位置显示实拍照片，记录实际拍照 PLC 位；插孔页另外记录现场插取 XYZ。
- 两个托盘算法已经接入：插孔识别调用 `detect_center`，动态监测调用 `detect_offset`。沿用交付的三份权重（托盘检测、ROI孔精修、货物监测）及默认640/.25参数。完整原图转正后推理，叠加结果后才生成界面缩略图。
- 数字孪生、流程、DB200 交换区、下传记录和 MySQL 记录保留。

## 现用算法与配置

- 雷达：`algorithm_modules/lidar_point_cloud_module`，单板/高低板每组 98,304 点；模型及参数保持已确认版本。
- 雷达统一算法配置：`lidar/system_config.py`；车头横线超出 ±3° 后限角重拟合、卡车 Z 轴旋转 -1°、高度取点区等原有设置不变。
- 雷达共享接收：`lidar_config/lidar_pipeline.json`；ITL 标定：`lidar_config/itl_conversion.ini`、`itl_sensor_compensation.json`。
- 角点：`algorithm_modules/truck_corner_yolo_module`，保留当前 best.pt、HIBAG 读取与二维转三维方法。
- 托盘：`algorithm_modules/pallet_vision_module`；`common/legacy_measurement.py` 是新交付算法正在调用的测量函数，属于当前核心。

## 数据接收与流程

真实文件统一保存在外层同级 `jushen_field_data/itl`、`pcd`、`hik`、`mech`。
- 雷达：工控机共享 ITL → `jushen_field_data/itl`，ITL→PCD 落到 `jushen_field_data/pcd`，自动跑算法。
- 相机：启动软件后由 `lidar_monitor` 各起一个独立进程跑 `scripts/camera_sync_hik.py`（海康）和 `scripts/camera_sync_mech.py`（梅卡），从工控机共享目录递归拉到 `jushen_field_data/hik` / `mech`，保留相对路径（日期\设备\文件）。只拷最近修改过的新文件（梅卡默认 2 小时、海康默认 24 小时；脚本 `--hours` 可调，`0`=拷全部历史），历史老文件不碰。共享拉取日志以 `[hik共享]` / `[mech共享]` 前缀实时显示在界面。
- 现场账号密码：梅卡 `MECH MIND/123456` 已写入脚本；海康 Administrator 密码从环境变量 `HIK_SMB_PASSWORD` 或 config 的 `JUSHEN_CAMERA_SHARE_PASSWORD` 传入，不写死进仓库。config 的 `JUSHEN_HIK_SHARE` / `JUSHEN_MECH_SHARE` 可覆盖脚本里的默认共享路径。
- 两台相机/雷达的本地监听不用单独开——`main.py` 启动后自动运行，新文件到 `jushen_field_data/hik|mech|itl` 会自动被识别。切成工控机内网（桌面切ip工具包）后共享拉取才会连通。

默认实时自动处理雷达新文件；手动选择真实文件用于演示，结果不入库。原始几百万点不预览，只显示最终分割结果。

“开始装车”建立流程后等待与本流程明确关联的实际记录，不再生成模拟照片、随机角点、插取点或偏差。
海康引导坐标只接受现场提供的数据。未到达的照片、PLC 拍照位或三维结果保持等待；停止后不标记为完成。
已接通的图像与点位关联、后台识别、四/八角点表格、世界 XYZ 及处理耗时显示保留。

软件启动后，默认通过西门子 S7 读取装车 2 的 DB200。连接沿用旧版“PLC 实时坐标”配置中的 IP `10.11.207.100`、机架 0、槽号 1，使用 TCP 端口 102。四个 send 区中，任一“开始处理标志”从 0 变为 1 时，程序将本轮所有有效区的完整数据作为一个批次写入 MySQL。多个标志同轮上升只保存一次，持续为 1 不重复保存。“处理完毕标志”供状态显示。八区均有效时，一个批次含八行、225 个字段值。连接参数、OPC UA 切换与查询示例见 [DB200 现场接入说明](DB200现场接入说明.md)。

海康采集入口为 `receive_hik_capture`；梅卡入口为 `receive_mech_capture(path, phase, run_id=..., row_no=..., side=..., capture_pose=[X,Y,Z,R], site_pick_pose=[X,Y,Z], captured_at=..., capture_meta=...)`。
梅卡 phase 为 pick/place，side 为 left/right；动态监测不接收现场计算结果。每排先右后左，不通过文件名猜测真实排位或阶段。

“预览现场样本”只验证显示，不运行算法、不写数据库；正式数据到达时按当前流程更新。横置梅卡图仅显示时顺时针转正，不修改源图。

预览中点击“运行本页样本算法”可明确选择插孔或监测阶段测试，结果仅在内存中；重复点击支持重跑，返回实时数据会取消尚未开始的预览任务。材质默认自动复核，可按实际底部子托盘选择木质、白塑料或黑塑料。

正式接收的照片按流程、排位与pick/place阶段自动识别和保存。右侧展示定位/偏移、复核原因和单张耗时；现场插取XYZ独立保存，不充当本软件计算结果。历史不带照片/模型/上下文签名的XYZ不作为当前定位结果。

插孔通过交付算法的复核后，读取同时间戳深度、内参、外参与实际拍照位，输出PLC基坐标XYZ(mm)。当前默认标定在 `camera_config/mech_calibration.json`，来自用户测试集2026-10-19；原彩色尺寸2000×1500、深度2048×1536。RGB和深度使用各自内参及两相机变换重投影，不按图像尺寸比例直接索引深度。深度使用Mech-Vision 8UC4浮点编码(mm)，标定位姿为米+WXYZ四元数；EyeInHand还需同步法兰位姿。模型未通过、资料缺失或版本不一致时XYZ保持---，不会合成位置。

监测模型当前输出的是货物/上层托盘的左右边缘投影偏移(px)，正值为向外超出；不会把像素写入毫米偏差字段或假造现场未反馈的监测值。

数据包支持原始拍照子文件夹，按相机+完整时间戳唯一配对。现场适配器应在RGB、深度和拍照位齐备后调用接收入口；后续补齐资料可重新提交同一张照片的capture_meta。`capture_meta`可包含depth_path、camera_id、intri_param/extri_param及flange_pose_xyz_wxyz_m；缺内外参时使用软件内当前相机标定。文件签名、模型、深度/标定或实际拍照位变化会使旧结果失效。

厂商格式依据：[内外参含义](https://community.mech-mind.com/t/topic/2457)、[深度PNG浮点编码](https://community.mech-mind.com/t/topic/1701)。当前计算使用该标定的PLC基坐标，数值精度需以现场对应插取点比对确认；不自动建立与雷达坐标系之间的新变换。

## 目录整理

旧实验室模式、重复点云算法、旧蓝托盘/OpenCV 算法、旧模型、废弃适配层、自检造数脚本、过程计划和缓存已移除。
业务数据库、现场原始文件及数据库仍引用的结果文件保留；软件目录内不保留旧代码备份。
