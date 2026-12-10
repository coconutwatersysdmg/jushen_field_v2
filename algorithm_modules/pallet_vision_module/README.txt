运行核心来自 YOLO托盘检测_孔框精修交付版。仅调整包内相对导入，模型及计算参数保持交付原值。
孔识别：detect_center；货物偏移：detect_offset。输入为托盘在下的竖图，输出二维像素结果。
界面调用已由 services/pallet_vision_runtime.py 接入；深度转换由 services/mech_geometry.py 使用同步标定和实际拍照位完成，输出PLC基坐标XYZ(mm)。资料缺失或需复核时保持---，不生成虚假XYZ。
legacy_measurement.py 是新交付算法实际调用的配对测量函数，不能因文件名含 legacy 删除。

插孔双孔检测（pick 阶段）已换用整图交付模型 weights/holes_full_best.pt：
单类别 0=hole，只接受相机原始横图（宽>高），整图推理 imgsz=1280 / conf=0.25 / iou=0.7。
实测旋转成竖图后该模型检出为 0，故由 services/hole_full_detector.py 先按横图推理，
再把上下排列的双孔框映射回竖图坐标的 hole_L/hole_R 与中点（与旧 measure_holes 同构）。
SHA-256=7b59a64e2ae9b870a541dd80461cb9cdd7f011d7a56b1063662a6b428b8a39a8，大小 5602291。
旧五类别滑窗模型 weights/holes.pt 保留作回退，不再被 pick 链路调用。
监测阶段（place）仍用 weights/direct.pt 竖图链路，不受本次替换影响。
