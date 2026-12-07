运行核心来自 YOLO托盘检测_孔框精修交付版。仅调整包内相对导入，模型及计算参数保持交付原值。
孔识别：detect_center；货物偏移：detect_offset。输入为托盘在下的竖图，输出二维像素结果。
界面调用已由 services/pallet_vision_runtime.py 接入；深度转换由 services/mech_geometry.py 使用同步标定和实际拍照位完成，输出PLC基坐标XYZ(mm)。资料缺失或需复核时保持---，不生成虚假XYZ。
legacy_measurement.py 是新交付算法实际调用的配对测量函数，不能因文件名含 legacy 删除。
