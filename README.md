# 现场装车作业系统 v2

## 启动

1. 启动 MySQL，准备好库 `jushen_field_test`。
2. 安装依赖：PySide6、PyMySQL、numpy、opencv-python、torch 等（雷达算法依赖老项目同款环境）。
3. 在项目根目录运行：

   ```bash
   python main.py
   ```

   默认 `RUNTIME_MODE=simulation`，无需 bat、无需额外参数。连接参数可用 `JUSHEN_MYSQL_HOST/PORT/DB/USER/PASSWORD` 覆盖。

## 工作流程

一辆车（`run_id`）从雷达扫描开始，逐角点拍照，再按托盘循环放货：

```text
① 选择车型、建车次
② 雷达扫车板（每车一次）
③ 算粗角点与海康引导坐标（每车一次）
④ PLC 到位，海康逐角点拍照
⑤ 由图像解算角点坐标
   ┌──────── 每个托盘循环 ────────┐
   ⑥ 梅卡相机拍插孔
   ⑦ 由图像算插取坐标
   ⑧ 按插孔坐标插取，PLC 放货
   ⑨ 放货后拍照
   ⑩ 算货物实际位置与偏差、垂直度检测
   └────────────────────────────┘
车次结束 → 下一辆车
```

流程是**单线程顺序执行**的：一步算完、结果落库并进入下一步，不会并行抢跑；每辆车、每个角点、每个托盘都按这个节奏走。

当前默认是**离线对比模式**（`JUSHEN_OFFLINE_COMPARE=1`）：各步结果只写本地库和下传记录，**不真正下传 PLC、也不等 ACK**。需要演练 DB200 握手时设 `JUSHEN_OFFLINE_COMPARE=0`，此时写 send 区并等对方在 rev 区置「处理完毕」才放行；「解析结果」只记录，不挡流程。

## 模拟模式怎么用

- 顶栏选车型、角点数（4/8）、每车托盘数、车辆数，点「开始装车」，流程自动往下跑。
- 每步算法结果**一算完就刷新对应表格**（不再等 300ms 轮询）；角点在「角点作业」、板面/引导坐标在「板面数据」、托盘与偏差在「托盘循环」、照片在「本流程相机」。
- **点左侧任一步骤**，中间会自动跳到对应 tab 并高亮该步骤的历史数据与计算结果，随时回看。
- 「暂停 / 停止 / 清空数据」控制流程；清空只删车牌以 `模拟-` 开头的车次。
- 收到假 PCD / 假相机图像会自动跳到「实时雷达」/「本流程相机」页；顶栏勾选框可关闭自动跳页。
- 「实时雷达」点云视图可像 CloudCompare 一样操作：**左键拖拽旋转、右键/中键拖拽平移、滚轮缩放、双击复位**；也保留箭头按钮和「复位」按钮。
- 底部「运行日志」默认收起，点箭头展开。

数据文件统一放在**项目外**的平级目录 `jushen_field_data/`（本机演练存模拟数据，现场直接存实际数据），不往仓库里堆：

```text
jushen_field_data/
├── hik/          海康角点模拟照片
├── mech/         梅卡插孔/放货后模拟照片
├── pcd/          本次演练复制出的车板点云（真实点云素材的硬链接）
├── pcd_source/   用户提供的真实车板点云 + 算法实测结果模板
└── itl/          ITL→PCD 的输入目录
```

雷达演练素材是从用户已有车板点云里选的 `20261014_173750_board.pcd`（6417×2383×978mm，4 个算法实测角点），不再是随机生成的矩形点云。业务结果仍写进 MySQL 六张表。

## 雷达文件夹监控（已完整迁移）

`radar_monitor.py` 每 700ms 扫描本地目录，复刻老程序的现场链路：

- `scripts/radar_sync.ps1`：现场模式下从工控机 SMB 共享目录拉 `.itl` 文件到 `workdir/存itl`；
- `radar/itl_conversion_service.py`：ITL→PCD 后台常驻转换（同原程序，不受算法开关影响）；
- `radar/point_cloud_processing_service.py`：PCD → PointNet++ 几何/角点（现场模式自动运行，本机可用 `JUSHEN_RADAR_AUTO_ALG=1` 打开）；
- `utils/pcd_preview.py`：PCD 预览，「实时雷达」页显示类似 CloudCompare 的**彩色 3D 点云视图**（按高度着色、带地面网格和 XYZ 轴，支持左键旋转/右键平移/滚轮缩放/双击复位）；ITL 转成 PCD 的代码在 `radar/itl_conversion_service.py` + `utils/itl_to_pcd.py`，配置在 `radar_config/itl_conversion.ini`，均包含在本项目内；
- 新 PCD / 新图像到达时发信号给界面，自动跳 tab。

相机照片的 SMB 拉取地址用 `JUSHEN_HIK_SHARE` / `JUSHEN_MECH_SHARE` 配置，留空则只扫本地目录。

## 目录

```text
main.py            入口
config.py          MySQL / 运行模式 / 目录与演示参数
storage.py         MySQL 读写与六张业务表
db200.py           DB200 send/rev 网关（模拟 + 现场占位）
flow.py            ①~⑩ 十步流程引擎
simulator.py       本机演练假数据
radar_monitor.py   文件夹监控、ITL→PCD、算法调度、自动跳页
ui.py              主界面（流程 / 多 tab / DB200 / 日志）
twin/              数字孪生 QML 与状态桥
radar/  radar_config/  utils/  algorithm_modules/   迁移来的雷达算法链路
scripts/           文件夹同步 PowerShell 脚本
self_check.py      开机自检
```

## 现场接入改动点

- `db200.py` 的 `FieldDB200`：填入真实 OPC UA / Web API 地址和 send/rev 变量定义；
- `simulator.py`：各 `fake_*` 函数替换为真实算法/设备调用，返回字段名保持不变；
- `config.py` 或环境变量：设置 `JUSHEN_RUNTIME_MODE=field`、雷达 SMB 与相机共享目录。

`flow.py` 和 `ui.py` 不需要改动。自检：`python self_check.py`。
