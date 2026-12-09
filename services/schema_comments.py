"""Install native MySQL comments without reconstructing column types from application defaults."""
from __future__ import annotations

import re

COMMON = {
    'id':'当前 DB200 业务区的本地自增采样编号', 'run_id':'内部车次编号，对应 vehicle_run.run_id',
    'vehicle_serial':'PLC DBW304 的本次装车流水号，1 至 30000 循环；未编号时为空',
    'photo_id':'本机海康拍摄记录编号', 'compare_id':'本机与现场结果比对记录编号',
    'pallet_id':'本机托盘作业编号', 'check_id':'垂直度检查记录编号',
    'transfer_id':'本地流程记录编号','link_id':'本机测量与现场采样的关联编号',
    'measure_id':'本机雷达测量编号','point_cloud_path':'本次计算所用点云的本地路径',
    'source_group':'PLC 连接来源与业务分组的 SHA-256 标识',
    'last_sample_key':'该来源及业务分组最近保留的采样编号',
    'archived':'是否已保留本次采样；NULL 为事务中尚待决定',
    'sample_key':'当前业务区内的采样标识；不同业务区可共享同一轮编号',
    'source_hash':'PLC 采集来源的 SHA-256 标识','active_run_id':'当前已开启车次的内部编号',
    'pending_run_id':'提前叉取、等候雷达开车的内部车次编号',
    'last_run_id':'上一次结束的内部车次编号','active_serial':'当前在途车的 PLC 流水号',
    'last_serial':'最近一次结束车次的 PLC 流水号','photo_high':'上次观测的雷达拍照完成位',
    'end_high':'上次观测的整车结束位','poll_key':'本次采集事务的幂等编号',
    'signals_json':'本次采集事务已归档的业务分组及其信号编号',
    'radar_baseline_json':'旧库保留的雷达采样基线 JSON 字段；当前车次采集不使用',
}
SPECIFIC = {
    'radar_measure': {
        'high_low_board_flag':'本机板型，1 高低板、0 平板、NULL 未确定',
        'has_dunnage':'本机临时支撑物识别，1 有、0 无、NULL 未确定',
        'has_front_baffle':'本机前挡板识别，1 有、0 无、NULL 未确定',
        'deflection_angle':'本机估算的车板方向偏转角，度','corners_json':'本机按几何点序保存的角点 XYZ 列表，mm',
        'rough_corners_json':'雷达本机粗定位角点 XYZ 列表，mm',
        'comp_axe1':'人工补偿参数 AxE1 原值','comp_axe2':'人工补偿参数 AxE2 原值','comp_ay':'人工补偿参数 Ay 原值',
        'scan_time':'旧版扫描时间，源文件名不可解析时可能来自修改时间',
        'measured_at':'本次算法计算结束的本机时间','manual_compensation_json':'本次测量的人工补偿参数原文',
        'hik_guide_json':'与本次雷达测量明确关联的现场海康引导坐标组',
    },
    'hik_photo': {
        'corner_no':'本次拍摄对应的物理角点编号 P1 至 P8','captured_at':'原有拍摄登记时间，历史数据可来自本机或 PLC 接收时间',
        'photo_path':'海康角点强度图原始文件路径','capture_meta_json':'拍摄时同步的深度、点云、位姿和元数据',
        'capture_image_signature':'首次登记原图时的文件版本签名','world_result_json':'世界坐标换算详情及所用标定',
        'world_calibration_signature':'三维换算所用几何输入和标定版本签名','world_coordinate_frame':'本机输出三维点的坐标系',
        'camera_geometry_status':'深度、点云等几何输入处理状态','pose_confidence':'原图像素角点识别置信度',
        'pose_elapsed_s':'角点检测用时，秒','pose_status':'角点算法推理状态','pose_error':'角点算法错误或缺少输入原因',
        'pose_pixel_json':'原图坐标系下的像素检测结果','pose_image_signature':'本次角点推理使用的原图版本签名',
        'pose_model_signature':'本次角点推理使用的模型版本签名',
    },
    'pallet_task': {
        'round_no':'本车内托盘的顺序编号，从 1 起，每排先右后左',
        'pick_done':'现场插取或放货完成反馈；NULL 为尚无反馈','started_at':'托盘任务开始时间',
        'finished_at':'托盘任务完成时间','actual_pose_json':'货物实际位置记录，数值与单位按来源保留',
        'deviation_json':'托盘放置偏差或人工观察记录；各项保留原始单位',
        'place_plc_json':'现场放货位坐标及元数据，仅有实际记录时填写',
    },
    'verticality_check': {'center_deflect_0':'垂直度源记录的中心点 0 偏转值','center_deflect_1':'垂直度源记录的中心点 1 偏转值',
                          'captured_at':'本次垂直度检查的采集时间'},
    'transfer_log':{'group_code':'雷达、角点、叉取或垂直度业务组代码','step_code':'该记录所属装车流程步骤',
                    'payload_json':'本次流程记录的实际业务载荷','sent_at':'本机登记或传输的时间',
                    'ack_received':'是否收到确认；没有回执时为空','parse_status':'本次记录的处理或解析状态'},
    'hik_db200_compare':{'corner_no':'本次实拍的物理点号 P1 至 P8，拍照顺序单独记录'},
}
for prefix,name in (('','首块板'),('front_board_','前车板'),('rear_board_','后车板')):
    for field,label in (('length','长度'),('width','宽度'),('height','平均板面高度')):
        SPECIFIC['radar_measure'][prefix+field] = f'本机计算的{name}{label}，mm'
for axis in 'xyzr':
    unit = '，mm' if axis != 'r' else '，转动轴原值'
    SPECIFIC['hik_photo']['capture_'+axis] = '拍摄时使用的实际拍照位 '+axis.upper()+unit
    SPECIFIC['hik_photo']['result_'+axis] = ('本机角点世界坐标 '+axis.upper()+unit if axis!='r' else '历史角点姿态 R；无算法结果时为空')
for phase,label in (('pick','叉取'),('place','放置后监测')):
    fields = SPECIFIC['pallet_task']
    for axis in 'xyzr':
        fields[f'{phase}_capture_{axis}'] = label+'拍照位 '+axis.upper()+('，mm' if axis!='r' else '，转动轴原值')
        if phase=='pick':
            fields['pick_result_'+axis] = '本机插取点 '+axis.upper()+('，PLC 基坐标系，mm' if axis!='r' else '，未提供时为空')
    for tail,note in (('photo_path','原始彩色图本地路径'),('capture_meta_json','深度、位姿、标定及其他同步采集元数据'),
                      ('algorithm_result_json','本机算法推理、空间信息及复核详情'),('algorithm_model_signature','使用的模型版本签名'),
                      ('algorithm_image_signature','本次推理使用的照片版本签名'),('captured_at','拍照登记时间，历史记录可回退本机时间'),
                      ('image_signature','原始照片登记时的文件版本签名')):
        fields[f'{phase}_{tail}'] = label+note

TABLE_LABELS = {
    'vehicle_run':'现场装车车次及起止状态','radar_measure':'每次本机雷达测量及其几何结果',
    'hik_photo':'海康单次角点拍摄及本机识别','pallet_task':'每个托盘的叉取、放置及人工监测',
    'transfer_log':'装车步骤的本地留档或模拟传输日志','verticality_check':'历史与现场垂直度记录',
}

def _ident(value):
    return '`'+value.replace('`','``')+'`'

def _string(value):
    return "'"+value.replace("'","''")+"'"

_COMMENT = re.compile(r"\sCOMMENT '(?:[^'\\]|\\.|'')*'(?=\s|$)",re.IGNORECASE)


def install_comments(db, managed, extensions):
    # MySQL handles a column comment as MODIFY COLUMN; reuse the server's *exact*
    # definition so imported defaults, generated expressions, collation and indexes survive.
    tables = db._run_sql(
        'SELECT TABLE_NAME,TABLE_COMMENT FROM information_schema.TABLES '
        "WHERE TABLE_SCHEMA=DATABASE() AND TABLE_TYPE='BASE TABLE'",fetch=True)
    fields = db._run_sql(
        'SELECT TABLE_NAME,COLUMN_NAME,COLUMN_COMMENT FROM information_schema.COLUMNS '
        'WHERE TABLE_SCHEMA=DATABASE() ORDER BY TABLE_NAME,ORDINAL_POSITION',fetch=True)
    changes = {}
    for row in fields:
        table, col, current = row['TABLE_NAME'],row['COLUMN_NAME'],row['COLUMN_COMMENT']
        if table not in managed:
            continue
        label = SPECIFIC.get(table,{}).get(col)
        if not label and not current:
            definition = extensions.get(table,{}).get(col)
            if not definition:
                # Application-owned CREATE definitions use one line per commented field.
                entry = re.search(r'(?im)^\s*`?'+re.escape(col)+r'`?\s+([^\n]+)',managed[table])
                definition = entry[1] if entry else ''
            documented = re.search(r"\bCOMMENT\s+'([^']+)'",definition,re.IGNORECASE)
            label = documented[1] if documented else COMMON.get(col)
        if label and label != current:
            changes.setdefault(table,{})[col] = (label,current)
    for row in tables:
        name = row['TABLE_NAME']
        if name not in managed:
            continue
        desired = TABLE_LABELS.get(name)
        if not desired and not row['TABLE_COMMENT']:
            table_note = re.search(r"\bCOMMENT\s*=\s*'([^']+)'",managed[name],re.IGNORECASE)
            if table_note:
                desired = table_note[1]
        actions = []
        if desired and desired != row['TABLE_COMMENT']:
            actions.append('COMMENT='+_string(desired))
        if name in changes:
            ddl = db._run_sql('SHOW CREATE TABLE '+_ident(name),fetch=True)[0]['Create Table']
            definitions = {}
            for line in ddl.splitlines():
                col = re.match(r'^\s+`((?:[^`]|``)+)`\s+(.+)$',line)
                if col:
                    definitions[col[1].replace('``','`')] = col[2].removesuffix(',')
            for col, (note,current) in changes[name].items():
                original = definitions[col]
                # Replace the existing native COMMENT in its original position.
                # With no COMMENT the canonical server definition permits it at the end.
                clause = ' COMMENT '+_string(note)
                matches = list(_COMMENT.finditer(original)) if current else []
                m = matches[-1] if matches else None
                updated = original[:m.start()]+clause+original[m.end():] if m else original+clause
                actions.append('MODIFY COLUMN '+_ident(col)+' '+updated)
        if actions:
            db._run_sql('ALTER TABLE '+_ident(name)+' '+', '.join(actions))

