"""Read-only mechanical result projections and their SQL-client data dictionary."""
from __future__ import annotations

from hashlib import sha256

DICTIONARY = "result_view_dictionary"
DICTIONARY_DDL = """
    CREATE TABLE IF NOT EXISTS result_view_dictionary (
        view_name VARCHAR(64) CHARACTER SET ascii NOT NULL COMMENT '机械结果 SQL 视图名称',
        field_name VARCHAR(64) NOT NULL COMMENT '视图列名；空字符串表示视图本身',
        field_position SMALLINT UNSIGNED NOT NULL COMMENT '列的展示顺序；0 为视图说明',
        description VARCHAR(500) NOT NULL COMMENT '中文含义、单位、来源或空值语义',
        definition_hash CHAR(64) CHARACTER SET ascii NULL COMMENT '本版视图 SQL 和注释的标识，记录在视图说明行',
        updated_at DATETIME(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3) ON UPDATE CURRENT_TIMESTAMP(3) COMMENT '本说明最后一次更新的本机时间',
        PRIMARY KEY(view_name,field_name)
    ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COMMENT='机械结果视图和各列说明；MySQL 视图没有独立 COMMENT 属性'
"""


def _source_files(channel):
    """Expose a timestamp token only from a recorder filename, never a directory date or host clock."""
    compact = '[0-9]{8}_[0-9]{6}(_[0-9]{3,6})?'
    dashed = '[0-9]{4}(-[0-9]{2}){5}([-_][0-9]{3,6})?'
    if channel == 'radar':
        table, path = 'radar_measure', "COALESCE(NULLIF(t.source_file_name,''),t.point_cloud_path)"
        stamp = f'({dashed}|{compact})'
        trusted = f"file_name REGEXP '^(laserdata-socket[0-9]+-|radar_|雷达_){stamp}[.](itl|pcd)$'"
    elif channel == 'hik':
        table, path, stamp = 'hik_photo', 't.photo_path', compact
        trusted = (f"file_name REGEXP '^([^/]+_)?{stamp}[.](png|jpe?g|tiff?|bmp)$' "
                   "AND (CONCAT('/',file_path) LIKE '%/intensity/%' OR file_name REGEXP '^intensity_') "
                   "AND file_name NOT REGEXP '^run[^/]*_corner'")
    else:
        table, path, stamp = 'pallet_task', 't.pick_photo_path', compact
        trusted = f"file_name REGEXP '^rgb_image_{stamp}[.](png|jpe?g|tiff?|bmp)$'"
    return (
        f"WITH source_paths AS (SELECT t.*, LOWER(REPLACE({path},CHAR(92),'/')) AS file_path FROM {table} t),\n"
        "source_names AS (SELECT source_paths.*, SUBSTRING_INDEX(file_path,'/',-1) AS file_name FROM source_paths),\n"
        f"source_rows AS (SELECT source_names.*, CASE WHEN {trusted} THEN\n"
        f"    REGEXP_REPLACE(REGEXP_SUBSTR(file_name,'{stamp}(?=[.][a-z0-9]+$)'),'[^0-9]','') END "
        "AS capture_digits FROM source_names)\n"
    )


def _capture_time(alias, source_column):
    # MySQL 8 releases differ in how strictly STR_TO_DATE checks calendar dates.
    # Validate the month, day, leap year and clock *before* conversion. The millisecond
    # field is truncated explicitly to avoid rounding a late exposure into another second.
    token = f'{alias}.capture_digits'
    valid = ('^[1-9][0-9]{3}(0[1-9]|1[0-2])(0[1-9]|[12][0-9]|3[01])'
             '([01][0-9]|2[0-3])[0-5][0-9][0-5][0-9]([0-9]{3,6})?$')
    month_start = f"CONCAT(LEFT({token},4),'-',SUBSTRING({token},5,2),'-01')"
    numeric = f"CONCAT(LEFT({token},14),'.',RPAD(SUBSTRING({token},15,3),3,'0'))"
    return (f"COALESCE({source_column},CASE WHEN {token} REGEXP '{valid}' THEN "
            f"CASE WHEN CAST(SUBSTRING({token},7,2) AS UNSIGNED)<=DAY(LAST_DAY({month_start})) THEN "
            f"CAST(STR_TO_DATE({numeric},'%Y%m%d%H%i%s.%f') AS DATETIME(3)) END END)")


def _identity(alias, capture_column):
    return [
        ('车次编号', f'{alias}.run_id', '本次装车的内部 run_id，流水号重复时仍唯一'),
        ('日期', 'DATE(v.start_time)', '车次登记日期，跨午夜仍使用同一车次日期'),
        ('流水号', 'v.vehicle_serial', '所属车次的 PLC DBW304 流水号，待编号时为空'),
        ('采集时间', _capture_time(alias,capture_column), '现场设备采集时间，优先取登记值；历史记录只按可信原始文件名解析，无法确认时为空'),
    ]


def _radar_view():
    columns = _identity('r','r.source_captured_at') + [
        ('测量编号','r.measure_id','本机雷达算法测量记录编号'),
        ('板型',"CASE r.high_low_board_flag WHEN 1 THEN '高低板' WHEN 0 THEN '平板' END",'本机识别的板型；未识别时为空'),
        ('有前挡板','r.has_front_baffle','本机前挡板识别；1 有，0 无，NULL 未确定'),
    ]
    for prefix, label, board in (('', '平板',0), ('front_board_', '前车板',1), ('rear_board_', '后车板',1)):
        for field, title in (('length','长度'),('width','宽度'),('height','高度')):
            columns.append((label+title, f'CASE WHEN r.high_low_board_flag={board} THEN r.`{prefix}{field}` END',
                            f'本机测得的{label}{title}，mm；高度为板面高度，本板型不适用时为空'))
    # New results carry physical point identifiers. A missing named point must remain
    # missing even when a partial scan contains a later point in its array position.
    data = "IF(JSON_VALID(r.algorithm_result_json),r.algorithm_result_json,NULL)"
    legacy = "IF(JSON_VALID(r.corners_json),r.corners_json,NULL)"
    for n in range(1,9):
        for index, axis in enumerate('xyz'):
            named = f"JSON_VALUE({data}, '$.world_points.P{n}.{axis}' RETURNING DOUBLE NULL ON ERROR)"
            old = f"JSON_VALUE({legacy}, '$[{n-1}][{index}]' RETURNING DOUBLE NULL ON ERROR)"
            value = (f"CASE WHEN {n}>4 AND COALESCE(r.high_low_board_flag,0)<>1 THEN NULL "
                     f"WHEN JSON_CONTAINS_PATH({data},'one','$.world_points') THEN {named} "
                     f"WHEN JSON_LENGTH({legacy})=CASE r.high_low_board_flag WHEN 0 THEN 4 WHEN 1 THEN 8 END "
                     f"THEN {old} END")
            columns.append((f'P{n}_{axis.upper()}',value,f'本机雷达物理角点 P{n} 的 {axis.upper()}，mm；无测量时为空'))
    columns += [
        ('坐标系',f"JSON_VALUE({data}, '$.coordinate_frame')",'本机算法原始坐标系 world 或 radar_world'),
        ('点云文件','r.point_cloud_path','本次雷达测量使用的点云文件路径'),
        ('处理状态','r.processing_status','本次本机测量的排队、运行、完成、部分完成或失败状态'),
    ]
    return ('本机雷达板型、挡板、分板尺寸和带物理点号的角点，每次测量一行',columns,
            'FROM source_rows r LEFT JOIN vehicle_run v ON v.run_id=r.run_id')


def _plc_radar_view():
    columns = [
        ('车次编号', 's.vehicle_cycle_id', '本次装车的内部 run_id，用于与本机雷达、海康结果按车次对照'),
        ('日期', 'DATE(v.start_time)', '车次登记日期，跨午夜仍使用同一车次日期'),
        ('流水号', 's.vehicle_serial', '原 PLC 雷达记录保存的 DBW304 流水号；待编号时为空'),
        ('采集时间', 'COALESCE(s.radar_data_at,s.received_at)',
         '本机首次观测到雷达拍照完成的时间；历史缺失时用本机入库时间，均非工控机拍照时间'),
        ('信号编号', 's.sample_key', 'PLC 雷达 send 事件的唯一编号，可追溯原始行'),
        ('PLC行号', 's.id', 'plc_db200_radar_send 的自增行号'),
        ('板型', "CASE s.`高低板车标志` WHEN 1 THEN '高低板' WHEN 0 THEN '平板' END",
         'PLC 给出的板型；其他值为空'),
        ('有前挡板', 's.`有前挡板`', 'PLC 给出的前挡板标志，原值保留'),
        ('有无垫木', 's.`有无垫木`', 'PLC 给出的垫木标志，原值保留'),
    ]
    for prefix, label, board in (('', '平板', 0), ('前车板', '前车板', 1), ('后车板', '后车板', 1)):
        for title in ('长度', '宽度', '高度'):
            source = title if not prefix else prefix + title
            columns.append((label + title,
                            f'CASE WHEN s.`高低板车标志`={board} THEN s.`{source}` END',
                            f'PLC 雷达现场给出的{label}{title}，mm；本板型不适用时为空'))
    for point in range(1, 9):
        for axis in 'XYZ':
            value = f's.`坐标{axis}{point}`'
            if point > 4:
                value = f'CASE WHEN s.`高低板车标志`=1 THEN {value} END'
            columns.append((f'P{point}_{axis}', value,
                            f'PLC 雷达现场给出的物理角点 P{point} 的 {axis}，mm；平板 P5 至 P8 为空'))
    columns.extend([
        ('偏转角度', 's.`偏转角度`', 'PLC 雷达现场给出的偏转角度原值'),
        ('人工补偿AxE1', 's.`人工补偿AxE1`', 'PLC 雷达现场给出的人工补偿 AxE1 原值'),
        ('人工补偿AxE2', 's.`人工补偿AxE2`', 'PLC 雷达现场给出的人工补偿 AxE2 原值'),
        ('人工补偿Ay', 's.`人工补偿Ay`', 'PLC 雷达现场给出的人工补偿 Ay 原值'),
        ('接收时间', 's.received_at', '本机保存这条 PLC 雷达 send 记录的时间'),
    ])
    return ('PLC 雷达现场给出的板型、尺寸和 P1 至 P8 角点，每条雷达 send 信号一行',
            columns, 'FROM plc_db200_radar_send s LEFT JOIN vehicle_run v ON v.run_id=s.vehicle_cycle_id')


def _camera_view(channel):
    hik = channel == 'hik'
    alias = 'h' if hik else 'p'
    columns = _identity(alias, 'h.source_captured_at' if hik else 'p.pick_source_captured_at')
    if hik:
        # Same legacy ordered pairs as hik_display_corner; explicit/manual points retain their IDs.
        physical_corner = ("CASE WHEN h.match_status='按顺序匹配' AND NULLIF(h.sample_key,'') IS NOT NULL "
                           "AND ((h.shot_no=3 AND h.corner_no=2) OR (h.shot_no=4 AND h.corner_no=1)) "
                           "THEN 3-h.corner_no ELSE h.corner_no END")
        columns += [('照片编号','h.photo_id','海康照片内部编号'),
                    ('拍摄序号','h.shot_no','本车海康实拍次序，平板 1 至 4、高低板 1 至 6；旧数据未知时为空'),
                    ('角点号',physical_corner,'实际物理点号 P1 至 P8，平板第三拍为 P1、第四拍为 P2')]
    else:
        columns += [('托盘编号','p.pallet_id','托盘作业内部编号'),
                    ('托盘序号','p.round_no','本车托盘顺序，从 1 起'),
                    ('排号','(p.round_no+1) DIV 2','从 1 起，每排先右后左'),
                    ('侧别',"CASE MOD(p.round_no,2) WHEN 1 THEN '右' WHEN 0 THEN '左' END",'作业排的左右侧')]
    for axis in 'XYZR':
        unit = '现场原始旋转轴值' if axis=='R' else 'mm'
        columns.append((f'拍照位{axis}',f's.`拍照位坐标{axis}`',f'对应 PLC 原始行的拍照位 {axis}，{unit}'))
    for axis in 'XYZ':
        columns.append((f'现场{axis}',f's.`拍照结果坐标{axis}`',f'对应原始 PLC 拍照结果的 {axis}，mm'))
    for axis in 'xyz':
        field = f'h.result_{axis}' if hik else f'p.pick_result_{axis}'
        columns.append((f'我方{axis.upper()}',field,f'本机三维计算结果的 {axis.upper()}，mm；缺少有效结果时为空'))
    columns.extend([
        ('我方坐标系', 'h.world_coordinate_frame' if hik else
         "JSON_VALUE(IF(JSON_VALID(p.pick_algorithm_result_json),p.pick_algorithm_result_json,NULL),'$.world_result.coordinate_frame')",
         '本机识别使用的空间坐标系，海康 world、梅卡 plc_base'),
        ('照片路径','h.photo_path' if hik else 'p.pick_photo_path','本次采集的海康强度图或梅卡彩色图'),
        ('信号编号','s.sample_key','按设备 send 表定位的 PLC 采样编号'),
        ('匹配状态',f"CASE WHEN s.sample_key IS NULL THEN '待核对' ELSE COALESCE({alias}."
         + ("match_status" if hik else "pick_match_status") + ",'历史关联') END",
         '文件与 PLC 事件的配对依据；历史关联不等于独立确认'),
    ])
    if hik:
        joins = ('FROM source_rows h LEFT JOIN vehicle_run v ON v.run_id=h.run_id '
                 'LEFT JOIN plc_db200_corner_send s ON s.sample_key=h.sample_key AND s.vehicle_cycle_id=h.run_id')
    else:
        # Legacy compare rows without an explicit exact PLC key cannot provide site XYZ.
        # Inconsistent duplicate owners yield an unmatched result, never multiple pallet rows.
        joins = ('FROM source_rows p LEFT JOIN vehicle_run v ON v.run_id=p.run_id '
                 'LEFT JOIN (SELECT pallet_id,run_id,photo_path,MIN(plc_sample_key) AS signal_key '
                 'FROM mech_db200_compare WHERE plc_sample_key IS NOT NULL GROUP BY pallet_id,run_id,photo_path '
                 'HAVING COUNT(DISTINCT plc_sample_key)=1) link '
                 'ON link.pallet_id=p.pallet_id AND link.run_id=p.run_id AND link.photo_path=p.pick_photo_path '
                 'LEFT JOIN plc_db200_fork_send s ON s.sample_key=link.signal_key AND s.vehicle_cycle_id=p.run_id '
                 'AND s.pallet_seq=p.round_no WHERE p.pick_photo_path IS NOT NULL')
    return (('海康每个实拍角点' if hik else '梅卡每个托盘的叉取拍摄')+'的 PLC 拍照位、现场与我方三维结果',columns,joins)


VIEWS = {
    'v_radar_result': _radar_view(),
    'v_radar_plc_result': _plc_radar_view(),
    'v_hik_result': _camera_view('hik'),
    'v_mech_pick_result': _camera_view('mech'),
}


def view_ddl(name):
    _, columns, joins = VIEWS[name]
    projection = ',\n'.join(f'    {expr} AS `{label}`' for label,expr,_ in columns)
    channel = {'v_radar_result':'radar','v_hik_result':'hik','v_mech_pick_result':'mech'}.get(name)
    source = _source_files(channel) if channel else ''
    return f'CREATE OR REPLACE SQL SECURITY INVOKER VIEW `{name}` AS\n{source}SELECT\n{projection}\n{joins}'


def install_views(db):
    existing = {row['TABLE_NAME'] for row in db._run_sql(
        'SELECT TABLE_NAME FROM information_schema.VIEWS WHERE TABLE_SCHEMA=DATABASE()', fetch=True)}
    fingerprints = {row['view_name']:row['definition_hash'] for row in db._run_sql(
        "SELECT view_name,definition_hash FROM result_view_dictionary WHERE field_name=''", fetch=True)}
    for name,(description,columns,_) in VIEWS.items():
        ddl = view_ddl(name)
        digest = sha256((ddl+repr(columns)+description).encode('utf-8')).hexdigest()
        if name in existing and fingerprints.get(name)==digest:
            continue
        db._run_sql(ddl)
        def describe(cur):
            cur.execute('DELETE FROM result_view_dictionary WHERE view_name=%s',(name,))
            cur.executemany(
                'INSERT INTO result_view_dictionary (view_name,field_name,field_position,description,definition_hash) '
                'VALUES (%s,%s,%s,%s,%s)',
                [(name,'',0,description,digest)] + [(name,col,i,note,None) for i,(col,_,note) in enumerate(columns,1)])
        db._db200_transaction(describe)

