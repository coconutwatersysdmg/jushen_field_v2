"""File receipts from an IPC pull. Paths are relative to the IPC share and the archive root."""
from __future__ import annotations

from hashlib import sha256
from pathlib import PureWindowsPath
from pymysql.err import IntegrityError

ARCHIVE_DDL = {
    "capture_archive": """
        CREATE TABLE IF NOT EXISTS capture_archive (
            capture_id BIGINT UNSIGNED NOT NULL AUTO_INCREMENT PRIMARY KEY COMMENT '采集组内部编号',
            run_id INT NOT NULL COMMENT '所属车次 vehicle_run.run_id',
            channel VARCHAR(12) CHARACTER SET ascii NOT NULL COMMENT '设备通道 hik、mech 或 radar',
            source_key CHAR(64) CHARACTER SET ascii NOT NULL COMMENT '源设备及本轮原始采集标识的 SHA-256；跨车去重',
            captured_at DATETIME(3) NULL COMMENT '工控机原始采集时间；无法可靠获取时为空',
            event_key CHAR(36) CHARACTER SET ascii NULL COMMENT '本通道 PLC send 行的 sample_key，人工记录可为空',
            corner_no TINYINT NULL COMMENT '海康实拍的物理角点 P1 至 P8',
            pallet_seq INT NULL COMMENT '本车托盘序号，从 1 起',
            phase VARCHAR(32) NOT NULL COMMENT '本次采集的用途或处理阶段',
            archive_status VARCHAR(32) NOT NULL COMMENT '本轮文件复制状态，由归档任务上报',
            updated_at DATETIME(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3) ON UPDATE CURRENT_TIMESTAMP(3) COMMENT '本机最后一次更新归档信息的时间',
            UNIQUE KEY uq_source_capture(channel,source_key), UNIQUE KEY uq_capture_event(channel,event_key),
            KEY idx_capture_run(run_id,channel)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COMMENT='本轮采集与车次、信号及源文件组的归属'
    """,
    "capture_archive_file": """
        CREATE TABLE IF NOT EXISTS capture_archive_file (
            file_id BIGINT UNSIGNED NOT NULL AUTO_INCREMENT PRIMARY KEY COMMENT '归档文件内部编号',
            capture_id BIGINT UNSIGNED NOT NULL COMMENT '对应 capture_archive.capture_id',
            source_path_hash BINARY(32) NOT NULL COMMENT '规范化源相对路径的 SHA-256，仅用于本组文件去重',
            source_relpath TEXT NOT NULL COMMENT '相对工控机共享目录的原始路径',
            archive_relpath TEXT NULL COMMENT '相对本机数据根目录的路径',
            size_bytes BIGINT UNSIGNED NULL COMMENT '源文件大小，单位字节',
            archived_at DATETIME(3) NULL COMMENT '此文件最近一次成功校验并拷贝完成的时间',
            UNIQUE KEY uq_capture_file(capture_id,source_path_hash),
            FOREIGN KEY(capture_id) REFERENCES capture_archive(capture_id)
        ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COMMENT='逐文件记录工控机原始路径、车次内归档路径与完成时间'
    """,
}

def _relative(value):
    path = PureWindowsPath(str(value))
    if not value or path.anchor or '..' in path.parts or not path.parts:
        raise ValueError('采集文件必须使用无上行目录的相对路径')
    return str(path)


def save_archive(cur, *, run_id, channel, source_key, captured_at, event_key,
                 corner_no, pallet_seq, phase, archive_status, files):
    if channel not in ('hik', 'mech', 'radar') or not run_id or not source_key or not phase:
        raise ValueError('采集组缺少设备、车次、用途或源标识')
    cur.execute(
        'INSERT INTO capture_archive '
        '(run_id,channel,source_key,captured_at,event_key,corner_no,pallet_seq,phase,archive_status) '
        'VALUES (%s,%s,%s,%s,%s,%s,%s,%s,%s) '
        'ON DUPLICATE KEY UPDATE capture_id=LAST_INSERT_ID(capture_id)',
        (run_id,channel,source_key,captured_at,event_key,corner_no,pallet_seq,phase,archive_status),
    )
    capture_id = cur.lastrowid
    cur.execute('SELECT * FROM capture_archive WHERE capture_id=%s FOR UPDATE', (capture_id,))
    current = cur.fetchone()
    for name, value in (('source_key',source_key),('run_id',run_id),('event_key',event_key),('corner_no',corner_no),
                        ('pallet_seq',pallet_seq),('phase',phase)):
        if value is not None and current[name] is not None and current[name] != value:
            raise ValueError(f'同一源采集组已登记到其他任务：{name}')
    try:
        cur.execute(
            'UPDATE capture_archive SET captured_at=COALESCE(captured_at,%s), '
            'event_key=COALESCE(event_key,%s), corner_no=COALESCE(corner_no,%s), '
            'pallet_seq=COALESCE(pallet_seq,%s), archive_status=%s WHERE capture_id=%s',
            (captured_at,event_key,corner_no,pallet_seq,archive_status,capture_id),
        )
    except IntegrityError as exc:
        if exc.args[0] == 1062:
            raise ValueError('同一 PLC 事件已登记其他源采集组') from exc
        raise
    for file in files:
        rel = _relative(file['source_relpath'])
        target = _relative(file['archive_relpath']) if file.get('archive_relpath') else None
        fingerprint = sha256(rel.casefold().encode('utf-8')).digest()
        cur.execute(
            'INSERT INTO capture_archive_file '
            '(capture_id,source_path_hash,source_relpath,archive_relpath,size_bytes,archived_at) '
            'VALUES (%s,%s,%s,%s,%s,%s) ON DUPLICATE KEY UPDATE '
            'archive_relpath=COALESCE(VALUES(archive_relpath),archive_relpath), '
            'size_bytes=COALESCE(VALUES(size_bytes),size_bytes), '
            'archived_at=COALESCE(VALUES(archived_at),archived_at)',
            (capture_id,fingerprint,rel,target,file.get('size_bytes'),file.get('archived_at')),
        )
    return capture_id

