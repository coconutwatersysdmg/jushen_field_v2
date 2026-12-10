"""梅卡共享目录的本地领取队列。PLC 事件、照片归属和传输进度分别持久保存。"""

from __future__ import annotations

import hashlib
import json
import os
import re
import sqlite3
import threading
import time
from contextlib import contextmanager
from pathlib import Path, PurePosixPath, PureWindowsPath
from uuid import uuid4


_RGB = re.compile(r'rgb_image_(\d{8}_\d{6}_\d{3})\.(?:jpg|jpeg|png|bmp)', re.I)
PLACE_WINDOW_SECONDS = 300
_SCHEMA = """
-- 当前来源的监听批次和可靠观察边界；整个文件只记录一个共享来源。
CREATE TABLE IF NOT EXISTS source (
    id INTEGER PRIMARY KEY CHECK (id=1), -- 单行来源状态
    session TEXT,                       -- 本次监听令牌，拒收旧线程的结果
    epoch INTEGER NOT NULL DEFAULT 0,   -- 换车或目录观察中断时递增
    run_id INTEGER,                     -- 当前 PLC 车次，车间空档为空
    ready INTEGER NOT NULL DEFAULT 0,   -- 本边界内已取得完整目录快照
    indexed INTEGER NOT NULL DEFAULT 0, -- 历史目录已首次清点
    gap INTEGER NOT NULL DEFAULT 0,     -- 断线跨界，仍有无法按车归属的区间
    last_key TEXT,                      -- 当前车次最近登记的叉取事件
    updated_at TEXT DEFAULT CURRENT_TIMESTAMP -- 最后状态变更时间 UTC
);
INSERT OR IGNORE INTO source(id) VALUES(1);
-- 每个 PLC 叉取事件仅有一条记录，重启后使用已固定的源路径续传。
CREATE TABLE IF NOT EXISTS pick (
    key TEXT PRIMARY KEY,               -- PLC sample_key
    run_id INTEGER NOT NULL,            -- PLC 事件原车次
    pallet_seq INTEGER NOT NULL,        -- 本车托盘序号
    state TEXT NOT NULL,                -- waiting / review / preview / inputs / register / complete
    debt INTEGER NOT NULL DEFAULT 0,    -- 该事件仍可能有未出现的来源照片
    rgb TEXT, stamp TEXT,               -- 固定的源相对彩色图路径、相机拍摄时刻
    candidate_rgb TEXT,candidate_stamp TEXT, -- 触发时唯一最新的候选；待核对时仅供查看
    paths TEXT NOT NULL DEFAULT '[]',   -- 已落地的计算输入相对路径 JSON
    reason TEXT NOT NULL DEFAULT '',    -- 待核对原因
    updated_at TEXT DEFAULT CURRENT_TIMESTAMP -- 最后状态变更时间 UTC
);
CREATE INDEX IF NOT EXISTS pick_run ON pick(run_id, pallet_seq);
CREATE INDEX IF NOT EXISTS pick_state ON pick(state);
CREATE INDEX IF NOT EXISTS pick_debt ON pick(debt);
-- 工控机彩色图的本地索引。长期保留路径身份，不因晚到或目录暂时消失而再领一次。
CREATE TABLE IF NOT EXISTS photo (
    identity TEXT PRIMARY KEY,          -- Windows 大小写无关的相对路径
    rgb TEXT NOT NULL,                  -- 源相对路径，保留实际拼写、子目录
    stamp TEXT NOT NULL,                -- 文件名的拍摄时间戳
    anchor TEXT NOT NULL,               -- 采集范围、相机、拍摄时刻，用于查重
    state TEXT NOT NULL,                -- baseline / available / claimed / manual / review / archived / owned
    run_id INTEGER,                     -- 首次可见时确认的车次；边界外为空
    key TEXT,                           -- 候选或已绑定的 PLC 事件
    reason TEXT NOT NULL DEFAULT '',    -- 独立归入待核对区的原因
    seen_at TEXT DEFAULT CURRENT_TIMESTAMP -- 首次发现时间 UTC
);
CREATE INDEX IF NOT EXISTS photo_state ON photo(state);
CREATE INDEX IF NOT EXISTS photo_anchor ON photo(anchor);
CREATE INDEX IF NOT EXISTS photo_stamp ON photo(stamp);
-- 每次人工拍摄有独立请求，只有操作员确认后才写入人工监测记录。
CREATE TABLE IF NOT EXISTS placement (
    key TEXT PRIMARY KEY,               -- 此次人工拍摄的唯一键
    run_id INTEGER NOT NULL,            -- 操作员选择的车次
    pallet_seq INTEGER NOT NULL,        -- 操作员选择的托盘序号
    state TEXT NOT NULL,                -- preflight / armed / preview / available / complete / review / cancelled
    rgb TEXT, stamp TEXT,               -- 已确认为人工的源相对路径、拍摄时刻
    local_path TEXT,                    -- 已归档的本地照片路径
    reason TEXT NOT NULL DEFAULT '',    -- 待核对或取消原因
    debt INTEGER NOT NULL DEFAULT 0,    -- 已提示拍照但尚未确认迟到照片
    expires_at REAL,                    -- 人工拍摄窗口结束的 Unix 时间
    updated_at TEXT DEFAULT CURRENT_TIMESTAMP -- 最近状态变更时间 UTC
);
CREATE INDEX IF NOT EXISTS place_state ON placement(state);
-- 每车结束时，已锁定的 pick 保留原车次；last_key 给出当时的末次叉取事件。
CREATE TABLE IF NOT EXISTS closed_run (
    run_id INTEGER PRIMARY KEY,         -- 已关闭的车次
    last_key TEXT,                      -- 关闭时最后一个叉取事件
    closed_at TEXT DEFAULT CURRENT_TIMESTAMP -- 记录边界时间 UTC
);
"""


def _photo(relative, stamp):
    raw = str(relative).replace('\\', '/')
    path = PurePosixPath(raw)
    if path.is_absolute() or PureWindowsPath(raw).drive or '..' in path.parts:
        raise ValueError(f'梅卡 RGB 路径超出来源目录：{raw}')
    match = _RGB.fullmatch(path.name)
    if not match or match[1] != stamp:
        raise ValueError(f'梅卡 RGB 路径与拍摄时间不符：{raw}')
    camera = next((p for p in path.parents if p.name.casefold().endswith('-color')), path.parent)
    return path.as_posix().casefold(), path.as_posix(), stamp, f'{camera.as_posix().casefold()}/{stamp}'


def _records(rows):
    result = []
    for row in rows:
        item = dict(row)
        item['paths'] = json.loads(item['paths'])
        item['phase'] = item['state']
        result.append(item)
    return result


class MechPickQueue:
    """Only local SQLite/receipt operations. Event transactions never list the SMB share."""

    def __init__(self, stage, source):
        self.stage = Path(stage)
        self.source = str(source)
        digest = hashlib.sha256(os.path.abspath(source).casefold().encode('utf-8')).hexdigest()
        self.path = self.stage / '.pick-queue' / (digest + '.sqlite3')
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._session = None
        self._lease = None
        self._draining = ()
        self._seen = set()
        with self._connection() as db:
            db.executescript(_SCHEMA)

    @contextmanager
    def _connection(self, *, write=False):
        with self._lock:
            db = sqlite3.connect(self.path)
            db.row_factory = sqlite3.Row
            try:
                if write:
                    db.execute('BEGIN IMMEDIATE')
                yield db
                db.commit()
            finally:
                db.close()

    def _active(self, db):
        row = db.execute('SELECT * FROM source WHERE id=1').fetchone()
        return row if self._session and row['session'] == self._session else None

    @staticmethod
    def _hold_waiting(db, reason):
        db.execute(
            """UPDATE pick SET state='review', debt=1, reason=?, updated_at=CURRENT_TIMESTAMP
                      WHERE state='waiting'""",
            (reason,),
        )

    @staticmethod
    def _pay_one(db):
        # Cover one prior observation gap without binding this file to an event.
        row = db.execute("""SELECT kind,key FROM (
            SELECT 'pick' AS kind,key,updated_at,rowid AS seq FROM pick WHERE debt=1
            UNION ALL
            SELECT 'placement',key,updated_at,rowid FROM placement WHERE debt=1
        ) ORDER BY updated_at,kind DESC,seq LIMIT 1""").fetchone()
        if row:
            sql = (
                'UPDATE pick SET debt=0 WHERE key=?'
                if row['kind'] == 'pick'
                else 'UPDATE placement SET debt=0 WHERE key=?'
            )
            db.execute(sql, (row['key'],))

    @staticmethod
    def _quarantine_candidates(db, reason):
        db.execute("UPDATE photo SET state='review',reason=? WHERE state='available'", (reason,))

    @staticmethod
    def _end_manual_window(db, reason):
        db.execute(
            """UPDATE placement SET debt=(state='armed'),state='review',reason=?,
                      updated_at=CURRENT_TIMESTAMP WHERE state IN ('preflight','armed')""",
            (reason,),
        )

    def begin_session(self):
        with self._lock:
            if self._session or any(thread.is_alive() for thread in self._draining):
                raise RuntimeError('上一轮梅卡文件任务仍在运行')
            if self._lease is not None:
                self._lease.close()
                self._lease = None
            lease = self.path.with_suffix('.lock').open('a+b')
            try:
                lease.seek(0)
                if os.name == 'nt':
                    import msvcrt

                    msvcrt.locking(lease.fileno(), msvcrt.LK_NBLCK, 1)
                else:
                    import fcntl

                    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as exc:
                lease.close()
                raise RuntimeError('另一套软件正在监听同一梅卡共享目录') from exc
            try:
                self._begin_owned_session()
            except BaseException:
                lease.close()
                raise
            self._lease = lease

    def _begin_owned_session(self):
        from scripts.camera_sync_core import reserved_files

        session = uuid4().hex
        with self._lock:
            with self._connection(write=True) as db:
                row = db.execute('SELECT * FROM source WHERE id=1').fetchone()
                # Source reservations and the SQLite ledger have separate durable writes.
                # On a crash between those writes recover only the exact recorded pair.
                for event in db.execute("SELECT key FROM pick WHERE state='waiting'").fetchall():
                    known = reserved_files(self.source, self.stage, event['key'])
                    if len(known) == 1:
                        relative = str(known[0]).replace('\\', '/')
                        match = _RGB.fullmatch(PurePosixPath(relative).name)
                        if match:
                            ident, rgb, stamp, anchor = _photo(relative, match[1])
                            db.execute(
                                """INSERT OR IGNORE INTO photo(identity,rgb,stamp,anchor,state)
                                          VALUES(?,?,?,?,'claimed')""",
                                (ident, rgb, stamp, anchor),
                            )
                            self._claim(db, event['key'], ident, rgb, stamp)
                for req in db.execute("SELECT key FROM placement WHERE state='armed'").fetchall():
                    known = reserved_files(self.source, self.stage, 'manual/' + req['key'])
                    if len(known) == 1:
                        relative = str(known[0]).replace('\\', '/')
                        match = _RGB.fullmatch(PurePosixPath(relative).name)
                        if match:
                            ident, rgb, stamp, anchor = _photo(relative, match[1])
                            db.execute(
                                """INSERT OR IGNORE INTO photo(identity,rgb,stamp,anchor,state)
                                          VALUES(?,?,?,?,'manual')""",
                                (ident, rgb, stamp, anchor),
                            )
                            db.execute(
                                "UPDATE photo SET state='manual',key=? WHERE identity=?",
                                (req['key'], ident),
                            )
                            db.execute(
                                """UPDATE placement SET state='preview',rgb=?,stamp=?,
                                          updated_at=CURRENT_TIMESTAMP WHERE key=?""",
                                (rgb, stamp, req['key']),
                            )
                self._hold_waiting(db, '上次监听中断，原事件尚未认领照片')
                self._end_manual_window(db, '上次监听中断')
                self._quarantine_candidates(db, '监听中断，候选照片待核对')
                db.execute(
                    """UPDATE source SET session=?, epoch=epoch+1, ready=0, last_key=NULL,
                              gap=CASE WHEN run_id IS NOT NULL THEN 1 ELSE gap END,
                              run_id=NULL, updated_at=CURRENT_TIMESTAMP WHERE id=1""",
                    (session,),
                )
                seen = {r[0] for r in db.execute('SELECT identity FROM photo')} if row['indexed'] else set()
            self._seen = seen
            self._session = session

    def end_session(self, *, wait_for=()):
        with self._lock:
            if not self._session:
                return
            with self._connection(write=True) as db:
                if self._active(db):
                    self._hold_waiting(db, '停止监听时尚未认领照片')
                    self._end_manual_window(db, '停止监听')
                    self._quarantine_candidates(db, '停止监听时尚未确认的照片')
                    db.execute("""UPDATE source SET session=NULL, epoch=epoch+1, ready=0,
                                  gap=CASE WHEN run_id IS NOT NULL THEN 1 ELSE gap END,
                                  run_id=NULL, last_key=NULL, updated_at=CURRENT_TIMESTAMP WHERE id=1""")
            self._session = None
            lease = self._lease
            workers = self._draining = tuple(t for t in wait_for if t.is_alive())
            if not workers:
                lease.close()
                self._lease = None
                return

        def release_after_stop():
            for worker in workers:
                worker.join()
            with self._lock:
                if self._lease is lease:
                    lease.close()
                    self._lease = None
                    self._draining = ()

        threading.Thread(target=release_after_stop, name='mech-release-queue', daemon=True).start()

    def _close_run(self, db, src):
        if src['run_id'] is not None:
            db.execute(
                'INSERT OR IGNORE INTO closed_run(run_id,last_key) VALUES(?,?)',
                (src['run_id'], src['last_key']),
            )
        self._hold_waiting(db, '整车结束前尚未认领照片')
        self._end_manual_window(db, '换车时人工拍摄尚未确认')
        self._quarantine_candidates(db, '换车边界上的候选照片')

    def vehicle_start(self, run_id):
        run_id = int(run_id)
        with self._connection(write=True) as db:
            src = self._active(db)
            if not src or src['run_id'] == run_id:
                return
            if db.execute('SELECT 1 FROM closed_run WHERE run_id=?', (run_id,)).fetchone():
                return
            self._close_run(db, src)
            missed_boundary = bool(src['run_id'] or (src['indexed'] and not src['ready']))
            db.execute(
                """UPDATE source SET run_id=?, epoch=epoch+1, ready=0, gap=MAX(gap,?),
                          last_key=NULL, updated_at=CURRENT_TIMESTAMP WHERE id=1""",
                (run_id, missed_boundary),
            )

    def vehicle_end(self, run_id=None):
        with self._connection(write=True) as db:
            src = self._active(db)
            if not src or src['run_id'] is None or (run_id is not None and int(run_id) != src['run_id']):
                return
            self._close_run(db, src)
            db.execute("""UPDATE source SET run_id=NULL, epoch=epoch+1, ready=0, last_key=NULL,
                          updated_at=CURRENT_TIMESTAMP WHERE id=1""")

    def vehicle_unconfirmed(self):
        """PLC reconnect may later confirm the SAME run; only a true end permanently closes it."""
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            reason = 'PLC 重连，车次尚未确认'
            self._hold_waiting(db, reason)
            self._end_manual_window(db, reason)
            self._quarantine_candidates(db, reason)
            db.execute("""UPDATE source SET run_id=NULL,epoch=epoch+1,ready=0,gap=1,
                          last_key=NULL,updated_at=CURRENT_TIMESTAMP WHERE id=1""")

    def submit(self, key, run_id, pallet_seq):
        key, run_id, pallet_seq = str(key), int(run_id), int(pallet_seq)
        if not key or run_id < 1 or pallet_seq < 1:
            raise ValueError('梅卡叉取缺少有效的事件、车次或托盘序号')
        with self._connection(write=True) as db:
            src = self._active(db)
            if not src:
                return
            prior = db.execute('SELECT run_id,pallet_seq FROM pick WHERE key=?', (key,)).fetchone()
            if prior:
                if tuple(prior) != (run_id, pallet_seq):
                    raise ValueError(f'同一梅卡叉取事件的车次或托盘序号发生变化：{key}')
                return
            reason = '' if src['run_id'] == run_id else '叉取时未确认本车的采集边界'
            if src['gap'] and not src['ready']:
                reason = '叉取信号到达时目录或车次边界中断'
            if db.execute(
                'SELECT 1 FROM pick WHERE run_id=? AND pallet_seq=?', (run_id, pallet_seq)
            ).fetchone():
                reason = '同一车次托盘序号出现不同叉取事件'
            if db.execute("SELECT 1 FROM placement WHERE state IN ('preflight','armed')").fetchone():
                reason = '叉取信号与人工拍摄窗口重叠'
                self._end_manual_window(db, reason)
                db.execute('UPDATE source SET epoch=epoch+1,gap=1,ready=0 WHERE id=1')
            if db.execute("SELECT 1 FROM pick WHERE state='waiting'").fetchone():
                reason = '两次叉取之间没有完成当次目录快照'
                self._hold_waiting(db, reason)
            db.execute(
                'INSERT INTO pick(key,run_id,pallet_seq,state,debt,reason) VALUES(?,?,?,?,?,?)',
                (key, run_id, pallet_seq, 'review' if reason else 'waiting', bool(reason), reason),
            )
            if src['run_id'] == run_id:
                db.execute('UPDATE source SET last_key=?, updated_at=CURRENT_TIMESTAMP WHERE id=1', (key,))

    def scan_token(self):
        with self._connection(write=True) as db:
            src = self._active(db)
            if not src:
                return None
            expired = db.execute(
                """UPDATE placement SET state='review',debt=1,
                                  reason='人工拍摄窗口超时',updated_at=CURRENT_TIMESTAMP
                                  WHERE state='armed' AND expires_at<=?""",
                (time.time(),),
            ).rowcount
            if expired:
                db.execute('UPDATE source SET epoch=epoch+1,gap=1,ready=0 WHERE id=1')
                src = self._active(db)
            return (src['session'], src['epoch'], src['last_key'])

    def scan_gap(self, token=None):
        with self._connection(write=True) as db:
            src = self._active(db)
            if not src or (token is not None and token[:2] != (src['session'], src['epoch'])):
                return
            self._hold_waiting(db, '共享目录观察中断，照片归属待核对')
            self._end_manual_window(db, '共享目录观察中断')
            self._quarantine_candidates(db, '读取共享目录中断')
            db.execute("""UPDATE source SET epoch=epoch+1, ready=0, gap=1,
                          updated_at=CURRENT_TIMESTAMP WHERE id=1""")

    def needs_full_scan(self):
        with self._connection() as db:
            return bool(db.execute("SELECT 1 FROM placement WHERE state='preflight'").fetchone())

    @staticmethod
    def _outstanding(db):
        return bool(
            db.execute("""SELECT 1 FROM pick WHERE debt=1 UNION ALL
                                  SELECT 1 FROM placement WHERE debt=1 LIMIT 1""").fetchone()
        )

    def observe(self, token, photos, *, full=False):
        """The first inventory started after a fork fixes the latest RGB or closes that event for review."""
        from scripts.camera_sync_core import mech_image_is_owned

        visible = {str(path).replace('\\', '/').casefold(): (path, stamp) for path, stamp in photos.items()}
        with self._lock:
            new = [_photo(*visible[k]) for k in visible.keys() - self._seen]
            with self._connection(write=True) as db:
                src = self._active(db)
                if not src or not token or token[:2] != (src['session'], src['epoch']):
                    return
                # The last known maximum is also used to reject a camera exposure that appeared late.
                high = db.execute('SELECT MAX(stamp) FROM photo').fetchone()[0] or ''
                manual = db.execute(
                    "SELECT * FROM placement WHERE state IN ('preflight','armed')"
                ).fetchone()
                waiting = db.execute("SELECT * FROM pick WHERE state='waiting'").fetchone()
                cut_matches = waiting and token[2] == waiting['key']
                debt = self._outstanding(db)
                if not src['indexed']:
                    db.executemany(
                        """INSERT OR IGNORE INTO photo(identity,rgb,stamp,anchor,state)
                                      VALUES(?,?,?,?,'baseline')""",
                        new,
                    )
                    if waiting:
                        self._hold_waiting(db, '首次清点完成前的叉取无法区别于历史照片')
                else:
                    reason = ''
                    if not src['ready'] or src['gap']:
                        reason = '照片落在目录清点、断线或换车的边界'
                    elif src['run_id'] is None:
                        reason = '车间空档期的照片'
                    # An unresolved earlier debt is local bookkeeping only. It must
                    # not poison every new shutter into review, otherwise a single
                    # failed pick cascades debt onto every following pallet. Debt is
                    # still consumed by _pay_one below and still blocks a manual
                    # shooting window via _outstanding(); only the chain is cut.
                    new_capture = False
                    for ident, rgb, stamp, anchor in new:
                        owned = mech_image_is_owned(self.source, self.stage, rgb)
                        why = reason or ('迟到的拍摄时间早于已观察的照片' if stamp < high else '')
                        state = 'owned' if owned else 'review' if why else 'available'
                        db.execute(
                            """INSERT OR IGNORE INTO photo(identity,rgb,stamp,anchor,run_id,state,reason)
                                      VALUES(?,?,?,?,?,?,?)""",
                            (ident, rgb, stamp, anchor, src['run_id'], state, why),
                        )
                        # A copied/renamed old RGB, manual reservation, or clock
                        # rollback cannot account for an unobserved shutter.
                        if not owned and stamp > high:
                            new_capture = True
                    # Consume an OLD obligation before deciding whether the current
                    # event itself has no attributable source. In particular an old
                    # manual shutter must never be displaced by the newly held pick.
                    # At most one: several RGBs in one poll may be one pallet's burst.
                    if new_capture and debt:
                        self._pay_one(db)
                    if manual and manual['state'] == 'armed':
                        self._observe_placement(db, manual, new, high, reason)
                    elif cut_matches:
                        self._select_latest(db, src, waiting, visible, reason, high)
                    if new_capture and src['gap']:
                        db.execute('UPDATE source SET gap=0 WHERE id=1')
                if not src['ready'] or not src['indexed']:
                    db.execute("""UPDATE source SET ready=1,indexed=1,updated_at=CURRENT_TIMESTAMP
                                  WHERE id=1""")
                if manual and manual['state'] == 'preflight' and full:
                    if (
                        self._outstanding(db)
                        or db.execute('SELECT gap FROM source WHERE id=1').fetchone()[0]
                    ):
                        self._end_manual_window(db, '清点完成，仍有跨车或断档照片待核对，请核实后再拍摄')
                    else:
                        db.execute(
                            """UPDATE placement SET state='armed',expires_at=?,updated_at=CURRENT_TIMESTAMP
                                      WHERE key=? AND state='preflight'""",
                            (time.time() + PLACE_WINDOW_SECONDS, manual['key']),
                        )
            self._seen.update(row[0] for row in new)

    def _select_latest(self, db, src, pick, visible, reason, high):
        from scripts.camera_sync_core import reserve_indexed_mech_image

        key = pick['key']
        stamp = max((value[1] for value in visible.values()), default='')
        newest = [ident for ident, value in visible.items() if value[1] == stamp]
        item = None
        if not reason:
            if not newest:
                reason = '本次叉取快照中没有彩色图'
            elif len(newest) != 1 or stamp < high:
                reason = '最新拍摄时间不唯一或已观察的最新文件已消失'
            else:
                item = db.execute('SELECT * FROM photo WHERE identity=?', (newest[0],)).fetchone()
                if item['state'] in ('manual', 'owned'):
                    reason = '快照中最新照片已被人工拍摄或先前事件领取'
                elif item['state'] != 'available' or item['run_id'] != src['run_id']:
                    reason = '最新照片已领取、属于其他车次或尚待核对'
                elif db.execute(
                    'SELECT 1 FROM photo WHERE anchor=? AND identity<>? LIMIT 1',
                    (item['anchor'], item['identity']),
                ).fetchone():
                    reason = '同一次拍摄存在重复路径'
                elif not reserve_indexed_mech_image(self.source, self.stage, key, item['rgb']):
                    reason = '快照中最新照片的来源回执已有归属'
        if reason:
            # The request is terminal: never give a later photo to this key.
            # If the latest cannot account for this shutter, the first later new
            # exposure is held for review before following picks may claim a photo.
            # On the normal recovery path an idle poll sees that late exposure;
            # a separately observed newer RGB is then eligible for the next pallet.
            # A tied set of genuinely unassigned current-run images already gives
            # this shutter candidates; retain them all for review without adding debt.
            covered = False
            if len(newest) > 1 and not (src['gap'] or not src['ready'] or stamp < high):
                covered = all(
                    db.execute(
                        "SELECT 1 FROM photo WHERE identity=? AND run_id=? AND state='available'",
                        (ident, src['run_id']),
                    ).fetchone()
                    for ident in newest
                )
            hint = str(visible[newest[0]][0]).replace('\\', '/') if len(newest) == 1 else None
            db.execute(
                """UPDATE pick SET state='review',debt=?,reason=?,
                          candidate_rgb=?,candidate_stamp=?,updated_at=CURRENT_TIMESTAMP
                          WHERE key=?""",
                (not covered, reason, hint, stamp if hint else None, key),
            )
            # Uncertain maximums may not be picked by a later forklift.
            for ident in newest:
                db.execute(
                    "UPDATE photo SET state='review',reason=? WHERE identity=? AND state='available'",
                    (reason, ident),
                )
            return
        self._claim(db, key, item['identity'], item['rgb'], item['stamp'])

    def _observe_placement(self, db, req, new, high, boundary):
        from scripts.camera_sync_core import reserve_indexed_mech_manual

        if time.time() >= req['expires_at']:
            self._end_manual_window(db, '人工拍摄窗口超时')
            db.execute("UPDATE source SET gap=1 WHERE id=1")
            for ident, *_ in new:
                db.execute(
                    "UPDATE photo SET state='review',reason='人工拍摄窗口超时' WHERE identity=? AND state='available'",
                    (ident,),
                )
            return
        if not new:
            return
        reason = boundary
        if len(new) != 1 or new[0][2] <= high:
            reason = '人工窗口内新增多张照片或发现迟到文件'
        if not reason:
            ident, rgb, stamp, _ = new[0]
            if reserve_indexed_mech_manual(self.source, self.stage, req['key'], rgb):
                db.execute(
                    """UPDATE placement SET state='preview',rgb=?,stamp=?,updated_at=CURRENT_TIMESTAMP
                              WHERE key=?""",
                    (rgb, stamp, req['key']),
                )
                db.execute(
                    "UPDATE photo SET state='manual',key=?,reason='' WHERE identity=?", (req['key'], ident)
                )
                return
            reason = '人工候选照片已经被其他事件领取'
        db.execute(
            """UPDATE placement SET state='review',reason=?,updated_at=CURRENT_TIMESTAMP
                      WHERE key=?""",
            (reason, req['key']),
        )
        for ident, *_ in new:
            db.execute(
                "UPDATE photo SET state='review',reason=? WHERE identity=? AND state='available'",
                (reason, ident),
            )

    @staticmethod
    def _claim(db, key, identity, rgb, stamp):
        db.execute("UPDATE photo SET state='claimed', key=?, reason='' WHERE identity=?", (key, identity))
        db.execute(
            """UPDATE pick SET state='preview', rgb=?, stamp=?, debt=0, reason='',
                      updated_at=CURRENT_TIMESTAMP WHERE key=?""",
            (rgb, stamp, key),
        )

    def import_claim(self, key, run_id, pallet_seq, rgb, stamp):
        """Restore only an already-reserved legacy source identity; never find a new photo for it."""
        from scripts.camera_sync_core import reserve_indexed_mech_image

        identity, rgb, stamp, anchor = _photo(rgb, stamp)
        key, run_id, pallet_seq = str(key), int(run_id), int(pallet_seq)
        with self._lock:
            with self._connection(write=True) as db:
                if not self._active(db):
                    return False
                event = db.execute('SELECT * FROM pick WHERE key=?', (key,)).fetchone()
                if event and (event['run_id'] != run_id or event['pallet_seq'] != pallet_seq):
                    raise ValueError('历史梅卡回执与原车次或托盘号不符')
                if event and event['state'] != 'waiting':
                    return bool(
                        event['state'] != 'review'
                        and event['rgb']
                        and event['rgb'].casefold() == rgb.casefold()
                    )
                old = db.execute('SELECT * FROM photo WHERE identity=?', (identity,)).fetchone()
                if not event:
                    db.execute(
                        "INSERT INTO pick(key,run_id,pallet_seq,state) VALUES(?,?,?,'waiting')",
                        (key, run_id, pallet_seq),
                    )
                conflict = old and old['key'] not in (key, None)
                if conflict or not reserve_indexed_mech_image(self.source, self.stage, key, rgb):
                    db.execute(
                        """UPDATE pick SET state='review', reason='历史照片归属冲突',
                                  updated_at=CURRENT_TIMESTAMP WHERE key=?""",
                        (key,),
                    )
                    return False
                db.execute(
                    """INSERT OR IGNORE INTO photo(identity,rgb,stamp,anchor,state)
                              VALUES(?,?,?,?,'claimed')""",
                    (identity, rgb, stamp, anchor),
                )
                self._claim(db, key, identity, rgb, stamp)
            self._seen.add(identity)
            return True

    def import_review(self, key, run_id, pallet_seq, reason, *, outstanding=False):
        """Import an unresolved PLC receipt without ever selecting a photo for its key."""
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """INSERT OR IGNORE INTO pick(key,run_id,pallet_seq,state,debt,reason)
                          VALUES(?,?,?,'review',?,?)""",
                (str(key), int(run_id), int(pallet_seq), bool(outstanding), reason),
            )

    def arm_place(self, run_id, pallet_seq):
        run_id, pallet_seq = int(run_id), int(pallet_seq)
        if pallet_seq < 1:
            raise ValueError('请先选择托盘序号')
        with self._connection(write=True) as db:
            src = self._active(db)
            if not src or src['run_id'] != run_id:
                raise ValueError('只能为本轮监听的当前车辆准备拍照')
            if db.execute("SELECT 1 FROM placement WHERE state IN ('preflight','armed')").fetchone():
                raise ValueError('已有人工拍摄窗口尚未结束')
            if db.execute(
                """SELECT 1 FROM placement WHERE run_id=? AND pallet_seq=?
                             AND state IN ('preview','available','complete')""",
                (run_id, pallet_seq),
            ).fetchone():
                raise ValueError('本托盘已经有人工拍摄记录')
            if db.execute("SELECT 1 FROM pick WHERE state='waiting'").fetchone():
                raise ValueError('正在确认叉取信号的最新照片，请稍后准备人工拍摄')
            key = 'place-' + uuid4().hex
            db.execute(
                """INSERT INTO placement(key,run_id,pallet_seq,state)
                          VALUES(?,?,?,'preflight')""",
                (key, run_id, pallet_seq),
            )
            db.execute('UPDATE source SET epoch=epoch+1,updated_at=CURRENT_TIMESTAMP WHERE id=1')
            return key

    def cancel_place(self, key=None, reason='人工取消拍摄'):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            req = db.execute(
                """SELECT * FROM placement WHERE (? IS NULL OR key=?)
                              AND state IN ('preflight','armed','preview','available')
                              ORDER BY rowid DESC LIMIT 1""",
                (key, key),
            ).fetchone()
            if not req:
                return
            owed = req['state'] == 'armed'
            db.execute(
                """UPDATE placement SET state=?,debt=?,reason=?,updated_at=CURRENT_TIMESTAMP
                          WHERE key=?""",
                ('review' if owed else 'cancelled', owed, reason, req['key']),
            )
            if req['rgb']:
                db.execute(
                    "UPDATE photo SET state='review',reason=? WHERE key=? AND state='manual'",
                    (reason, req['key']),
                )
            db.execute(
                """UPDATE source SET epoch=epoch+1,gap=MAX(gap,?),updated_at=CURRENT_TIMESTAMP
                          WHERE id=1""",
                (owed,),
            )

    def placements(self, run_id=None):
        with self._connection() as db:
            sql = 'SELECT * FROM placement'
            if run_id is None:
                if not self._active(db):
                    return []
                return [
                    dict(r)
                    for r in db.execute(
                        sql + " WHERE state IN ('preflight','armed','preview','available') ORDER BY rowid"
                    )
                ]
            return [dict(r) for r in db.execute(sql + ' WHERE run_id=? ORDER BY rowid', (run_id,))]

    def place_preview_done(self, key, local_path):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """UPDATE placement SET state='available',local_path=?,updated_at=CURRENT_TIMESTAMP
                          WHERE key=? AND state='preview'""",
                (str(local_path), key),
            )

    def place_complete(self, key):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """UPDATE placement SET state='complete',updated_at=CURRENT_TIMESTAMP
                          WHERE key=? AND state='available'""",
                (key,),
            )

    def reject_place(self, key, reason):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """UPDATE placement SET state='review',reason=?,updated_at=CURRENT_TIMESTAMP
                          WHERE key=? AND state IN ('preview','available')""",
                (reason, key),
            )
            db.execute(
                "UPDATE photo SET state='review',reason=? WHERE key=? AND state='manual'", (reason, key)
            )

    def transfers(self):
        with self._connection() as db:
            if not self._active(db):
                return []
            return _records(
                db.execute("""SELECT * FROM pick WHERE state IN ('preview','inputs','register')
                                          ORDER BY rowid""")
            )

    def status(self, run_id):
        with self._connection() as db:
            return _records(
                db.execute('SELECT * FROM pick WHERE run_id=? ORDER BY pallet_seq,rowid', (run_id,))
            )

    def preview_done(self, key):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """UPDATE pick SET state='inputs', updated_at=CURRENT_TIMESTAMP
                          WHERE key=? AND state='preview'""",
                (key,),
            )

    def inputs_done(self, key, paths):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """UPDATE pick SET state='register', paths=?, updated_at=CURRENT_TIMESTAMP
                          WHERE key=? AND state='inputs'""",
                (json.dumps(list(paths), ensure_ascii=False), key),
            )

    def complete(self, key):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """UPDATE pick SET state='complete', updated_at=CURRENT_TIMESTAMP
                          WHERE key=? AND state='register'""",
                (key,),
            )

    def reject(self, key, reason):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                """UPDATE pick SET state='review', debt=0, reason=?, updated_at=CURRENT_TIMESTAMP
                          WHERE key=? AND state IN ('preview','inputs','register')""",
                (reason, key),
            )
            db.execute(
                "UPDATE photo SET state='review', reason=? WHERE key=? AND state='claimed'", (reason, key)
            )

    def reviews(self):
        with self._connection() as db:
            if not self._active(db):
                return []
            return [
                dict(r)
                for r in db.execute("""SELECT rgb, stamp, reason FROM photo
                                                   WHERE state='review' ORDER BY rowid LIMIT 100""")
            ]

    def review_done(self, rgb):
        with self._connection(write=True) as db:
            if not self._active(db):
                return
            db.execute(
                "UPDATE photo SET state='archived' WHERE identity=? AND state='review'",
                (str(rgb).replace('\\', '/').casefold(),),
            )
