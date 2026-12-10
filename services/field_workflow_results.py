"""Publish independent field results after their source records have committed."""
import json
import threading
from queue import Queue
from services.hik_corner_groups import hik_display_corner


def field_step_status(run, board, radar, photos, pallets, reference):
    from flow import FlowEngine
    from services.hik_corner_groups import FLAT_SHOTS, STEPPED_SHOTS
    planned = set(STEPPED_SHOTS if board == 'high_low' else FLAT_SHOTS if board == 'flat' else ())
    current = {row.get('corner_no'): row for row in photos if row.get('corner_no') in planned}
    captured = {point for point, row in current.items() if row.get('photo_path')}
    solved = {point for point, row in current.items() if row.get('pose_status') == 'completed'
              and row.get('world_coordinate_frame') == 'world' and FlowEngine._world_ready(row)}
    pallet = max(pallets, key=lambda row: row.get('round_no') or 0, default={})
    def group(points):
        return '完成' if points and points == planned else '进行中' if points else '等待'
    scan = radar.get('processing_status')
    flags = [run is not None, '进行中' if scan in ('queued', 'running') else scan == 'completed',
             bool(reference.get('hik_guide_plc_coordinates')), group(captured), group(solved),
             bool(pallet.get('pick_photo_path')), FlowEngine._world_ready(pallet, 'pick_result_'),
             bool(pallet.get('pick_done')), bool(pallet.get('manual_observed_at')), bool(pallet.get('manual_recorded_at'))]
    return {f'S{n}': ('等待' if run is None else flag if isinstance(flag, str) else '完成' if flag else '等待')
            for n, flag in enumerate(flags, 1)}


class FieldWorkflowResults:
    def __init__(self, db, log, *, hik_world_xyz=None):
        self.db = db
        self.log = log
        self.hik_world_xyz = hik_world_xyz
        self._queue = Queue()
        self._closing = threading.Event()
        self._lock = threading.Lock()
        self._pending = set()
        self._thread = None

    def request(self, run, device=None, number=None):
        if run is None:
            return
        if device is None:
            for channel in ('radar', 'hik', 'mech'):
                self.request(run, channel)
            return
        task = (run, device, number)
        with self._lock:
            if self._closing.is_set() or task in self._pending:
                return
            self._pending.add(task)
            self._queue.put(task)
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="field-results", daemon=True)
                self._thread.start()

    def close(self):
        with self._lock:
            if not self._closing.is_set():
                self._closing.set()
                self._queue.put(None)
            return self._thread is None or not self._thread.is_alive()

    def _run(self):
        while (task := self._queue.get()) is not None:
            with self._lock:
                self._pending.discard(task)
            try:
                self.publish(*task)
            except Exception as exc:
                self.log(f'[流程留档] 车次 {task[0]} 的业务结果仍在原表，留档失败：{exc}')
                if not self._closing.wait(2):
                    self.request(*task)

    def publish(self, run, device=None, number=None):
        from flow import FlowEngine
        if device in (None, 'radar'):
            rows = self.db.fetch('radar_measure', where='run_id=%s AND source_mode=%s',
                                 params=(run, 'automatic'), order='measure_id DESC', limit=1)
            if rows and rows[0].get('processing_status') == 'completed':
                radar = rows[0]
                corners = radar.get('corners_json')
                if isinstance(corners, str):
                    corners = json.loads(corners)
                if isinstance(corners, list) and len(corners) in (4, 8):
                    self.db.save_field_result(run, None, 'RADAR', 'S2-雷达测量',
                                              FlowEngine.radar_payload(radar, corners))
        if device in (None, 'hik'):
            from services.hik_db200_compare import bind_result
            for row in self._latest('hik_photo', 'corner_no', 'photo_id', run, number).values():
                if (row.get('pose_status') == 'completed' and row.get('world_coordinate_frame') == 'world'
                        and row.get('photo_path') and FlowEngine._world_ready(row)):
                    if self.hik_world_xyz is not None:
                        xyz = self.hik_world_xyz(row)
                        if xyz is None:
                            continue
                        if row.get('sample_key'):
                            outcome = bind_result(self.db, photo_id=row['photo_id'], our_xyz=xyz, expected_photo=row)
                            if outcome.get('superseded'):
                                continue
                            if outcome.get('error'):
                                if outcome.get('retryable'):
                                    raise RuntimeError(outcome['error'])
                                self.log(f"[海康比对] 照片 {row['photo_id']} 待核对：{outcome['error']}")
                    point = hik_display_corner(row)
                    self.db.save_field_result(run, None, 'VISION_CORNER', f'S4-S5-角点{point}',
                                              FlowEngine.corner_payload(point, row))
        if device in (None, 'mech'):
            for seq, row in self._latest('pallet_task', 'round_no', 'pallet_id', run, number).items():
                if FlowEngine._world_ready(row, 'pick_result_') and FlowEngine._pick_result_ready(row):
                    self.db.save_field_result(run, row['pallet_id'], 'VISION_FORK', f'S7-插取{seq}',
                                              FlowEngine.pick_payload(seq, row))

    def _latest(self, table, identity, primary_key, run, number):
        where, params = 'run_id=%s', (run,)
        if number is not None:
            where += f' AND {identity}=%s'
            params += (number,)
        rows = self.db.fetch(table, where=where, params=params, order=primary_key)
        return {row[identity]: row for row in rows if row.get(identity) is not None}
