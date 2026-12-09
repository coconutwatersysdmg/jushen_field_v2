"""Durable camera pull receipts waiting for their business records to commit."""
import hashlib
import json
from pathlib import Path

from services.vehicle_archive import _save


class CameraReceipts:
    def __init__(self, folder):
        self.folder = Path(folder)

    def _path(self, device, key):
        digest = hashlib.sha256((device + '/' + key).encode('utf8')).hexdigest()
        return self.folder / (digest + '.json')

    def retain(self, device, key, **data):
        path = self._path(device, key)
        receipt = dict(device=device, key=key, **data)
        if path.exists():
            if json.loads(path.read_text(encoding='utf8')) != receipt:
                raise ValueError('同一 PLC 事件收到了不同的文件回执')
            return
        _save(path, receipt)

    def complete(self, device, key):
        self._path(device, key).unlink(missing_ok=True)

    def pending(self):
        for path in sorted(self.folder.glob('*.json')):
            try:
                receipt = json.loads(path.read_text(encoding='utf8'))
                if not isinstance(receipt, dict) or self._path(receipt['device'], receipt['key']) != path:
                    raise ValueError('相机回执标识与文件名不符')
                yield receipt, None
            except (KeyError, ValueError, TypeError, OSError) as exc:
                yield None, f'{path.name}：{exc}'
