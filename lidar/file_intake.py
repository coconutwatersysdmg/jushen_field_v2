"""Stable-file intake; completed versions persist, errors can be retried."""
from pathlib import Path
import json
import os
import threading
import time


class StablePcdIntake:
    def __init__(self, *, stable_seconds=2, retry_seconds=10, state_path=None):
        self.stable_seconds=float(stable_seconds);self.retry_seconds=float(retry_seconds)
        if self.stable_seconds<0 or self.retry_seconds<0:raise ValueError('Negative file interval')
        self.state_path=Path(state_path) if state_path else None
        self._observed={};self._inflight={};self._retry={};self._completed={};self._baseline={}
        self._lock=threading.RLock()
        if self.state_path and self.state_path.is_file():
            try:
                data=json.loads(self.state_path.read_text(encoding='utf-8'))
                self._completed={k:tuple(v) for k,v in data.get('completed',{}).items()}
            except (OSError,ValueError,TypeError):pass

    @staticmethod
    def signature(path):
        s=Path(path).stat();return s.st_size,s.st_mtime_ns

    def prime(self, paths):
        """At startup consider the newest cloud; leave older history manual."""
        files=sorted((Path(p) for p in paths),key=lambda p:p.stat().st_mtime_ns,reverse=True)
        with self._lock:self._baseline={str(p.resolve()):self.signature(p) for p in files[1:]}

    def ready(self, paths, *, now=None):
        now=time.monotonic() if now is None else now;result=[]
        with self._lock:
            for value in paths:
                p=Path(value);key=str(p.resolve())
                try:signature=self.signature(p)
                except OSError:continue
                if p.suffix.lower()!='.pcd' or signature[0]<=0:continue
                previous=self._observed.get(key)
                if previous is None or previous[0]!=signature:
                    self._observed[key]=(signature,now);self._retry.pop(key,None)
                if (self._completed.get(key)==signature or self._baseline.get(key)==signature
                        or key in self._inflight or now<self._retry.get(key,0)):continue
                if now-self._observed[key][1]>=self.stable_seconds:result.append(p)
            return sorted(result,key=lambda p:p.stat().st_mtime_ns,reverse=True)

    def started(self, path):
        with self._lock:self._inflight[str(Path(path).resolve())]=self.signature(path)

    def finished(self, path, *, success, now=None):
        now=time.monotonic() if now is None else now;key=str(Path(path).resolve())
        with self._lock:
            signature=self._inflight.pop(key,None)
            if success and signature is not None:
                try:unchanged=self.signature(path)==signature
                except OSError:unchanged=False
                if unchanged:
                    self._completed[key]=signature
                    if self.state_path:
                        self.state_path.parent.mkdir(parents=True,exist_ok=True)
                        temporary=self.state_path.with_suffix('.tmp')
                        temporary.write_text(json.dumps({'version':1,'completed':self._completed}),encoding='utf-8')
                        os.replace(temporary,self.state_path)
            elif not success:self._retry[key]=now+self.retry_seconds
