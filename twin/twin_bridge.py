# -*- coding: utf-8 -*-
"""QML 与 Python 之间的状态桥，沿用老项目 TwinBridge 接口。"""
from __future__ import annotations

import json

from PySide6.QtCore import Property, QObject, Signal


class TwinBridge(QObject):
    stateJsonChanged = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self._state_json = "{}"

    def getStateJson(self) -> str:
        return self._state_json

    stateJson = Property(str, getStateJson, notify=stateJsonChanged)

    def update_state(self, state) -> None:
        text = json.dumps(state or {}, ensure_ascii=False, default=str)
        if text != self._state_json:
            self._state_json = text
            self.stateJsonChanged.emit()
