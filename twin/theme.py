# -*- coding: utf-8 -*-
"""数字孪生视图的背景色，保持老系统浅色工控风格。"""
from __future__ import annotations

import os

from PySide6.QtGui import QColor

HMI_TWIN = "#d5dae2"
DARK_BG = "#0b1220"


def is_light_theme() -> bool:
    return os.getenv("JUSHEN_UI_THEME", "hmi").lower() != "dark"


def twin_clear_color() -> QColor:
    return QColor(HMI_TWIN if is_light_theme() else DARK_BG)
