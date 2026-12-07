# -*- coding: utf-8 -*-
"""现场装车系统入口：在项目根目录执行 `python main.py`。"""
from __future__ import annotations

import sys

from PySide6.QtWidgets import QApplication, QMessageBox

from config import DB_LABEL
from ui import MainWindow
from ui_style import interface_font


def main() -> int:
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setFont(interface_font())
    try:
        window = MainWindow()
    except Exception as exc:
        QMessageBox.critical(
            None,
            "系统启动失败",
            f"无法连接 MySQL（{DB_LABEL}）或初始化界面：\n"
            f"{type(exc).__name__}: {exc}\n\n"
            "请检查 MySQL 服务、账号密码，或设置 JUSHEN_MYSQL_* 环境变量。",
        )
        return 1
    window.showMaximized()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
