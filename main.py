# -*- coding: utf-8 -*-
"""现场装车系统入口：在项目根目录执行 `python main.py`。"""
from __future__ import annotations

import os
import sys
from tempfile import TemporaryDirectory

from PySide6.QtWidgets import QApplication, QMessageBox


def main() -> int:
    replay = '--offline-replay' in sys.argv[1:]
    if replay:
        # config creates its receive directories when imported. Scope them before loading UI modules.
        with TemporaryDirectory(prefix='jushen-offline-config-') as folder:
            previous = os.environ.get('JUSHEN_DATA_ROOT')
            os.environ['JUSHEN_DATA_ROOT'] = folder
            try:
                return _run_window(replay=True)
            finally:
                if previous is None:
                    os.environ.pop('JUSHEN_DATA_ROOT', None)
                else:
                    os.environ['JUSHEN_DATA_ROOT'] = previous
    return _run_window(replay=False)


def _run_window(*, replay: bool) -> int:
    from config import DB_LABEL
    from ui import MainWindow
    from ui_style import interface_font

    app = QApplication([arg for arg in sys.argv if arg != '--offline-replay'])
    app.setStyle("Fusion")
    app.setFont(interface_font())
    try:
        window = MainWindow(replay_mode=True) if replay else MainWindow()
    except Exception as exc:
        QMessageBox.critical(
            None,
            "系统启动失败",
            (f"离线回放初始化失败：\n{type(exc).__name__}: {exc}" if replay else
             f"无法连接 MySQL（{DB_LABEL}）或初始化界面：\n{type(exc).__name__}: {exc}\n\n"
             "请检查 MySQL 服务、账号密码，或设置 JUSHEN_MYSQL_* 环境变量。"),
        )
        return 1
    window.showMaximized()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
