"""Shared font, spacing and subdued native Qt workbench colors."""
from PySide6.QtGui import QFont


def interface_font():
    font = QFont()
    font.setFamilies(['Microsoft YaHei UI', 'Segoe UI', 'sans-serif'])
    font.setPointSize(10)
    return font


WORKBENCH_STYLE = """
QWidget { background:#f3f5f7; color:#28323e; font-family:'Microsoft YaHei UI','Segoe UI'; font-size:13px; }
QGroupBox { background:#ffffff; border:1px solid #d8dfe6; border-radius:5px; margin-top:10px; }
QGroupBox::title { subcontrol-origin:margin; left:10px; padding:0 4px; font-weight:600; }
QLabel { background:transparent; }
QLabel#sectionTitle { font-size:14px; font-weight:600; padding:6px 2px; }
QLabel#mutedLabel { color:#697684; }
QLabel#statusLabel { color:#35658b; font-weight:600; }
QLabel#cloudPlaceholder { background:#eaf0f5; border:1px solid #d8e1e9; border-radius:4px; color:#718091; font-size:14px; padding:24px; }
QTableWidget, QListWidget { background:#ffffff; alternate-background-color:#f7f9fb; gridline-color:#e5eaf0; border:1px solid #d8dfe6; border-radius:3px; selection-background-color:#dce8f2; selection-color:#243b50; }
QTableWidget::item { padding:7px 6px; border:0; }
QTableWidget#comparisonTable { font-size:14px; }
QTableWidget#comparisonTable::item { padding:5px 4px; }
QTableWidget#comparisonTable QHeaderView::section { font-size:14px; padding:8px 4px; }
QTableWidget#db200Table::item { padding:6px 4px; }
QTableWidget#db200Table QHeaderView::section { padding:8px 4px; }
QHeaderView::section { background:#edf1f5; color:#536172; border:0; border-right:1px solid #dce3ea; border-bottom:1px solid #dce3ea; padding:8px 6px; font-weight:600; }
QTabBar::tab { background:#e9eef3; padding:9px 11px; border:1px solid #d8dfe6; margin-right:2px; border-top-left-radius:4px; border-top-right-radius:4px; }
QTabBar::tab:selected { background:#ffffff; color:#315f85; border-bottom:2px solid #557e9f; font-weight:600; }
QTabBar#mainNavigation { font-size:16px; font-weight:600; }
QTabBar#mainNavigation::tab { min-height:24px; padding:11px 8px; margin-right:3px; color:#344b60; }
QTabBar#mainNavigation::tab:hover { background:#dfe9f2; border-color:#a8bdce; }
QTabBar#mainNavigation::tab:selected { background:#456d8e; color:#ffffff; border-color:#456d8e; border-bottom:3px solid #2d526f; font-weight:700; }
QPushButton { background:#ffffff; border:1px solid #c3ced8; border-radius:4px; min-height:24px; padding:3px 10px; }
QPushButton:hover { background:#edf3f8; border-color:#9cb0c1; }
QPushButton:pressed { background:#e1eaf2; }
QPushButton:disabled { color:#9ca6b1; background:#f0f3f6; border-color:#dce2e8; }
QPushButton#sourceMode { min-height:28px; padding:4px 16px; font-weight:600; }
QPushButton#sourceMode:checked { background:#456d8e; border:1px solid #456d8e; color:#ffffff; }
QPushButton#viewPreset { min-width:28px; min-height:24px; padding:3px 8px; }
QPushButton#viewPreset:checked { background:#e0ebf3; border-color:#688eac; color:#284e70; font-weight:600; }
QPushButton#primary { background:#456d8e; border-color:#456d8e; color:#ffffff; }
QPushButton#primary:hover { background:#375e7d; }
QPushButton#primary:disabled { background:#acbcc9; border-color:#acbcc9; }
QComboBox, QSpinBox { background:#ffffff; border:1px solid #c3ced8; border-radius:4px; min-height:24px; padding:3px 7px; }
QRadioButton, QCheckBox { background:transparent; spacing:5px; min-height:24px; }
QProgressBar { background:#e9eef3; border:1px solid #d8dfe6; border-radius:3px; min-height:22px; text-align:center; color:#526373; }
QProgressBar::chunk { background:#c0d4e3; border-radius:2px; }
QPlainTextEdit { background:#ffffff; border:1px solid #d8dfe6; padding:7px; }
QSplitter::handle { background:#f3f5f7; }
QScrollBar:vertical { width:11px; background:#f3f5f7; }
QScrollBar::handle:vertical { background:#c5ced7; min-height:28px; border-radius:4px; margin:2px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height:0; }
"""
