from __future__ import annotations

DARK_STYLESHEET = """
QMainWindow, QDialog {
    background-color: #0D1117;
    color: #E6EDF3;
    font-family: "Segoe UI", "Inter", "Noto Sans CJK SC", sans-serif;
    font-size: 12px;
}

QWidget {
    color: #E6EDF3;
}

QGroupBox {
    background-color: #161B22;
    border: 1px solid #30363D;
    border-radius: 6px;
    margin-top: 10px;
    padding: 8px;
    font-weight: 600;
}

QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
    color: #8B949E;
}

QPushButton {
    background-color: #21262D;
    border: 1px solid #30363D;
    border-radius: 5px;
    padding: 5px 10px;
    color: #E6EDF3;
    font-weight: 500;
}

QPushButton:hover {
    background-color: #30363D;
    border-color: #8B949E;
}

QPushButton:pressed {
    background-color: #161B22;
}

QPushButton:disabled {
    background-color: #161B22;
    color: #484F58;
    border-color: #21262D;
}

QPushButton#primaryBtn {
    background-color: #1F6FEB;
    border-color: #388BFD;
    color: #FFFFFF;
}

QPushButton#primaryBtn:hover {
    background-color: #388BFD;
}

QPushButton#successBtn {
    background-color: #238636;
    border-color: #2EA043;
    color: #FFFFFF;
}

QPushButton#successBtn:hover {
    background-color: #2EA043;
}

QPushButton#estopBtn {
    background-color: #DA3633;
    border: 2px solid #F85149;
    border-radius: 6px;
    color: #FFFFFF;
    font-size: 13px;
    font-weight: 800;
    padding: 6px 16px;
}

QPushButton#estopBtn:hover {
    background-color: #F85149;
}

QPushButton#estopBtn:pressed {
    background-color: #B62324;
}

QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {
    background-color: #0D1117;
    border: 1px solid #30363D;
    border-radius: 4px;
    padding: 4px 6px;
    color: #E6EDF3;
    selection-background-color: #1F6FEB;
}

QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QLineEdit:focus {
    border-color: #58A6FF;
}

QTreeWidget, QPlainTextEdit {
    background-color: #0D1117;
    border: 1px solid #30363D;
    border-radius: 4px;
    alternate-background-color: #131922;
}

QHeaderView::section {
    background-color: #161B22;
    color: #8B949E;
    border: none;
    border-right: 1px solid #21262D;
    border-bottom: 1px solid #30363D;
    padding: 4px 6px;
    font-weight: 600;
}

QTabWidget::pane {
    border: 1px solid #30363D;
    border-radius: 4px;
    background-color: #161B22;
}

QTabBar::tab {
    background-color: #0D1117;
    color: #8B949E;
    border: 1px solid #30363D;
    padding: 6px 14px;
    margin-right: 2px;
    border-top-left-radius: 4px;
    border-top-right-radius: 4px;
}

QTabBar::tab:selected {
    background-color: #161B22;
    color: #E6EDF3;
    border-bottom-color: #161B22;
    font-weight: 600;
}

QSplitter::handle {
    background-color: #21262D;
    width: 3px;
}

QLabel#badge {
    background-color: #161B22;
    border: 1px solid #30363D;
    border-radius: 4px;
    padding: 3px 8px;
    font-family: "JetBrains Mono", "Consolas", monospace;
    font-weight: 600;
}

QStatusBar {
    background-color: #161B22;
    border-top: 1px solid #30363D;
    color: #8B949E;
}
"""
