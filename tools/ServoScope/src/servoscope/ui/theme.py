from __future__ import annotations

PALETTE: dict[str, str] = {
    "bg_canvas": "#0A0D12",
    "bg_surface": "#11161F",
    "bg_card": "#161C27",
    "bg_elevated": "#1C2432",
    "bg_hover": "#232D3F",
    "border": "#242E40",
    "border_strong": "#334155",
    "text_primary": "#E6EDF3",
    "text_secondary": "#8B98AB",
    "text_muted": "#5A6577",
    "accent_cyan": "#38BDF8",
    "accent_blue": "#3B82F6",
    "accent_green": "#10B981",
    "accent_amber": "#F59E0B",
    "accent_red": "#EF4444",
    "accent_purple": "#A78BFA",
}

MONO_FONT_STACK = '"0xProto Nerd Font", "JetBrains Mono", "Cascadia Mono", "Consolas", monospace'
SANS_FONT_STACK = '"Segoe UI", "Microsoft YaHei UI", "Noto Sans CJK SC", "Inter", sans-serif'

# Curated multi-axis curve palette (high legibility on #0D1119 dark plot background)
MULTI_AXIS_COLORS: tuple[str, ...] = (
    "#38BDF8",  # Sky Cyan
    "#10B981",  # Emerald
    "#F59E0B",  # Amber
    "#A78BFA",  # Violet
    "#FB7185",  # Rose
    "#2DD4BF",  # Teal
    "#F97316",  # Orange
    "#818CF8",  # Indigo
)

DARK_STYLESHEET = f"""
/* ============================================================================
 * ServoScope — Saleae Logic 2 Dark Precision + ODrive Workbench Theme
 * ============================================================================ */

QMainWindow, QDialog {{
    background-color: {PALETTE["bg_canvas"]};
    color: {PALETTE["text_primary"]};
    font-family: {SANS_FONT_STACK};
    font-size: 12px;
}}

QWidget {{
    color: {PALETTE["text_primary"]};
    background-color: transparent;
}}

QScrollArea {{
    background-color: transparent;
    border: none;
}}

QScrollArea > QWidget > QWidget {{
    background-color: transparent;
}}

/* --- Structural Containers --- */
QFrame#TopBar {{
    background-color: {PALETTE["bg_surface"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 7px;
}}

QFrame#KpiStripFrame {{
    background-color: transparent;
    border: none;
}}

QFrame#Card, QFrame#PanelCard {{
    background-color: {PALETTE["bg_card"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 8px;
}}

QFrame#HeroCard {{
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #111D2E, stop:1 #161C27);
    border: 1px solid #263B59;
    border-radius: 8px;
}}

QFrame#InfoBanner {{
    background-color: #131A26;
    border: 1px solid #223047;
    border-left: 3px solid {PALETTE["accent_cyan"]};
    border-radius: 6px;
}}

QLabel#StepPill {{
    background-color: {PALETTE["bg_canvas"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 12px;
    padding: 4px 10px;
    font-size: 11px;
    font-weight: 600;
    color: {PALETTE["text_muted"]};
}}
QLabel#StepPill[state="active"] {{
    background-color: #0F2744;
    border-color: {PALETTE["accent_cyan"]};
    color: #7DD3FC;
}}
QLabel#StepPill[state="done"] {{
    background-color: #0F291E;
    border-color: {PALETTE["accent_green"]};
    color: #34D399;
}}
QLabel#StepPill[state="fail"] {{
    background-color: #2A1215;
    border-color: {PALETTE["accent_red"]};
    color: #FCA5A5;
}}

QProgressBar#UpgradeBar {{
    background-color: {PALETTE["bg_canvas"]};
    border: 1px solid {PALETTE["border_strong"]};
    border-radius: 8px;
    text-align: center;
    font-family: {MONO_FONT_STACK};
    font-size: 12px;
    font-weight: 700;
    min-height: 22px;
}}
QProgressBar#UpgradeBar::chunk {{
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #0284C7, stop:1 #38BDF8);
    border-radius: 7px;
}}

QFrame#SubBar {{
    background-color: {PALETTE["bg_surface"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 6px;
}}

QFrame#ControlDock {{
    background-color: {PALETTE["bg_surface"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 7px;
}}

QFrame#SideDrawer {{
    background-color: {PALETTE["bg_surface"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 7px;
}}

QFrame#ActivityRail {{
    background-color: #0D1119;
    border: 1px solid {PALETTE["border"]};
    border-radius: 7px;
}}

/* --- KPI Instrument Cards --- */
QFrame#KpiCard {{
    background-color: {PALETTE["bg_card"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 6px;
}}
QFrame#KpiCard[level="ok"] {{
    border-color: #1F4B3B;
}}
QFrame#KpiCard[level="warn"] {{
    border-color: {PALETTE["accent_amber"]};
    background-color: #211B10;
}}
QFrame#KpiCard[level="fault"] {{
    border-color: {PALETTE["accent_red"]};
    background-color: #2A1215;
}}
QFrame#KpiCard[level="accent"] {{
    border-color: #1E466E;
}}

QLabel#KpiTitle {{
    font-size: 10px;
    font-weight: 700;
    color: {PALETTE["text_secondary"]};
    letter-spacing: 0.6px;
}}

QLabel#KpiSub {{
    font-size: 10px;
    font-family: {MONO_FONT_STACK};
    color: {PALETTE["text_muted"]};
}}

QLabel#MonoValue {{
    font-family: {MONO_FONT_STACK};
    font-size: 15px;
    font-weight: 700;
    color: {PALETTE["text_primary"]};
}}

QLabel#SectionTitle {{
    font-size: 11px;
    font-weight: 700;
    color: {PALETTE["text_secondary"]};
    letter-spacing: 0.4px;
}}

QLabel#MutedNote {{
    color: {PALETTE["text_secondary"]};
    font-size: 11px;
}}

QLabel#VerdictBanner {{
    background-color: {PALETTE["bg_card"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 6px;
    padding: 8px 12px;
    font-family: {MONO_FONT_STACK};
    font-size: 13px;
    font-weight: 700;
}}
QLabel#VerdictBanner[state="pass"] {{
    background-color: #0F291E;
    border-color: {PALETTE["accent_green"]};
    color: #34D399;
}}
QLabel#VerdictBanner[state="fail"] {{
    background-color: #2A1215;
    border-color: {PALETTE["accent_red"]};
    color: #FCA5A5;
}}
QLabel#VerdictBanner[state="running"] {{
    background-color: #0F233A;
    border-color: {PALETTE["accent_cyan"]};
    color: #7DD3FC;
}}

/* --- GroupBox (also styles ProgrammerPanel & RTT drawer) --- */
QGroupBox {{
    background-color: {PALETTE["bg_card"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 7px;
    margin-top: 12px;
    padding: 10px 10px 8px 10px;
    font-weight: 600;
    color: {PALETTE["text_secondary"]};
}}

QGroupBox::title {{
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 6px;
    color: {PALETTE["text_secondary"]};
}}

QGroupBox#RttGroup {{
    background-color: {PALETTE["bg_surface"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 7px;
    margin-top: 8px;
    padding: 6px 10px 6px 10px;
}}

QGroupBox::indicator {{
    width: 14px;
    height: 14px;
    border-radius: 3px;
    border: 1px solid {PALETTE["border_strong"]};
    background-color: {PALETTE["bg_canvas"]};
}}

QGroupBox::indicator:checked {{
    background-color: {PALETTE["accent_cyan"]};
    border-color: {PALETTE["accent_cyan"]};
}}

/* --- Buttons --- */
QPushButton {{
    background-color: {PALETTE["bg_elevated"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 5px;
    padding: 5px 11px;
    color: {PALETTE["text_primary"]};
    font-weight: 500;
}}

QPushButton:hover {{
    background-color: {PALETTE["bg_hover"]};
    border-color: {PALETTE["border_strong"]};
}}

QPushButton:pressed {{
    background-color: {PALETTE["bg_surface"]};
}}

QPushButton:checked {{
    background-color: #163252;
    border-color: {PALETTE["accent_cyan"]};
    color: #FFFFFF;
}}

QPushButton:disabled {{
    background-color: #10141C;
    color: {PALETTE["text_muted"]};
    border-color: #1B2230;
}}

QPushButton#primaryBtn {{
    background-color: #1D4ED8;
    border: 1px solid #3B82F6;
    color: #FFFFFF;
    font-weight: 600;
}}
QPushButton#primaryBtn:hover {{
    background-color: #2563EB;
    border-color: #60A5FA;
}}
QPushButton#primaryBtn:disabled {{
    background-color: #162238;
    border-color: #1E3254;
    color: #5C6F8C;
}}

QPushButton#successBtn {{
    background-color: #047857;
    border: 1px solid #10B981;
    color: #FFFFFF;
    font-weight: 600;
}}
QPushButton#successBtn:hover {{
    background-color: #059669;
    border-color: #34D399;
}}

QPushButton#warnBtn {{
    background-color: #78350F;
    border: 1px solid {PALETTE["accent_amber"]};
    color: #FEF3C7;
    font-weight: 600;
}}
QPushButton#warnBtn:hover {{
    background-color: #92400E;
}}

QPushButton#estopBtn {{
    background-color: #B91C1C;
    border: 1px solid #F87171;
    border-radius: 6px;
    color: #FFFFFF;
    font-size: 13px;
    font-weight: 800;
    padding: 6px 16px;
    letter-spacing: 0.4px;
}}
QPushButton#estopBtn:hover {{
    background-color: #DC2626;
    border-color: #FCA5A5;
}}
QPushButton#estopBtn:pressed {{
    background-color: #991B1B;
}}

/* ODrive Segmented Toggle Buttons */
QPushButton#SegmentBtn {{
    background-color: {PALETTE["bg_canvas"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 4px;
    padding: 5px 8px;
    color: {PALETTE["text_secondary"]};
    font-weight: 600;
    font-size: 11px;
}}
QPushButton#SegmentBtn:hover {{
    color: {PALETTE["text_primary"]};
    background-color: {PALETTE["bg_elevated"]};
}}
QPushButton#SegmentBtn:checked {{
    background-color: #1D4ED8;
    border-color: {PALETTE["accent_blue"]};
    color: #FFFFFF;
}}
QPushButton#SegmentBtn[danger="true"]:checked {{
    background-color: #7F1D1D;
    border-color: {PALETTE["accent_red"]};
    color: #FECACA;
}}

/* ODrive Precision Nudge Buttons */
QPushButton#NudgeBtn {{
    background-color: {PALETTE["bg_canvas"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 4px;
    padding: 4px 2px;
    font-family: {MONO_FONT_STACK};
    font-size: 11px;
    font-weight: 600;
}}
QPushButton#NudgeBtn:hover {{
    background-color: {PALETTE["bg_hover"]};
    border-color: {PALETTE["accent_cyan"]};
}}

/* Logic 2 Ultra-Slim Activity Rail Buttons */
QPushButton#RailBtn {{
    background-color: transparent;
    border: none;
    border-left: 3px solid transparent;
    border-radius: 0px;
    padding: 12px 2px;
    color: {PALETTE["text_secondary"]};
    font-size: 11px;
    font-weight: 600;
}}
QPushButton#RailBtn:hover {{
    color: {PALETTE["text_primary"]};
    background-color: {PALETTE["bg_card"]};
}}
QPushButton#RailBtn:checked {{
    color: {PALETTE["accent_cyan"]};
    background-color: {PALETTE["bg_surface"]};
    border-left: 3px solid {PALETTE["accent_cyan"]};
}}

QPushButton#GhostBtn {{
    background-color: transparent;
    border: 1px solid transparent;
    color: {PALETTE["text_secondary"]};
    padding: 4px 8px;
}}
QPushButton#GhostBtn:hover {{
    background-color: {PALETTE["bg_elevated"]};
    border-color: {PALETTE["border"]};
    color: {PALETTE["text_primary"]};
}}

/* --- Inputs --- */
QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {{
    background-color: {PALETTE["bg_canvas"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 5px;
    padding: 4px 7px;
    color: {PALETTE["text_primary"]};
    selection-background-color: #1D4ED8;
}}

QSpinBox, QDoubleSpinBox {{
    font-family: {MONO_FONT_STACK};
}}

QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QLineEdit:focus {{
    border-color: {PALETTE["accent_cyan"]};
}}

QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QLineEdit:disabled {{
    background-color: #0D1017;
    color: {PALETTE["text_muted"]};
    border-color: #1A2130;
}}

QComboBox::drop-down {{
    border: none;
    width: 20px;
}}

QComboBox QAbstractItemView {{
    background-color: {PALETTE["bg_card"]};
    border: 1px solid {PALETTE["border_strong"]};
    selection-background-color: #1D4ED8;
    color: {PALETTE["text_primary"]};
}}

QCheckBox {{
    spacing: 6px;
    color: {PALETTE["text_primary"]};
}}

QCheckBox::indicator {{
    width: 15px;
    height: 15px;
    border-radius: 3px;
    border: 1px solid {PALETTE["border_strong"]};
    background-color: {PALETTE["bg_canvas"]};
}}
QCheckBox::indicator:checked {{
    background-color: {PALETTE["accent_blue"]};
    border-color: {PALETTE["accent_cyan"]};
}}
QCheckBox::indicator:disabled {{
    background-color: #0D1017;
    border-color: #1F2937;
}}

/* --- Slider --- */
QSlider::groove:horizontal {{
    height: 4px;
    background: {PALETTE["bg_canvas"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 2px;
}}
QSlider::sub-page:horizontal {{
    background: {PALETTE["accent_cyan"]};
    border-radius: 2px;
}}
QSlider::handle:horizontal {{
    width: 14px;
    height: 14px;
    margin: -6px 0;
    border-radius: 7px;
    background: #E6EDF3;
    border: 2px solid {PALETTE["accent_blue"]};
}}
QSlider::handle:horizontal:hover {{
    background: #FFFFFF;
    border-color: {PALETTE["accent_cyan"]};
}}

/* --- Tables, Trees, Consoles --- */
QTreeWidget, QTableWidget, QPlainTextEdit {{
    background-color: #0D1119;
    border: 1px solid {PALETTE["border"]};
    border-radius: 6px;
    alternate-background-color: #111622;
    gridline-color: #1C2333;
    selection-background-color: #1E3A5F;
    selection-color: #FFFFFF;
}}

QPlainTextEdit {{
    font-family: {MONO_FONT_STACK};
    font-size: 11px;
}}

QHeaderView::section {{
    background-color: {PALETTE["bg_card"]};
    color: {PALETTE["text_secondary"]};
    border: none;
    border-right: 1px solid {PALETTE["border"]};
    border-bottom: 1px solid {PALETTE["border"]};
    padding: 5px 8px;
    font-weight: 600;
    font-size: 11px;
}}

/* --- Tabs --- */
QTabWidget::pane {{
    border: 1px solid {PALETTE["border"]};
    border-radius: 7px;
    background-color: {PALETTE["bg_canvas"]};
    top: -1px;
}}

QTabBar::tab {{
    background-color: {PALETTE["bg_surface"]};
    color: {PALETTE["text_secondary"]};
    border: 1px solid {PALETTE["border"]};
    border-bottom: none;
    padding: 7px 16px;
    margin-right: 3px;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    font-weight: 600;
}}

QTabBar::tab:hover {{
    color: {PALETTE["text_primary"]};
    background-color: {PALETTE["bg_card"]};
}}

QTabBar::tab:selected {{
    background-color: {PALETTE["bg_card"]};
    color: {PALETTE["accent_cyan"]};
    border-color: {PALETTE["border_strong"]};
    border-top: 2px solid {PALETTE["accent_cyan"]};
}}

/* --- Progress Bars --- */
QProgressBar {{
    background-color: {PALETTE["bg_canvas"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 4px;
    text-align: center;
    font-family: {MONO_FONT_STACK};
    font-size: 11px;
    height: 16px;
}}
QProgressBar::chunk {{
    background-color: {PALETTE["accent_blue"]};
    border-radius: 3px;
}}

QProgressBar#KpiBar {{
    background-color: {PALETTE["bg_canvas"]};
    border: none;
    border-radius: 2px;
    max-height: 3px;
}}
QProgressBar#KpiBar::chunk {{
    background-color: {PALETTE["accent_cyan"]};
    border-radius: 2px;
}}

/* --- Badges, Splitters, StatusBar --- */
QLabel#badge {{
    background-color: {PALETTE["bg_card"]};
    border: 1px solid {PALETTE["border"]};
    border-radius: 5px;
    padding: 3px 9px;
    font-family: {MONO_FONT_STACK};
    font-size: 11px;
    font-weight: 600;
}}

QSplitter::handle {{
    background-color: {PALETTE["border"]};
    width: 2px;
    height: 2px;
}}
QSplitter::handle:hover {{
    background-color: {PALETTE["accent_cyan"]};
}}

QStatusBar {{
    background-color: {PALETTE["bg_surface"]};
    border-top: 1px solid {PALETTE["border"]};
    color: {PALETTE["text_secondary"]};
    font-family: {MONO_FONT_STACK};
    font-size: 11px;
}}

/* --- Sleek Dark Scrollbars --- */
QScrollBar:vertical {{
    background: {PALETTE["bg_canvas"]};
    width: 8px;
    margin: 0;
}}
QScrollBar::handle:vertical {{
    background: #2B3548;
    min-height: 24px;
    border-radius: 4px;
}}
QScrollBar::handle:vertical:hover {{
    background: #475569;
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0;
}}
QScrollBar:horizontal {{
    background: {PALETTE["bg_canvas"]};
    height: 8px;
    margin: 0;
}}
QScrollBar::handle:horizontal {{
    background: #2B3548;
    min-width: 24px;
    border-radius: 4px;
}}
QScrollBar::handle:horizontal:hover {{
    background: #475569;
}}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {{
    width: 0;
}}
"""
