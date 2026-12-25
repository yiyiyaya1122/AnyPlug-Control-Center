from PyQt5.QtCore import QByteArray, Qt
from PyQt5.QtGui import QIcon, QPainter, QPixmap
from PyQt5.QtSvg import QSvgRenderer

ICONS = {
    "logo": '<path d="M3 19 10.4 4.7a1.8 1.8 0 0 1 3.2 0L21 19h-4l-2.3-4.4H9.2L7 19z"/><path d="M10.2 12.5h3.6L12 9z"/>',
    "Overview": '<path d="m3 10 9-7 9 7v10H3z"/><path d="M9 20v-6h6v6"/>',
    "Robot": '<path d="M4 20h15M7 20v-3l3-6m1-3 5-4 4 4-2 3"/><circle cx="10" cy="10" r="2.5"/><path d="m19 10 2 2-1 2"/>',
    "End Effector": '<path d="M9 3h6v6H9zM8 9v5l-4 3v4m12-12v5l4 3v4M8 16h8"/>',
    "Cameras": '<rect x="3" y="6" width="18" height="13" rx="2"/><path d="M8 6l1-2h6l1 2"/><circle cx="12" cy="12.5" r="3.1"/>',
    "Force / Torque": '<path d="M3 13h4l3-7 4 12 3-5h4"/>',
    "Conveyor": '<rect x="2.5" y="8" width="19" height="8" rx="4"/><path d="M7 16v4m10-4v4M7.5 12h.1m4.4 0h.1m4.4 0h.1"/>',
    "Tasks": '<rect x="5" y="4" width="14" height="17" rx="2"/><path d="M9 4V2h6v2M9 10h6m-6 4h6m-6 4h4"/>',
    "Calibration": '<circle cx="12" cy="12" r="7"/><path d="M12 2v5m0 10v5M2 12h5m10 0h5"/><circle cx="12" cy="12" r="2"/>',
    "Diagnostics": '<path d="M3 5h18v13H3zM8 22h8m-4-4v4M6 12h3l2-4 2 7 2-3h3"/>',
    "Settings": '<path d="M4 7h16M4 12h16M4 17h16"/><circle cx="8" cy="7" r="2"/><circle cx="15" cy="12" r="2"/><circle cx="10" cy="17" r="2"/>',
    "collapse": '<path d="M4 4h16v16H4zm5 0v16m7-11-3 3 3 3"/>',
    "expand": '<path d="M8 3H3v5m13-5h5v5M3 16v5h5m13-5v5h-5"/>',
    "play": '<path d="m8 5 11 7-11 7z"/>',
    "pause": '<path d="M9 5v14m6-14v14"/>',
    "stop": '<rect x="6" y="6" width="12" height="12" rx="1"/>',
}


def icon(name, color="#a6b9cb", size=18):
    body = ICONS[name]
    svg = ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" '
           f'stroke="{color}" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round">{body}</svg>')
    renderer = QSvgRenderer(QByteArray(svg.encode()))
    pixmap = QPixmap(size, size)
    pixmap.fill(Qt.transparent)
    painter = QPainter(pixmap)
    renderer.render(painter)
    painter.end()
    return QIcon(pixmap)


QSS = """
QMainWindow, QWidget#app { background: #0d1117; }
QWidget { color: #e6edf3; font-family: "DejaVu Sans"; font-size: 13px; }
QFrame#top, QFrame#nav, QFrame#footer { background: #111820; }
QFrame#top { border-bottom: 1px solid #293948; }
QFrame#nav { border-right: 1px solid #293948; }
QFrame#footer { border-top: 1px solid #293948; }
QFrame#panel { background: #161e28; border: 1px solid #2b3947; border-radius: 7px; }
QFrame#robotStateCard, QFrame#controlCard { background: #19232f; border: 1px solid #314151; border-radius: 6px; }
QFrame#robotStateCard QLabel#chip[tone="blue"] { background: #223b52; color: #a4d8ff; }
QLabel#robotNativeMode, QLabel#robotWrenchValue { font-family: "DejaVu Sans Mono"; font-size: 11px; }
QLabel#robotNativeMode { color: #9aabbb; }
QLineEdit#robotStateReadback {
    font-family: "DejaVu Sans Mono"; font-size: 11px; padding: 4px 6px;
    background: #111a23; selection-background-color: #1d6f84;
}
QPushButton#robotStateCopy { padding: 2px 6px; min-height: 16px; font-size: 11px; }
QPushButton#robotStateCopy:enabled { color: #91e8f4; border-color: #2f6270; }
QLabel#brand { font-size: 20px; font-weight: 700; }
QLabel { background: transparent; border: none; selection-background-color: #1d6f84; selection-color: #ffffff; }
QLabel#caption { font-size: 11px; font-weight: 600; color: #7d91a3; }
QLabel#heading { font-size: 26px; font-weight: 700; }
QLabel#section { font-size: 14px; font-weight: 700; color: #eef4f8; }
QLabel#metric { font: 20px "DejaVu Sans Mono"; color: #61dfef; }
QLabel#muted { color: #7d91a3; font-weight: 600; }
QLabel#calibNotice {
    padding: 7px 9px; border-radius: 5px; font-size: 13px; font-weight: 600;
    color: #c5d4e0; background: #1a2632; border: 1px solid #2c3e4e;
}
QLabel#calibNotice[tone="info"] { color: #b7d7e4; background: #17303a; border-color: #2d5563; }
QLabel#calibNotice[tone="warn"] { color: #ffd89a; background: #3a2e1c; border-color: #6a5430; }
QLabel#calibNotice[tone="bad"] { color: #ffc4c8; background: #3a2228; border-color: #6a3842; }
QLabel#calibSummary {
    padding: 8px 10px; border-radius: 5px; font-size: 13px; font-weight: 600;
    color: #d5e2ee; background: #141c25; border: 1px solid #2a3a48;
}
QLabel#calibHint { font-size: 13px; font-weight: 600; color: #7d91a3; }
QLineEdit#calibTopic {
    font-family: "DejaVu Sans Mono"; font-size: 13px; color: #8190a0;
}
QPlainTextEdit#calibLog {
    font-family: "DejaVu Sans Mono"; font-size: 13px;
}
QLabel#mono { font-family: "DejaVu Sans Mono"; }
QLabel#chip { padding: 4px 8px; border-radius: 4px; background: #253444; color: #d7e5ef; font-size: 11px; font-weight: 700; }
QLabel#chip[tone="cyan"] { background: #143843; color: #6de8f6; }
QLabel#chip[tone="good"] { background: #16392f; color: #7de8b0; }
QLabel#chip[tone="warn"] { background: #48351c; color: #ffcd7b; }
QLabel#chip[tone="bad"] { background: #4a242c; color: #ff9a9f; }
QLabel#chip[tone="blue"] { background: #223b52; color: #a4d8ff; }
QPushButton, QToolButton {
    background: #2b4152; border: 1px solid #7a9bb0; border-radius: 5px;
    color: #f4f8fb; font-weight: 600; padding: 6px 10px; min-height: 24px;
}
QPushButton:hover, QToolButton:hover { background: #36566c; border-color: #9ec4d6; }
QPushButton:pressed, QToolButton:pressed { background: #1b4d59; border-color: #7ed4e2; }
QPushButton:disabled, QToolButton:disabled { background: #1b2630; border: 1px solid #4d6272; color: #8b9bab; }
QPushButton#primary { color: #d7fbff; background: #176274; border-color: #3eb0c4; font-weight: 700; }
QPushButton#primary:hover { background: #1d7388; border-color: #63d0e0; }
QPushButton#primary:disabled { color: #8aa0ab; background: #20343d; border-color: #3a5360; }
QPushButton#stop { color: #ffe8e9; background: #8d3340; border-color: #d15b68; font-weight: 700; }
QPushButton#stop:hover { background: #a13d4b; border-color: #e57a85; }
QPushButton#stop:disabled { background: #35262f; color: #a58994; border-color: #5a3d48; }
QPushButton#warn { color: #ffe7b8; background: #6a4e22; border-color: #c4964a; font-weight: 700; }
QPushButton#warn:hover { background: #7c5c2a; border-color: #ddb066; }
QPushButton#warn:disabled { background: #2e281c; color: #a89878; border-color: #4e4534; }
QComboBox, QLineEdit, QDoubleSpinBox {
    background: #0c1319; border: 1px solid #2f4252; border-radius: 5px;
    color: #e6edf3; padding: 5px 9px; min-height: 20px;
}
QComboBox:hover { background: #101920; border-color: #4a6a7c; }
QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus { border-color: #4f8ea3; }
QLineEdit:read-only { color: #8190a0; }
QComboBox:disabled, QLineEdit:disabled, QDoubleSpinBox:disabled {
    color: #8190a0; border-color: #253442; background: #19212a;
}
QPushButton#navItem { border: none; text-align: left; padding: 9px 10px; background: transparent; color: #acbece; }
QPushButton#navItem:hover { background: #213146; }
QPushButton#navItem:checked { background: #193744; color: #8cedf8; font-weight: 700; }
QScrollArea { border: none; background: transparent; }
QWidget#deviceList, QWidget#scrollViewport { background: #161e28; }
QPushButton#deviceCard { text-align: left; padding-left: 7px; }
QPushButton#deviceCard:hover { border-color: #54b7cf; }
QScrollBar:vertical { width: 9px; background: #131b23; margin: 0; }
QScrollBar:horizontal { height: 9px; background: #131b23; margin: 0; }
QScrollBar::handle { background: #35495a; border-radius: 3px; min-height: 18px; min-width: 18px; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
QScrollBar::add-page, QScrollBar::sub-page { background: transparent; }
QComboBox::drop-down { subcontrol-origin: border; subcontrol-position: center right; width: 23px; border: none; }
QComboBox::down-arrow { width: 8px; height: 8px; image: none; border: none; border-bottom: 1px solid #a1b5c5; border-right: 1px solid #a1b5c5; }
QAbstractItemView { background: #161e28; color: #e6edf3; selection-background-color: #25485b; }
QTableWidget { background: #121b24; alternate-background-color: #16212b; gridline-color: #253645; border: 1px solid #2b3947; }
QHeaderView::section { color: #a9bdcf; background: #1d2b37; border: 0; padding: 5px; font-size: 11px; font-weight: 700; }
QTabWidget::pane { border: 1px solid #30404e; border-radius: 4px; }
QTabBar::tab { background: #192430; color: #aab9c7; padding: 8px 13px; border-bottom: 2px solid #24313d; }
QTabBar::tab:selected { color: #83e9f4; border-color: #52d5e6; background: #203341; }
QSplitter::handle { background: #0d1117; }
QProgressBar { background: #263644; border: 0; border-radius: 3px; text-align: center; min-height: 13px; color: #e6edf3; }
QProgressBar::chunk { background: #2387a0; border-radius: 3px; }
QMenu { background: #1c2632; border: 1px solid #35495a; padding: 4px; }
QMenu::item { padding: 5px 15px; }
QMenu::item:selected { background: #2a4f64; }
QToolTip { color: #f4f8fb; background: #263644; border: 1px solid #6aa0b8; padding: 6px; }
QDialog, QMessageBox, QFileDialog {
    background: #121a22; color: #f4f8fb;
}
QDialog#cardDialog, QDialog#speedConfirmDialog { background: transparent; }
QFrame#dialogCard, QFrame#speedConfirm {
    background: #161e28; border: 1px solid #2b3947; border-radius: 8px;
}
QDialog QLabel, QMessageBox QLabel, QFileDialog QLabel {
    color: #f4f8fb; background: transparent; font-size: 14px;
}
QDialog#cardDialog QLabel#section, QDialog#speedConfirmDialog QLabel#section {
    font-size: 14px; font-weight: 700; color: #eef4f8;
}
QDialog#cardDialog QLabel#caption, QDialog#speedConfirmDialog QLabel#caption {
    font-size: 11px; font-weight: 600; color: #7d91a3;
}
QDialog#cardDialog QLabel#muted, QDialog#speedConfirmDialog QLabel#muted {
    font-size: 13px; font-weight: 600; color: #9aabbb;
}
QDialog#cardDialog QLabel#chip, QDialog#speedConfirmDialog QLabel#chip {
    padding: 3px 8px; border-radius: 4px; font-size: 11px; font-weight: 700;
}
QDialog#speedConfirmDialog QLabel#speedConfirmValue {
    font: 28px "DejaVu Sans Mono"; color: #61dfef;
}
QDialog#speedConfirmDialog QLabel#speedConfirmCurrent {
    font: 22px "DejaVu Sans Mono"; color: #9aabbb;
}
QDialog#speedConfirmDialog QLabel#speedConfirmArrow {
    font-size: 18px; font-weight: 700; color: #7d91a3; padding: 0 4px;
}
QDialog#cardDialog QFileDialog, QDialog#cardDialog QFileDialog QWidget {
    background: #161e28; color: #f4f8fb;
}
QDialog#cardDialog QTreeView, QDialog#cardDialog QListView, QDialog#cardDialog QHeaderView::section {
    background: #121a22; color: #e6edf3; border: 1px solid #2b3947;
}
QDialog#cardDialog QTreeView::item:selected, QDialog#cardDialog QListView::item:selected {
    background: #1d6f84; color: #ffffff;
}
QDialogButtonBox QPushButton, QMessageBox QPushButton, QFileDialog QPushButton {
    min-width: 92px; min-height: 32px; color: #f4f8fb; background: #243646;
    border: 1px solid #6d90a8; padding: 6px 14px; font-weight: 700;
}
QDialogButtonBox QPushButton:hover, QMessageBox QPushButton:hover, QFileDialog QPushButton:hover {
    background: #2f5166; border-color: #8fd0e2;
}
QSpinBox {
    background: #0c1319; color: #e6edf3; border: 1px solid #2f4252; border-radius: 5px;
    padding: 5px 9px; min-height: 28px;
}
QSpinBox:focus { border-color: #4f8ea3; }
QSpinBox:disabled { color: #8190a0; border-color: #253442; background: #19212a; }
QCheckBox { color: #f4f8fb; spacing: 8px; }
QCheckBox::indicator {
    width: 16px; height: 16px; border: 1px solid #9ec0d4; border-radius: 3px; background: #0e151c;
}
QCheckBox::indicator:checked { background: #1d7a8c; border-color: #9aeff8; }
QCheckBox#calibCheck { color: #e6edf3; font-size: 13px; spacing: 8px; padding: 2px 0; }
QCheckBox#calibCheck::indicator {
    width: 15px; height: 15px; border: 1px solid #7a9bb0; border-radius: 3px; background: #0c1319;
}
QCheckBox#calibCheck::indicator:hover { border-color: #9ec4d6; }
QCheckBox#calibCheck::indicator:checked { background: #176274; border-color: #3eb0c4; }
QCheckBox#calibCheck:disabled { color: #8190a0; }
QCheckBox#calibCheck::indicator:disabled { border-color: #4d6272; background: #19212a; }
QTextEdit, QPlainTextEdit {
    background: #0e151c; color: #f4f8fb; border: 1px solid #4d6b80;
    selection-background-color: #1d6f84; selection-color: #ffffff;
}
QComboBox QAbstractItemView {
    background: #121a22; color: #f4f8fb; border: 1px solid #6aa0b8; outline: 0; padding: 4px;
    selection-background-color: #1d6f84; selection-color: #ffffff;
}
QComboBox QAbstractItemView::item { min-height: 28px; padding: 4px 8px; color: #f4f8fb; background: #121a22; }
QComboBox QAbstractItemView::item:hover { background: #24485a; }
QComboBox QAbstractItemView::item:selected { background: #1d6f84; color: #ffffff; }
QPushButton#robotStateCopy {
    padding: 2px 8px; min-height: 18px; font-size: 11px; font-weight: 600;
    background: #223140; border-color: #5d7d90;
}
QPushButton#robotStateCopy:enabled { color: #91e8f4; border-color: #3d7d8c; }
QLineEdit#robotStateReadback {
    font-family: "DejaVu Sans Mono"; font-size: 11px; padding: 4px 6px;
    background: #0c1319; selection-background-color: #1d6f84;
}
QWidget#robotState QLabel#caption, QWidget#robotState QLabel#robotNativeMode,
QWidget#robotState QLabel#robotWrenchValue, QWidget#robotState QLabel#chip {
    font-size: 13px;
}
QWidget#robotState QLabel#robotNativeMode, QWidget#robotState QLabel#robotWrenchValue,
QWidget#robotState QLineEdit#robotStateReadback {
    font-family: "DejaVu Sans Mono"; font-size: 13px;
}
QWidget#robotState QLineEdit#robotStateReadback { padding: 5px 7px; }
QWidget#robotState QPushButton#robotStateCopy {
    padding: 4px 8px; min-height: 22px; font-size: 13px; font-weight: 600;
}
QWidget#robotState QPushButton#robotStateCopy[copied="true"] {
    color: #7de8b0; background: #16392f; border-color: #3d8c6a;
}
QWidget#robotState QLabel#section { font-size: 14px; font-weight: 700; }
QWidget#toolInfo QLabel#caption { font-size: 12px; }
QWidget#toolInfo QLabel#muted { font-size: 13px; }
QWidget#cameraInfo { background: #161e28; }
QWidget#cameraInfo QLabel#caption { font-size: 12px; }
QWidget#cameraInfo QLabel#muted { font-size: 13px; }
QLabel#cameraInfoModel { font-size: 20px; font-weight: 700; color: #eef4f8; }
QLabel#cameraInfoValue {
    font-family: "DejaVu Sans Mono"; font-size: 13px; color: #d7e5ef;
    min-width: 120px;
}
QLabel#cameraInfoTopic {
    font-family: "DejaVu Sans Mono"; font-size: 12px; color: #c5d4e0;
    background: #0c1319; border: 1px solid #2f4252; border-radius: 5px; padding: 7px 8px;
}
QWidget#cameraInfo QPushButton#robotStateCopy[copied="true"] {
    color: #7de8b0; background: #16392f; border-color: #3d8c6a;
}
QFrame#overlayToggles {
    background: #101820; border: 1px solid #2b3947; border-radius: 8px;
}
QFrame#overlayDivider { background: #2b3947; border: none; }
QFrame#overlayToggles QPushButton {
    background: transparent; border: none; border-radius: 6px;
    color: #8b9bb4; font-size: 12px; font-weight: 700;
    padding: 0 12px; min-height: 30px; min-width: 0;
}
QFrame#overlayToggles QPushButton:!checked:hover { background: #172330; color: #d5e2ee; }
QFrame#overlayToggles QPushButton:disabled {
    color: #5d6b78; background: transparent;
}
QFrame#overlayToggles QPushButton#centerToggle:checked {
    color: #eef7fb; background: #0d4d63;
}
QFrame#overlayToggles QPushButton#probeToggle:checked {
    color: #f8eeee; background: #5a1d24;
}
QLabel#toolInfoModel { font-size: 22px; font-weight: 700; color: #eef4f8; }
QLabel#toolInfoValue { font-family: "DejaVu Sans Mono"; font-size: 14px; color: #d7e5ef; }
QLabel#toolInfoPort {
    font-family: "DejaVu Sans Mono"; font-size: 12px; color: #c5d4e0;
    background: #0c1319; border: 1px solid #2f4252; border-radius: 5px; padding: 7px 8px;
}
QWidget#toolInfo QPushButton#robotStateCopy[copied="true"] {
    color: #7de8b0; background: #16392f; border-color: #3d8c6a;
}
"""
