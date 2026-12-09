#include <QApplication>
#include <QPalette>
#include <QColor>
#include <QIcon>

#include "mainwindow.h"

/** 全局样式：深色科技风（暗蓝底 + 青蓝强调），面板圆角描边 */
static const char *kAppStyle = R"(
QMainWindow, QWidget {
    font-family: "Microsoft YaHei", "Segoe UI", sans-serif;
    font-size: 13px;
    color: #e2e8f0;
}
QMainWindow {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #0a1122, stop:1 #0d1730);
}

/* 面板容器（井筒区/节点信息/通信频点） */
QWidget#panel {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 rgba(30,58,110,60), stop:1 rgba(11,21,38,120));
    border: 1px solid rgba(125,211,252,40);
    border-radius: 12px;
}
QLabel#panelHeader {
    color: #7dd3fc;
    font-size: 14px;
    font-weight: bold;
    background: transparent;
    padding: 2px 4px;
}
QLabel#toolTitle {
    color: #e0f2fe;
    font-size: 15px;
    font-weight: bold;
}
/* 数据卡片大数字 */
QLabel#numTemp { color: #fb923c; font-size: 34px; font-weight: bold; }
QLabel#numPress { color: #38bdf8; font-size: 34px; font-weight: bold; }
QLabel#numBatt { color: #4ade80; font-size: 34px; font-weight: bold; }
QLabel#verLabel { color: #c4b5fd; font-size: 14px; font-weight: bold; }
QLabel#freqLabel { color: #22d3ee; font-size: 14px; font-weight: bold; }

/* 分组卡片 */
QGroupBox {
    background-color: #0f1b31;
    border: 1px solid #1c3357;
    border-radius: 12px;
    margin-top: 12px;
    padding: 12px;
    font-weight: bold;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 12px;
    padding: 0 6px;
    color: #94a3b8;
    font-size: 11px;
    background-color: #0f1b31;
}
/* 数据卡片：玻璃质感 */
QGroupBox#card {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 rgba(30,58,110,60), stop:1 rgba(11,21,38,120));
    border: 1px solid rgba(125,211,252,40);
    border-radius: 12px;
}

/* 按钮 */
QPushButton {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #2563eb, stop:1 #1d4ed8);
    color: white;
    border: none;
    border-radius: 6px;
    padding: 6px 14px;
    font-weight: bold;
}
QPushButton:hover {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #3b82f6, stop:1 #2563eb);
}
QPushButton:pressed {
    background: #1e40af;
}
QPushButton:disabled {
    background: #334155;
    color: #64748b;
}

/* 下拉框 / 数字框 */
QComboBox, QSpinBox {
    background-color: #16233a;
    border: 1px solid #2b4570;
    border-radius: 5px;
    padding: 4px 8px;
    color: #e2e8f0;
    selection-background-color: #1d4ed8;
}
QComboBox:hover, QSpinBox:hover {
    border-color: #3b82f6;
}
QComboBox::drop-down {
    border: none;
    width: 20px;
}
QComboBox QAbstractItemView {
    background-color: #16233a;
    color: #e2e8f0;
    border: 1px solid #2b4570;
    selection-background-color: #1d4ed8;
}
QSpinBox:disabled {
    background-color: #101a2c;
    color: #64748b;
}

/* 输入控件通用 */
QLabel {
    background: transparent;
    color: #cbd5e1;
}

/* 节点信息表 */
QTableWidget {
    background-color: #0d1830;
    alternate-background-color: #182a47;
    color: #e2e8f0;
    gridline-color: transparent;
    border: none;
    border-radius: 6px;
    selection-background-color: rgba(56,189,248,70);
}
QHeaderView::section {
    background-color: #10203c;
    color: #7dd3fc;
    border: none;
    border-bottom: 1px solid #2b4570;
    padding: 6px;
    font-size: 11px;
    font-weight: bold;
}

/* 日志区：终端风格 */
QPlainTextEdit {
    background-color: #0a0f1c;
    color: #8fd3ff;
    border: 1px solid #1d3a6e;
    border-radius: 6px;
    padding: 4px;
    font-family: Consolas, "Courier New", monospace;
    font-size: 12px;
    selection-background-color: #1d4ed8;
}

/* 进度条（电量） */
QProgressBar {
    background-color: #16233a;
    border: 1px solid #2b4570;
    border-radius: 5px;
    text-align: center;
    font-weight: bold;
    height: 10px;
}
QProgressBar::chunk {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                stop:0 #22c55e, stop:1 #86efac);
    border-radius: 4px;
}

/* 状态栏 */
QStatusBar {
    background-color: #0a1122;
    color: #94a3b8;
}

/* 页签 */
QTabWidget::pane {
    border: 1px solid #1d3a6e;
    border-radius: 6px;
    background-color: #0c1526;
}
QTabBar::tab {
    background-color: #101d33;
    border: 1px solid #1d3a6e;
    border-bottom: none;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    padding: 8px 22px;
    margin-right: 2px;
    font-weight: bold;
    color: #94a3b8;
}
QTabBar::tab:selected {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #1d4ed8, stop:1 #123a8f);
    color: #ffffff;
}
QTabBar::tab:hover:!selected {
    background-color: #16233a;
    color: #cbd5e1;
}

/* 顶部工具栏 */
QToolBar {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #0d1b33, stop:1 #0a1424);
    border: none;
    border-bottom: 1px solid #1d3a6e;
    padding: 6px 8px;
    spacing: 6px;
}

/* 分割条 */
QSplitter::handle {
    background-color: #1d3a6e;
    width: 3px;
}
QSplitter::handle:hover {
    background-color: #3b82f6;
}

/* 复选框 */
QCheckBox {
    color: #cbd5e1;
}
QCheckBox::indicator {
    width: 14px;
    height: 14px;
    border: 1px solid #2b4570;
    border-radius: 3px;
    background-color: #16233a;
}
QCheckBox::indicator:checked {
    background-color: #1d4ed8;
    border-color: #3b82f6;
}

/* 提示气泡 */
QToolTip {
    background-color: #10203c;
    color: #e2e8f0;
    border: 1px solid #1d3a6e;
}

/* 滚动条 */
QScrollBar:vertical {
    background: #0c1526;
    width: 10px;
    border-radius: 5px;
}
QScrollBar::handle:vertical {
    background: #2b4570;
    border-radius: 5px;
    min-height: 24px;
}
QScrollBar::handle:vertical:hover {
    background: #3b82f6;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0;
}
QScrollBar:horizontal {
    background: #0c1526;
    height: 10px;
    border-radius: 5px;
}
QScrollBar::handle:horizontal {
    background: #2b4570;
    border-radius: 5px;
    min-width: 24px;
}
QScrollBar::handle:horizontal:hover {
    background: #3b82f6;
}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {
    width: 0;
}
)";

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    QApplication::setApplicationName("BFSK_SerialTool");
    QApplication::setOrganizationName("BFSK");
    QApplication::setStyle("Fusion");
    app.setWindowIcon(QIcon(":/icons/app.ico"));   // 标题栏/任务栏图标

    // 暗色调色板，保证未写 QSS 的控件也落在深色基调上
    QPalette pal;
    pal.setColor(QPalette::Window, QColor(0x0c, 0x15, 0x26));
    pal.setColor(QPalette::WindowText, QColor(0xe2, 0xe8, 0xf0));
    pal.setColor(QPalette::Base, QColor(0x0d, 0x18, 0x30));
    pal.setColor(QPalette::AlternateBase, QColor(0x12, 0x20, 0x3a));
    pal.setColor(QPalette::Text, QColor(0xe2, 0xe8, 0xf0));
    pal.setColor(QPalette::Button, QColor(0x16, 0x23, 0x3a));
    pal.setColor(QPalette::ButtonText, QColor(0xe2, 0xe8, 0xf0));
    pal.setColor(QPalette::Highlight, QColor(0x1d, 0x4e, 0xd8));
    pal.setColor(QPalette::HighlightedText, QColor(0xff, 0xff, 0xff));
    pal.setColor(QPalette::PlaceholderText, QColor(0x64, 0x74, 0x8b));
    pal.setColor(QPalette::ToolTipBase, QColor(0x10, 0x20, 0x3c));
    pal.setColor(QPalette::ToolTipText, QColor(0xe2, 0xe8, 0xf0));
    app.setPalette(pal);
    app.setStyleSheet(kAppStyle);

    MainWindow window;
    window.show();

    return app.exec();
}