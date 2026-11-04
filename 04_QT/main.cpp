#include <QApplication>

#include "mainwindow.h"

/** 全局样式：浅色主基调 + 蓝色强调，分组卡片圆角化 */
static const char *kAppStyle = R"(
QMainWindow, QWidget {
    font-family: "Microsoft YaHei", "Segoe UI", sans-serif;
    font-size: 13px;
    color: #2c3e50;
}
QMainWindow {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #eef3f8, stop:1 #dde6ef);
}

/* 分组卡片 */
QGroupBox {
    background-color: #ffffff;
    border: 1px solid #c9d6e3;
    border-radius: 8px;
    margin-top: 12px;
    padding: 10px 8px 8px 8px;
    font-weight: bold;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 12px;
    padding: 0 6px;
    color: #1565c0;
    background-color: #ffffff;
}

/* 按钮 */
QPushButton {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #4d9fe8, stop:1 #2f7fd4);
    color: white;
    border: none;
    border-radius: 6px;
    padding: 6px 14px;
    font-weight: bold;
}
QPushButton:hover {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
                stop:0 #5fadf2, stop:1 #3d8de0);
}
QPushButton:pressed {
    background: #2668b0;
}
QPushButton:disabled {
    background: #b8c4d0;
    color: #f0f0f0;
}

/* 下拉框 / 数字框 */
QComboBox, QSpinBox {
    background-color: #ffffff;
    border: 1px solid #b9c8d8;
    border-radius: 5px;
    padding: 4px 8px;
    selection-background-color: #2f7fd4;
}
QComboBox:hover, QSpinBox:hover {
    border-color: #2f7fd4;
}
QComboBox::drop-down {
    border: none;
    width: 20px;
}
QSpinBox:disabled {
    background-color: #eef1f4;
    color: #9aa5b0;
}

/* 输入控件通用 */
QLabel {
    background: transparent;
}

/* 日志区：深色终端风格 */
QPlainTextEdit {
    background-color: #1e2732;
    color: #d7e3ee;
    border: 1px solid #37475a;
    border-radius: 6px;
    padding: 4px;
    font-family: Consolas, "Courier New", monospace;
    font-size: 12px;
    selection-background-color: #2f7fd4;
}

/* 进度条（电量） */
QProgressBar {
    background-color: #e8edf2;
    border: 1px solid #c9d6e3;
    border-radius: 6px;
    text-align: center;
    font-weight: bold;
    height: 18px;
}
QProgressBar::chunk {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                stop:0 #43a047, stop:1 #8bc34a);
    border-radius: 5px;
}

/* 状态栏 */
QStatusBar {
    background-color: #2c3e50;
    color: #ecf0f1;
}

/* 页签 */
QTabWidget::pane {
    border: 1px solid #c9d6e3;
    border-radius: 6px;
    background-color: #f7fafc;
}
QTabBar::tab {
    background-color: #e3ebf3;
    border: 1px solid #c9d6e3;
    border-bottom: none;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    padding: 8px 22px;
    margin-right: 2px;
    font-weight: bold;
    color: #546e7a;
}
QTabBar::tab:selected {
    background-color: #ffffff;
    color: #1565c0;
}
QTabBar::tab:hover:!selected {
    background-color: #eef4fa;
}

/* 顶部工具栏 */
QToolBar {
    background-color: #ffffff;
    border: none;
    border-bottom: 1px solid #c9d6e3;
    padding: 6px 8px;
    spacing: 6px;
}

/* 分割条 */
QSplitter::handle {
    background-color: #c9d6e3;
    width: 3px;
}
QSplitter::handle:hover {
    background-color: #2f7fd4;
}

/* 滚动条 */
QScrollBar:vertical {
    background: #eef3f8;
    width: 10px;
    border-radius: 5px;
}
QScrollBar::handle:vertical {
    background: #a8b8c8;
    border-radius: 5px;
    min-height: 24px;
}
QScrollBar::handle:vertical:hover {
    background: #2f7fd4;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0;
}
QScrollBar:horizontal {
    background: #eef3f8;
    height: 10px;
    border-radius: 5px;
}
QScrollBar::handle:horizontal {
    background: #a8b8c8;
    border-radius: 5px;
    min-width: 24px;
}
QScrollBar::handle:horizontal:hover {
    background: #2f7fd4;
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
    app.setStyleSheet(kAppStyle);

    MainWindow window;
    window.show();

    return app.exec();
}