#include "mainwindow.h"

#include "serialmanager.h"
#include "wellboreview.h"

#include <QComboBox>
#include <QPushButton>
#include <QSpinBox>
#include <QLabel>
#include <QProgressBar>
#include <QPlainTextEdit>
#include <QSettings>
#include <QGroupBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QStatusBar>
#include <QCloseEvent>
#include <QPainter>
#include <QSplitter>
#include <QTimer>
#include <QDateTime>
#include <QScrollArea>
#include <QFrame>
#include <QLayoutItem>
#include <QTabWidget>
#include <QToolBar>

#include <QtCharts/QChart>
#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#include <QtCharts/QScatterSeries>
#include <QtCharts/QValueAxis>
#include <QtCharts/QDateTimeAxis>
#include <QFileDialog>
#include <QDir>
#include <QCheckBox>
#include <QDoubleSpinBox>

namespace {

/**
 * @brief 带采样点数值标注的曲线视图
 * @details 在前景层把每个采样点的 Y 值绘制在点旁，界面显示与导出图片均可见
 */
class ValueLabelChartView : public QChartView
{
public:
    explicit ValueLabelChartView(QWidget *parent = nullptr)
        : QChartView(parent) {}

    void setValueLabels(QXYSeries *series, const QColor &color, int decimals)
    {
        m_series = series;
        m_color = color;
        m_decimals = decimals;
    }

protected:
    void drawForeground(QPainter *p, const QRectF &rect) override
    {
        QChartView::drawForeground(p, rect);
        if (m_series == nullptr || chart() == nullptr) {
            return;
        }
        QFont f = p->font();
        f.setPointSize(8);
        f.setBold(true);
        p->setFont(f);
        p->setPen(m_color);
        for (const QPointF &pt : m_series->points()) {
            const QPointF pos = chart()->mapToPosition(pt, m_series);
            if (!rect.contains(pos)) {
                continue;
            }
            p->drawText(pos + QPointF(5, -5),
                        QString::number(pt.y(), 'f', m_decimals));
        }
    }

private:
    QXYSeries *m_series = nullptr;
    QColor m_color;
    int m_decimals = 2;
};

} // namespace

namespace {
constexpr int kStaleSeconds = 60;   // 节点数据超时（秒）退回未知状态

/** 节点索引 → 协议地址：0=井上(0)、末端=井下(14)、其余=中继(索引) */
int protoAddrOf(int index, int nodeCount)
{
    if (index <= 0) {
        return 0;
    }
    if (index >= nodeCount - 1) {
        return 14;
    }
    return index;
}
}

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , m_serial(new SerialManager(this))
    , m_settings(new QSettings("BFSK", "SerialTool", this))
{
    setWindowTitle(QStringLiteral("油井双向通信系统远程终端"));
    resize(1200, 800);

    buildUi();
    buildChart();
    refreshPorts();
    applySettings();

    connect(m_serial, &SerialManager::lineReceived,
            this, &MainWindow::onLineReceived);
    connect(m_serial, &SerialManager::errorOccurred, this, [this](const QString &msg) {
        statusBar()->showMessage(msg, 5000);
    });

    // 节点数据超时检查
    m_staleTimer = new QTimer(this);
    m_staleTimer->setInterval(5000);
    connect(m_staleTimer, &QTimer::timeout, this, &MainWindow::onStaleCheck);
    m_staleTimer->start();
}

MainWindow::~MainWindow() = default;

void MainWindow::buildUi()
{
    // 顶部工具栏：串口设置常驻，任何页签都可开关串口
    auto *toolbar = addToolBar(QStringLiteral("串口"));
    toolbar->setMovable(false);
    toolbar->setFloatable(false);
    toolbar->setIconSize(QSize(16, 16));

    m_portCombo = new QComboBox(toolbar);
    m_refreshBtn = new QPushButton(QStringLiteral("刷新"), toolbar);
    m_baudCombo = new QComboBox(toolbar);
    m_baudCombo->addItems({"9600", "19200", "38400", "57600", "115200"});
    m_baudCombo->setCurrentText("115200");
    m_openBtn = new QPushButton(QStringLiteral("打开串口"), toolbar);

    auto *portLabel = new QLabel(QStringLiteral("  端口:"), toolbar);
    toolbar->addWidget(portLabel);
    toolbar->addWidget(m_portCombo);
    toolbar->addWidget(m_refreshBtn);
    auto *baudLabel = new QLabel(QStringLiteral("  波特率:"), toolbar);
    toolbar->addWidget(baudLabel);
    toolbar->addWidget(m_baudCombo);
    toolbar->addWidget(m_openBtn);

    m_portCombo->setMinimumWidth(140);

    // 多页签主体
    m_tabs = new QTabWidget(this);
    m_tabs->addTab(buildMonitorPage(), QStringLiteral("实时监控"));
    m_tabs->addTab(buildChartPage(), QStringLiteral("数据曲线"));
    m_tabs->addTab(buildCommandPage(), QStringLiteral("命令与日志"));
    m_tabs->addTab(buildSettingsPage(), QStringLiteral("节点设置"));
    setCentralWidget(m_tabs);

    // 信号连接
    connect(m_refreshBtn, &QPushButton::clicked, this, &MainWindow::onRefreshPorts);
    connect(m_openBtn, &QPushButton::clicked, this, &MainWindow::onToggleOpen);
    connect(m_btnVersion, &QPushButton::clicked, this, &MainWindow::onSendVersion);
    connect(m_btnTempPress, &QPushButton::clicked, this, &MainWindow::onSendTempPress);
    connect(m_btnBattery, &QPushButton::clicked, this, &MainWindow::onSendBattery);
    connect(m_btnFreq, &QPushButton::clicked, this, &MainWindow::onSendFreq);
    connect(m_btnScan, &QPushButton::clicked, this, &MainWindow::onSendScan);
    connect(m_btnHelp, &QPushButton::clicked, this, &MainWindow::onSendHelp);
    connect(m_btnSetId, &QPushButton::clicked, this, &MainWindow::onSendSetId);

    statusBar()->showMessage(QStringLiteral("就绪"));
}

QWidget *MainWindow::buildMonitorPage()
{
    // 左：井筒示意图；右：实时数据卡片
    auto *page = new QWidget(this);
    auto *splitter = new QSplitter(Qt::Horizontal, page);
    auto *root = new QVBoxLayout(page);
    root->setContentsMargins(4, 4, 4, 4);

    m_wellView = new WellboreView(splitter);
    splitter->addWidget(m_wellView);

    // 右侧数据卡片（纵向排列，宽松展示）
    auto *cardsPanel = new QWidget(splitter);
    auto *cardsLayout = new QVBoxLayout(cardsPanel);
    cardsLayout->setContentsMargins(4, 4, 4, 4);

    // 展示节点选择 + 卡片单位（点击示意图节点或下拉框均可切换）
    auto *selLayout = new QHBoxLayout();
    selLayout->addWidget(new QLabel(QStringLiteral("展示节点:"), cardsPanel));
    m_monitorNodeCombo = new QComboBox(cardsPanel);
    selLayout->addWidget(m_monitorNodeCombo, 1);
    selLayout->addWidget(new QLabel(QStringLiteral("单位:"), cardsPanel));
    m_tempUnitMonitorCombo = new QComboBox(cardsPanel);
    m_tempUnitMonitorCombo->addItems({"C", "F", "K"});
    m_pressUnitMonitorCombo = new QComboBox(cardsPanel);
    m_pressUnitMonitorCombo->addItems({"MPa", "kPa", "bar", "psi"});
    m_freqUnitMonitorCombo = new QComboBox(cardsPanel);
    m_freqUnitMonitorCombo->addItems({"Hz", "kHz"});
    selLayout->addWidget(m_tempUnitMonitorCombo);
    selLayout->addWidget(m_pressUnitMonitorCombo);
    selLayout->addWidget(m_freqUnitMonitorCombo);
    cardsLayout->addLayout(selLayout);

    // 版本（紫色主题）
    auto *verPanel = new QGroupBox(QStringLiteral("版本"), cardsPanel);
    verPanel->setStyleSheet(
        "QGroupBox { border: 1px solid #b39ddb; }"
        "QGroupBox::title { color: #5e35b1; }");
    auto *verLayout = new QFormLayout(verPanel);
    m_swLabel = new QLabel("--", verPanel);
    m_hwLabel = new QLabel("--", verPanel);
    m_swLabel->setStyleSheet("font-size: 18px; font-weight: bold; color: #5e35b1;");
    m_hwLabel->setStyleSheet("font-size: 18px; font-weight: bold; color: #5e35b1;");
    verLayout->addRow(QStringLiteral("软件:"), m_swLabel);
    verLayout->addRow(QStringLiteral("硬件:"), m_hwLabel);
    cardsLayout->addWidget(verPanel);

    // 温度（橙色主题）
    auto *tempPanel = new QGroupBox(QStringLiteral("温度"), cardsPanel);
    tempPanel->setStyleSheet(
        "QGroupBox { border: 1px solid #ffcc80; }"
        "QGroupBox::title { color: #e65100; }");
    auto *tempLayout = new QVBoxLayout(tempPanel);
    m_tempLabel = new QLabel("--.- C", tempPanel);
    m_tempLabel->setAlignment(Qt::AlignCenter);
    m_tempLabel->setStyleSheet("font-size: 34px; font-weight: bold; color: #e65100;");
    tempLayout->addWidget(m_tempLabel);
    cardsLayout->addWidget(tempPanel);

    // 压力（蓝色主题）
    auto *pressPanel = new QGroupBox(QStringLiteral("压力"), cardsPanel);
    pressPanel->setStyleSheet(
        "QGroupBox { border: 1px solid #90caf9; }"
        "QGroupBox::title { color: #1565c0; }");
    auto *pressLayout = new QVBoxLayout(pressPanel);
    m_pressLabel = new QLabel("--.- MPa", pressPanel);
    m_pressLabel->setAlignment(Qt::AlignCenter);
    m_pressLabel->setStyleSheet("font-size: 34px; font-weight: bold; color: #1565c0;");
    pressLayout->addWidget(m_pressLabel);
    cardsLayout->addWidget(pressPanel);

    // 电量（绿色主题）
    auto *battPanel = new QGroupBox(QStringLiteral("电量"), cardsPanel);
    battPanel->setStyleSheet(
        "QGroupBox { border: 1px solid #a5d6a7; }"
        "QGroupBox::title { color: #2e7d32; }");
    auto *battLayout = new QVBoxLayout(battPanel);
    m_batteryBar = new QProgressBar(battPanel);
    m_batteryBar->setRange(0, 100);
    m_batteryBar->setValue(0);
    m_batteryLabel = new QLabel("-- %", battPanel);
    m_batteryLabel->setAlignment(Qt::AlignCenter);
    m_batteryLabel->setStyleSheet("font-size: 18px; font-weight: bold; color: #2e7d32;");
    battLayout->addWidget(m_batteryBar);
    battLayout->addWidget(m_batteryLabel);
    cardsLayout->addWidget(battPanel);

    // 通信频点（青色主题）：上/下行频对 f0/f1
    auto *freqPanel = new QGroupBox(QStringLiteral("通信频点"), cardsPanel);
    freqPanel->setStyleSheet(
        "QGroupBox { border: 1px solid #80deea; }"
        "QGroupBox::title { color: #00838f; }");
    auto *freqLayout = new QFormLayout(freqPanel);
    m_upFreqLabel = new QLabel("--", freqPanel);
    m_dnFreqLabel = new QLabel("--", freqPanel);
    m_upFreqLabel->setStyleSheet("font-size: 16px; font-weight: bold; color: #00838f;");
    m_dnFreqLabel->setStyleSheet("font-size: 16px; font-weight: bold; color: #00838f;");
    freqLayout->addRow(QStringLiteral("上行:"), m_upFreqLabel);
    freqLayout->addRow(QStringLiteral("下行:"), m_dnFreqLabel);
    cardsLayout->addWidget(freqPanel);

    cardsLayout->addStretch(1);
    splitter->addWidget(cardsPanel);
    splitter->setStretchFactor(0, 3);
    splitter->setStretchFactor(1, 2);

    // 展示节点切换：下拉框 / 点击示意图节点 双向同步
    connect(m_monitorNodeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onNodeSelected);
    connect(m_tempUnitMonitorCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCards(); });
    connect(m_pressUnitMonitorCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCards(); });
    connect(m_freqUnitMonitorCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCards(); });
    connect(m_wellView, &WellboreView::nodeClicked, this, [this](int index) {
        if (m_monitorNodeCombo->currentIndex() == index) {
            onNodeSelected(index);
        } else {
            m_monitorNodeCombo->setCurrentIndex(index);
        }
    });

    root->addWidget(splitter);
    return page;
}

QWidget *MainWindow::buildChartPage()
{
    auto *page = new QWidget(this);
    auto *root = new QVBoxLayout(page);
    root->setContentsMargins(4, 4, 4, 4);

    // ---- 曲线设置栏 ----
    auto *cfgGroup = new QGroupBox(QStringLiteral("曲线设置"), page);
    auto *cfgLayout = new QHBoxLayout(cfgGroup);

    m_dateLabel = new QLabel(QStringLiteral("日期: --"), cfgGroup);
    m_dateLabel->setStyleSheet("font-weight: bold; color: #1565c0;");

    cfgLayout->addWidget(m_dateLabel);
    cfgLayout->addWidget(new QLabel(QStringLiteral("  展示节点:"), cfgGroup));
    m_chartNodeCombo = new QComboBox(cfgGroup);
    cfgLayout->addWidget(m_chartNodeCombo);
    cfgLayout->addWidget(new QLabel(QStringLiteral("  时间窗口:"), cfgGroup));
    m_xWindowCombo = new QComboBox(cfgGroup);
    m_xWindowCombo->addItems({QStringLiteral("1小时"), QStringLiteral("6小时"),
                              QStringLiteral("12小时"), QStringLiteral("24小时")});
    m_xWindowCombo->setCurrentIndex(3);
    cfgLayout->addWidget(m_xWindowCombo);

    cfgLayout->addWidget(new QLabel(QStringLiteral("  温度单位:"), cfgGroup));
    m_tempUnitCombo = new QComboBox(cfgGroup);
    m_tempUnitCombo->addItems({"C", "F", "K"});
    cfgLayout->addWidget(m_tempUnitCombo);

    cfgLayout->addWidget(new QLabel(QStringLiteral("  压力单位:"), cfgGroup));
    m_pressUnitCombo = new QComboBox(cfgGroup);
    m_pressUnitCombo->addItems({"MPa", "kPa", "bar", "psi"});
    cfgLayout->addWidget(m_pressUnitCombo);

    cfgLayout->addWidget(new QLabel(QStringLiteral("  温度Y轴:"), cfgGroup));
    m_tempAutoY = new QCheckBox(QStringLiteral("自动"), cfgGroup);
    m_tempAutoY->setChecked(true);
    m_tempYMin = new QDoubleSpinBox(cfgGroup);
    m_tempYMin->setRange(-1000, 1000);
    m_tempYMin->setValue(0);
    m_tempYMin->setEnabled(false);
    m_tempYMax = new QDoubleSpinBox(cfgGroup);
    m_tempYMax->setRange(-1000, 1000);
    m_tempYMax->setValue(100);
    m_tempYMax->setEnabled(false);
    cfgLayout->addWidget(m_tempAutoY);
    cfgLayout->addWidget(m_tempYMin);
    cfgLayout->addWidget(new QLabel("~", cfgGroup));
    cfgLayout->addWidget(m_tempYMax);

    cfgLayout->addWidget(new QLabel(QStringLiteral("  压力Y轴:"), cfgGroup));
    m_pressAutoY = new QCheckBox(QStringLiteral("自动"), cfgGroup);
    m_pressAutoY->setChecked(true);
    m_pressYMin = new QDoubleSpinBox(cfgGroup);
    m_pressYMin->setRange(-100000, 100000);
    m_pressYMin->setValue(0);
    m_pressYMin->setEnabled(false);
    m_pressYMax = new QDoubleSpinBox(cfgGroup);
    m_pressYMax->setRange(-100000, 100000);
    m_pressYMax->setValue(50);
    m_pressYMax->setEnabled(false);
    cfgLayout->addWidget(m_pressAutoY);
    cfgLayout->addWidget(m_pressYMin);
    cfgLayout->addWidget(new QLabel("~", cfgGroup));
    cfgLayout->addWidget(m_pressYMax);

    cfgLayout->addStretch(1);
    m_exportBtn = new QPushButton(QStringLiteral("导出当日曲线图片"), cfgGroup);
    cfgLayout->addWidget(m_exportBtn);
    root->addWidget(cfgGroup);

    // ---- 温度/压力分离双图（可拖拽分割，带采样点数值标注） ----
    auto *splitter = new QSplitter(Qt::Vertical, page);

    m_tempView = new ValueLabelChartView(splitter);
    m_tempView->setRenderHint(QPainter::Antialiasing);
    splitter->addWidget(m_tempView);

    m_pressView = new ValueLabelChartView(splitter);
    m_pressView->setRenderHint(QPainter::Antialiasing);
    splitter->addWidget(m_pressView);

    root->addWidget(splitter, 1);

    // 设置变更 → 重绘
    connect(m_xWindowCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCharts(); });
    connect(m_tempUnitCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCharts(); });
    connect(m_pressUnitCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCharts(); });
    connect(m_tempAutoY, &QCheckBox::toggled, this, [this](bool on) {
        m_tempYMin->setEnabled(!on);
        m_tempYMax->setEnabled(!on);
        refreshCharts();
    });
    connect(m_pressAutoY, &QCheckBox::toggled, this, [this](bool on) {
        m_pressYMin->setEnabled(!on);
        m_pressYMax->setEnabled(!on);
        refreshCharts();
    });
    connect(m_tempYMin, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [this](double) { refreshCharts(); });
    connect(m_tempYMax, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [this](double) { refreshCharts(); });
    connect(m_pressYMin, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [this](double) { refreshCharts(); });
    connect(m_pressYMax, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [this](double) { refreshCharts(); });
    connect(m_exportBtn, &QPushButton::clicked, this, &MainWindow::onExportChart);
    connect(m_chartNodeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onNodeSelected);

    return page;
}

QWidget *MainWindow::buildCommandPage()
{
    auto *page = new QWidget(this);
    auto *root = new QVBoxLayout(page);
    root->setContentsMargins(4, 4, 4, 4);

    // 命令控制
    auto *cmdGroup = new QGroupBox(QStringLiteral("命令控制"), page);
    auto *cmdLayout = new QHBoxLayout(cmdGroup);

    m_btnVersion = new QPushButton(QStringLiteral("查看版本 (v)"), cmdGroup);
    m_btnTempPress = new QPushButton(QStringLiteral("查询温压 (t)"), cmdGroup);
    m_btnBattery = new QPushButton(QStringLiteral("查询电量 (b)"), cmdGroup);
    m_btnFreq = new QPushButton(QStringLiteral("查询频点 (f)"), cmdGroup);
    m_btnScan = new QPushButton(QStringLiteral("命令扫频 (s)"), cmdGroup);
    m_btnHelp = new QPushButton(QStringLiteral("帮助 (h)"), cmdGroup);

    // 查询目标节点：按当前节点数动态生成（中继1~N-2 + 井下底节），见 rebuildNodeCombos
    m_targetCombo = new QComboBox(cmdGroup);

    m_addrSpin = new QSpinBox(cmdGroup);
    m_addrSpin->setRange(0, 14);
    m_addrSpin->setValue(0);
    m_btnSetId = new QPushButton(QStringLiteral("设置本机地址"), cmdGroup);

    cmdLayout->addWidget(m_btnVersion);
    cmdLayout->addWidget(m_btnTempPress);
    cmdLayout->addWidget(m_btnBattery);
    cmdLayout->addWidget(m_btnFreq);
    cmdLayout->addWidget(m_btnScan);
    cmdLayout->addWidget(m_btnHelp);
    cmdLayout->addWidget(new QLabel(QStringLiteral("查询目标:"), cmdGroup));
    cmdLayout->addWidget(m_targetCombo);
    cmdLayout->addStretch(1);
    cmdLayout->addWidget(new QLabel(QStringLiteral("地址(0~14):"), cmdGroup));
    cmdLayout->addWidget(m_addrSpin);
    cmdLayout->addWidget(m_btnSetId);
    root->addWidget(cmdGroup);

    // 原始日志（占满剩余空间）
    auto *logGroup = new QGroupBox(QStringLiteral("原始日志"), page);
    auto *logLayout = new QVBoxLayout(logGroup);
    m_log = new QPlainTextEdit(logGroup);
    m_log->setReadOnly(true);
    m_log->setMaximumBlockCount(1000);
    logLayout->addWidget(m_log);
    root->addWidget(logGroup, 1);

    return page;
}

QWidget *MainWindow::buildSettingsPage()
{
    auto *page = new QWidget(this);
    auto *layout = new QVBoxLayout(page);
    layout->setContentsMargins(4, 4, 4, 4);

    // 上下可拖拽分割：井筒参数 / 节点深度列表
    auto *splitter = new QSplitter(Qt::Vertical, page);

    // 井筒参数
    auto *cfgGroup = new QGroupBox(QStringLiteral("井筒参数"), splitter);
    auto *cfgLayout = new QFormLayout(cfgGroup);

    m_nodeCountSpin = new QSpinBox(cfgGroup);
    m_nodeCountSpin->setRange(2, 14);
    m_nodeCountSpin->setValue(2);

    m_depthSpin = new QSpinBox(cfgGroup);
    m_depthSpin->setRange(10, 10000);
    m_depthSpin->setSingleStep(100);
    m_depthSpin->setValue(1000);
    m_depthSpin->setSuffix(" m");

    cfgLayout->addRow(QStringLiteral("节点总数:"), m_nodeCountSpin);
    cfgLayout->addRow(QStringLiteral("井筒总长:"), m_depthSpin);
    splitter->addWidget(cfgGroup);

    // 各节点深度设置（区域可拖拽拉伸，节点多时内部滚动）
    auto *depthGroup = new QGroupBox(QStringLiteral("节点深度设置"), splitter);
    auto *depthOuter = new QVBoxLayout(depthGroup);
    auto *scroll = new QScrollArea(depthGroup);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *scrollContent = new QWidget(scroll);
    m_nodeDepthLayout = new QVBoxLayout(scrollContent);
    m_nodeDepthLayout->setContentsMargins(2, 2, 2, 2);
    m_nodeDepthLayout->addStretch(1);
    scroll->setWidget(scrollContent);
    depthOuter->addWidget(scroll);
    splitter->addWidget(depthGroup);

    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    layout->addWidget(splitter);

    connect(m_nodeCountSpin, QOverload<int>::of(&QSpinBox::valueChanged),
            this, &MainWindow::onNodeCountChanged);
    connect(m_depthSpin, QOverload<int>::of(&QSpinBox::valueChanged),
            this, &MainWindow::onDepthChanged);

    return page;
}

void MainWindow::buildChart()
{
    // 温度图
    m_tempChart = new QChart();
    m_tempChart->setBackgroundRoundness(6);
    m_tempSeries = new QLineSeries();
    m_tempSeries->setName(QStringLiteral("温度"));
    QPen tempPen(QColor(230, 81, 0));
    tempPen.setWidth(2);
    m_tempSeries->setPen(tempPen);
    m_tempChart->addSeries(m_tempSeries);

    // 采样点散点标记
    m_tempScatter = new QScatterSeries();
    m_tempScatter->setMarkerShape(QScatterSeries::MarkerShapeCircle);
    m_tempScatter->setMarkerSize(7);
    m_tempScatter->setBorderColor(QColor(230, 81, 0));
    m_tempScatter->setColor(QColor(255, 152, 0));
    m_tempChart->addSeries(m_tempScatter);

    m_axisXTemp = new QDateTimeAxis();
    m_axisXTemp->setFormat("HH:mm");
    m_axisXTemp->setTitleText(QStringLiteral("时间"));
    m_axisYTemp = new QValueAxis();
    m_axisYTemp->setTitleText(QStringLiteral("温度(C)"));
    m_axisYTemp->setTitleBrush(QBrush(QColor(230, 81, 0)));
    m_axisYTemp->setLabelsBrush(QBrush(QColor(230, 81, 0)));
    m_tempChart->addAxis(m_axisXTemp, Qt::AlignBottom);
    m_tempChart->addAxis(m_axisYTemp, Qt::AlignLeft);
    m_tempSeries->attachAxis(m_axisXTemp);
    m_tempSeries->attachAxis(m_axisYTemp);
    m_tempScatter->attachAxis(m_axisXTemp);
    m_tempScatter->attachAxis(m_axisYTemp);
    m_tempChart->legend()->setVisible(false);
    m_tempView->setChart(m_tempChart);
    static_cast<ValueLabelChartView *>(m_tempView)
        ->setValueLabels(m_tempSeries, QColor(200, 60, 0), 1);

    // 压力图
    m_pressChart = new QChart();
    m_pressChart->setBackgroundRoundness(6);
    m_pressSeries = new QLineSeries();
    m_pressSeries->setName(QStringLiteral("压力"));
    QPen pressPen(QColor(21, 101, 192));
    pressPen.setWidth(2);
    m_pressSeries->setPen(pressPen);
    m_pressChart->addSeries(m_pressSeries);

    // 采样点散点标记
    m_pressScatter = new QScatterSeries();
    m_pressScatter->setMarkerShape(QScatterSeries::MarkerShapeCircle);
    m_pressScatter->setMarkerSize(7);
    m_pressScatter->setBorderColor(QColor(21, 101, 192));
    m_pressScatter->setColor(QColor(66, 165, 245));
    m_pressChart->addSeries(m_pressScatter);

    m_axisXPress = new QDateTimeAxis();
    m_axisXPress->setFormat("HH:mm");
    m_axisXPress->setTitleText(QStringLiteral("时间"));
    m_axisYPress = new QValueAxis();
    m_axisYPress->setTitleText(QStringLiteral("压力(MPa)"));
    m_axisYPress->setTitleBrush(QBrush(QColor(21, 101, 192)));
    m_axisYPress->setLabelsBrush(QBrush(QColor(21, 101, 192)));
    m_pressChart->addAxis(m_axisXPress, Qt::AlignBottom);
    m_pressChart->addAxis(m_axisYPress, Qt::AlignLeft);
    m_pressSeries->attachAxis(m_axisXPress);
    m_pressSeries->attachAxis(m_axisYPress);
    m_pressScatter->attachAxis(m_axisXPress);
    m_pressScatter->attachAxis(m_axisYPress);
    m_pressChart->legend()->setVisible(false);
    m_pressView->setChart(m_pressChart);
    static_cast<ValueLabelChartView *>(m_pressView)
        ->setValueLabels(m_pressSeries, QColor(13, 71, 161), 2);
}

double MainWindow::convertTempUnit(double celsius, int unitIdx) const
{
    switch (unitIdx) {
    case 1:  return celsius * 9.0 / 5.0 + 32.0;   // F
    case 2:  return celsius + 273.15;             // K
    default: return celsius;                      // C
    }
}

double MainWindow::convertPressUnit(double mpa, int unitIdx) const
{
    switch (unitIdx) {
    case 1:  return mpa * 1000.0;          // kPa
    case 2:  return mpa * 10.0;            // bar
    case 3:  return mpa * 145.0377;        // psi
    default: return mpa;                   // MPa
    }
}

QString MainWindow::formatFreq(quint16 hz) const
{
    if (hz == 0) {
        return QStringLiteral("--");   // 未锁定
    }
    if (m_freqUnitMonitorCombo && m_freqUnitMonitorCombo->currentIndex() == 1) {
        return QStringLiteral("%1 kHz").arg(hz / 1000.0, 0, 'f', 3);
    }
    return QStringLiteral("%1 Hz").arg(hz);
}

double MainWindow::convertTemp(double celsius) const
{
    return convertTempUnit(celsius, m_tempUnitCombo ? m_tempUnitCombo->currentIndex() : 0);
}

double MainWindow::convertPress(double mpa) const
{
    return convertPressUnit(mpa, m_pressUnitCombo ? m_pressUnitCombo->currentIndex() : 0);
}

void MainWindow::rebuildNodeCombos()
{
    const int count = m_nodeCountSpin->value();

    // 展示节点下拉框（监控页/曲线页）：全部节点，data = 节点索引
    for (QComboBox *combo : {m_monitorNodeCombo, m_chartNodeCombo}) {
        combo->blockSignals(true);
        combo->clear();
        for (int i = 0; i < count; ++i) {
            combo->addItem(m_wellView->nodeName(i), i);
        }
        const int sel = qBound(0, m_selectedNode, count - 1);
        combo->setCurrentIndex(sel);
        combo->blockSignals(false);
    }

    // 命令页查询目标：仅可查询节点（中继 + 井下底节），data = 节点索引
    const int prevTarget = m_targetCombo->currentData().isValid()
                               ? m_targetCombo->currentData().toInt() : -1;
    m_targetCombo->blockSignals(true);
    m_targetCombo->clear();
    for (int i = 1; i < count; ++i) {
        m_targetCombo->addItem(m_wellView->nodeName(i), i);
    }
    int targetSel = m_targetCombo->findData(qBound(1, prevTarget, count - 1));
    if (targetSel < 0) {
        targetSel = m_targetCombo->count() - 1;
    }
    m_targetCombo->setCurrentIndex(targetSel);
    m_targetCombo->blockSignals(false);
}

void MainWindow::onNodeSelected(int index)
{
    const int count = m_nodeCountSpin->value();
    if (index < 0 || index >= count) {
        return;
    }
    m_selectedNode = index;
    m_wellView->setSelectedIndex(index);

    // 监控页/曲线页下拉框双向同步（屏蔽信号避免回环）
    for (QComboBox *combo : {m_monitorNodeCombo, m_chartNodeCombo}) {
        if (combo->currentIndex() != index) {
            combo->blockSignals(true);
            combo->setCurrentIndex(index);
            combo->blockSignals(false);
        }
    }

    refreshCards();
    refreshCharts();
}

void MainWindow::refreshCards()
{
    const int idx = m_selectedNode;
    const NodeData d = (idx >= 0 && idx < m_nodeData.size()) ? m_nodeData[idx] : NodeData();
    const QString tempUnit = m_tempUnitMonitorCombo->currentText();
    const QString pressUnit = m_pressUnitMonitorCombo->currentText();

    if (d.hasVersion) {
        m_swLabel->setText(QString::number(d.sw));
        m_hwLabel->setText(QString::number(d.hw));
    } else {
        m_swLabel->setText("--");
        m_hwLabel->setText("--");
    }

    if (d.hasTempPress) {
        const double temp = convertTempUnit(d.tempC, m_tempUnitMonitorCombo->currentIndex());
        const double press = convertPressUnit(d.pressMPa, m_pressUnitMonitorCombo->currentIndex());
        m_tempLabel->setText(QStringLiteral("%1 %2").arg(temp, 0, 'f', 2).arg(tempUnit));
        m_pressLabel->setText(QStringLiteral("%1 %2").arg(press, 0, 'f', 2).arg(pressUnit));
    } else {
        m_tempLabel->setText(QStringLiteral("--.- %1").arg(tempUnit));
        m_pressLabel->setText(QStringLiteral("--.- %1").arg(pressUnit));
    }

    if (d.hasBattery) {
        m_batteryBar->setValue(d.batteryPct);
        m_batteryLabel->setText(QStringLiteral("%1 %").arg(d.batteryPct));
    } else {
        m_batteryBar->setValue(0);
        m_batteryLabel->setText("-- %");
    }

    if (d.hasFreq) {
        m_upFreqLabel->setText(QStringLiteral("%1 / %2")
                                   .arg(formatFreq(d.upF0)).arg(formatFreq(d.upF1)));
        m_dnFreqLabel->setText(QStringLiteral("%1 / %2")
                                   .arg(formatFreq(d.dnF0)).arg(formatFreq(d.dnF1)));
    } else {
        m_upFreqLabel->setText("--");
        m_dnFreqLabel->setText("--");
    }
}

void MainWindow::refreshCharts()
{
    if (!m_tempChart || !m_pressChart) {
        return;
    }

    const QString tempUnit = m_tempUnitCombo->currentText();
    const QString pressUnit = m_pressUnitCombo->currentText();
    const QString nodeName = (m_selectedNode >= 0)
                                 ? m_wellView->nodeName(m_selectedNode)
                                 : QString();
    m_axisYTemp->setTitleText(QStringLiteral("温度(%1) %2").arg(tempUnit, nodeName));
    m_axisYPress->setTitleText(QStringLiteral("压力(%1) %2").arg(pressUnit, nodeName));

    // 时间窗口（小时）
    const double windowHours[] = {1.0, 6.0, 12.0, 24.0};
    const int winIdx = qBound(0, m_xWindowCombo->currentIndex(), 3);
    const qint64 windowMs = static_cast<qint64>(windowHours[winIdx] * 3600.0 * 1000.0);

    const QDateTime now = QDateTime::currentDateTime();
    const QDateTime from = now.addMSecs(-windowMs);

    // 重建两条序列（线 + 散点标记）
    m_tempSeries->clear();
    m_pressSeries->clear();
    m_tempScatter->clear();
    m_pressScatter->clear();

    double tMin = 1e18, tMax = -1e18;
    double pMin = 1e18, pMax = -1e18;

    // 仅绘制当前选中节点的采样序列
    const QVector<Sample> &nodeSamples =
        (m_selectedNode >= 0 && m_selectedNode < m_samples.size())
            ? m_samples[m_selectedNode]
            : QVector<Sample>();

    for (const Sample &s : nodeSamples) {
        if (s.time < from) {
            continue;
        }
        const double tv = convertTemp(s.tempC);
        const double pv = convertPress(s.pressMPa);
        const qreal x = static_cast<qreal>(s.time.toMSecsSinceEpoch());

        m_tempSeries->append(x, tv);
        m_tempScatter->append(x, tv);
        m_pressSeries->append(x, pv);
        m_pressScatter->append(x, pv);
        tMin = qMin(tMin, tv);
        tMax = qMax(tMax, tv);
        pMin = qMin(pMin, pv);
        pMax = qMax(pMax, pv);
    }

    // X 轴范围
    m_axisXTemp->setRange(from, now);
    m_axisXPress->setRange(from, now);

    // Y 轴范围
    if (m_tempAutoY->isChecked()) {
        if (tMin > tMax) {
            m_axisYTemp->setRange(0, 100);
        } else {
            const double pad = qMax(1.0, (tMax - tMin) * 0.15);
            m_axisYTemp->setRange(tMin - pad, tMax + pad);
        }
    } else {
        m_axisYTemp->setRange(m_tempYMin->value(), m_tempYMax->value());
    }

    if (m_pressAutoY->isChecked()) {
        if (pMin > pMax) {
            m_axisYPress->setRange(0, 50);
        } else {
            const double pad = qMax(1.0, (pMax - pMin) * 0.15);
            m_axisYPress->setRange(pMin - pad, pMax + pad);
        }
    } else {
        m_axisYPress->setRange(m_pressYMin->value(), m_pressYMax->value());
    }

    // 日期标签
    m_dateLabel->setText(QStringLiteral("日期: %1").arg(now.toString("yyyy-MM-dd")));
}

void MainWindow::refreshPorts()
{
    const QString current = m_portCombo->currentText();
    m_portCombo->clear();
    m_portCombo->addItems(SerialManager::availablePorts());

    const int idx = m_portCombo->findText(current);
    if (idx >= 0) {
        m_portCombo->setCurrentIndex(idx);
    }
}

void MainWindow::applySettings()
{
    const QString port = m_settings->value("serial/port").toString();
    const QString baud = m_settings->value("serial/baud", "115200").toString();
    const int nodeCount = m_settings->value("well/nodeCount", 2).toInt();
    const int depth = m_settings->value("well/depth", 1000).toInt();

    const int pIdx = m_portCombo->findText(port);
    if (pIdx >= 0) {
        m_portCombo->setCurrentIndex(pIdx);
    }
    const int bIdx = m_baudCombo->findText(baud);
    if (bIdx >= 0) {
        m_baudCombo->setCurrentIndex(bIdx);
    }
    // 恢复界面期间屏蔽信号，避免 setValue 触发槽函数重复重建
    m_depthSpin->blockSignals(true);
    m_nodeCountSpin->blockSignals(true);
    m_depthSpin->setValue(depth);
    m_nodeCountSpin->setValue(nodeCount);
    m_depthSpin->blockSignals(false);
    m_nodeCountSpin->blockSignals(false);

    m_wellView->setTotalDepth(depth);
    m_wellView->setNodeCount(nodeCount);
    m_nodeLastUpdate.resize(nodeCount);
    m_samples.resize(nodeCount);
    m_nodeData.resize(nodeCount);
    if (m_selectedNode < 0) {
        m_selectedNode = nodeCount - 1;   // 默认展示井下底节
    }
    m_selectedNode = qBound(0, m_selectedNode, nodeCount - 1);
    rebuildDepthEditors();
    rebuildNodeCombos();
    m_wellView->setSelectedIndex(m_selectedNode);
    refreshCards();
    refreshCharts();   // 启动即刷新日期标签与空曲线坐标

    // 恢复各节点深度（井上节点恒为 0，不存）
    for (int i = 1; i < m_nodeDepthSpins.size(); ++i) {
        const int saved = m_settings->value(
            QStringLiteral("well/nodeDepth%1").arg(i), -1).toInt();
        if (saved >= 0) {
            m_nodeDepthSpins[i]->setValue(saved);
        }
    }
}

void MainWindow::saveSettings()
{
    m_settings->setValue("serial/port", m_portCombo->currentText());
    m_settings->setValue("serial/baud", m_baudCombo->currentText());
    m_settings->setValue("well/nodeCount", m_nodeCountSpin->value());
    m_settings->setValue("well/depth", m_depthSpin->value());
    for (int i = 1; i < m_nodeDepthSpins.size(); ++i) {
        m_settings->setValue(QStringLiteral("well/nodeDepth%1").arg(i),
                             m_nodeDepthSpins[i]->value());
    }
}

void MainWindow::closeEvent(QCloseEvent *event)
{
    saveSettings();
    m_serial->closePort();
    QMainWindow::closeEvent(event);
}

void MainWindow::onRefreshPorts()
{
    refreshPorts();
}

void MainWindow::onToggleOpen()
{
    if (m_serial->isOpen()) {
        m_serial->closePort();
        m_openBtn->setText(QStringLiteral("打开串口"));
        m_portCombo->setEnabled(true);
        m_baudCombo->setEnabled(true);
        statusBar()->showMessage(QStringLiteral("串口已关闭"), 3000);

        // 井上节点退回未知状态
        WellNodeInfo info;
        info.state = 0;
        m_wellView->setNodeInfo(0, info);
        return;
    }

    if (m_portCombo->currentText().isEmpty()) {
        statusBar()->showMessage(QStringLiteral("未检测到可用串口，请检查连接后点击刷新"), 5000);
        return;
    }

    const bool ok = m_serial->openPort(m_portCombo->currentText(),
                                       m_baudCombo->currentText().toInt());
    if (ok) {
        m_openBtn->setText(QStringLiteral("关闭串口"));
        m_portCombo->setEnabled(false);
        m_baudCombo->setEnabled(false);
        statusBar()->showMessage(QStringLiteral("串口已打开"), 3000);
        appendLog(QStringLiteral("[SYS] 串口已打开: %1 @ %2")
                      .arg(m_portCombo->currentText(), m_baudCombo->currentText()));
        saveSettings();

        // 井上节点标记在线
        WellNodeInfo info;
        info.state = 1;
        info.info = QStringLiteral("串口在线");
        info.lastUpdate = QDateTime::currentDateTime();
        m_wellView->setNodeInfo(0, info);
    }
    // 失败时错误信息经 errorOccurred 信号在状态栏提示
}

void MainWindow::onSendVersion()   { sendLine(QStringLiteral("v")); }
void MainWindow::onSendTempPress() { sendLine(QStringLiteral("t %1").arg(protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()))); }
void MainWindow::onSendBattery()   { sendLine(QStringLiteral("b %1").arg(protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()))); }
void MainWindow::onSendFreq()      { sendLine(QStringLiteral("f %1").arg(protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()))); }
void MainWindow::onSendScan()      { sendLine(QStringLiteral("s %1").arg(protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()))); }
void MainWindow::onSendHelp()      { sendLine("h"); }

void MainWindow::onSendSetId()
{
    sendLine(QStringLiteral("id %1").arg(m_addrSpin->value()));
}

void MainWindow::sendLine(const QString &cmd)
{
    if (!m_serial->isOpen()) {
        statusBar()->showMessage(QStringLiteral("串口未打开"), 3000);
        return;
    }
    appendLog(QStringLiteral("[TX] %1").arg(cmd));
    m_serial->sendCommand(cmd);
}

void MainWindow::onLineReceived(const QString &line)
{
    appendLog(QStringLiteral("[RX] %1").arg(line));
    handleResult(ProtocolParser::parse(line));
}

void MainWindow::handleResult(const QueryResult &res)
{
    switch (res.type) {
    case QueryResult::Type::Version: {
        const int idx = updateNodeBySrc(res.src,
                                        QStringLiteral("sw=%1 hw=%2").arg(res.sw).arg(res.hw), 1);
        if (idx >= 0) {
            if (idx >= m_nodeData.size()) {
                m_nodeData.resize(idx + 1);
            }
            m_nodeData[idx].hasVersion = true;
            m_nodeData[idx].sw = res.sw;
            m_nodeData[idx].hw = res.hw;
        }
        refreshCards();
        break;
    }

    case QueryResult::Type::TempPress: {
        const double temp = res.tempCelsius();
        const double press = res.pressMPa();
        const int idx = updateNodeBySrc(res.src, QStringLiteral("%1C %2MPa")
                                                      .arg(temp, 0, 'f', 1)
                                                      .arg(press, 0, 'f', 2), 1);
        if (idx >= 0) {
            if (idx >= m_nodeData.size()) {
                m_nodeData.resize(idx + 1);
            }
            m_nodeData[idx].hasTempPress = true;
            m_nodeData[idx].tempC = temp;
            m_nodeData[idx].pressMPa = press;

            // 存入该节点采样序列（保留最近 24 小时），重绘双曲线
            if (idx >= m_samples.size()) {
                m_samples.resize(idx + 1);
            }
            Sample sample;
            sample.time = QDateTime::currentDateTime();
            sample.tempC = temp;
            sample.pressMPa = press;
            m_samples[idx].append(sample);
            const QDateTime cutoff = sample.time.addMSecs(-24 * 3600 * 1000);
            while (!m_samples[idx].isEmpty() && m_samples[idx].first().time < cutoff) {
                m_samples[idx].removeFirst();
            }
        }
        refreshCards();
        refreshCharts();
        break;
    }

    case QueryResult::Type::Battery: {
        const int idx = updateNodeBySrc(res.src,
                                        QStringLiteral("电量%1%").arg(res.batteryPct), 1);
        if (idx >= 0) {
            if (idx >= m_nodeData.size()) {
                m_nodeData.resize(idx + 1);
            }
            m_nodeData[idx].hasBattery = true;
            m_nodeData[idx].batteryPct = res.batteryPct;
        }
        refreshCards();
        break;
    }

    case QueryResult::Type::Freq: {
        const int idx = updateNodeBySrc(res.src,
                                        QStringLiteral("up=%1,%2 dn=%3,%4")
                                            .arg(res.upF0).arg(res.upF1)
                                            .arg(res.dnF0).arg(res.dnF1), 1);
        if (idx >= 0) {
            if (idx >= m_nodeData.size()) {
                m_nodeData.resize(idx + 1);
            }
            m_nodeData[idx].hasFreq = true;
            m_nodeData[idx].upF0 = res.upF0;
            m_nodeData[idx].upF1 = res.upF1;
            m_nodeData[idx].dnF0 = res.dnF0;
            m_nodeData[idx].dnF1 = res.dnF1;
        }
        refreshCards();
        break;
    }

    case QueryResult::Type::Alarm:
        statusBar()->showMessage(res.message, 5000);
        updateNodeBySrc(res.src, QStringLiteral("告警 msg=%1").arg(res.alarmMsg), 2);
        break;

    case QueryResult::Type::Error:
        statusBar()->showMessage(res.message, 5000);
        break;

    case QueryResult::Type::Ok:
        statusBar()->showMessage(res.message, 5000);
        break;

    case QueryResult::Type::Help:
    case QueryResult::Type::Unknown:
    default:
        // 帮助与未知内容已落到日志区
        break;
    }
}

int MainWindow::updateNodeBySrc(quint8 src, const QString &info, int state)
{
    const int count = m_nodeCountSpin->value();
    int index;
    if (src == 0xFF) {
        // 旧固件回显无 src 字段：兼容落到井下末端节点
        index = count - 1;
    } else if (src == 0) {
        // 协议地址 0 = 井上主机
        index = 0;
    } else if (src == 14) {
        // 协议地址 14 = 井下底节
        index = count - 1;
    } else {
        // 协议地址 1~13 = 中继，索引与地址一致；超出当前节点数时收敛到末端
        index = qBound(1, static_cast<int>(src), count - 1);
    }

    WellNodeInfo node;
    node.state = state;
    node.info = info;
    node.lastUpdate = QDateTime::currentDateTime();
    m_wellView->setNodeInfo(index, node);

    if (index >= m_nodeLastUpdate.size()) {
        m_nodeLastUpdate.resize(index + 1);
    }
    m_nodeLastUpdate[index] = node.lastUpdate;
    return index;
}

void MainWindow::onNodeCountChanged(int count)
{
    m_wellView->setNodeCount(count);
    m_nodeLastUpdate.resize(count);
    m_samples.resize(count);
    m_nodeData.resize(count);
    if (m_selectedNode >= count) {
        m_selectedNode = count - 1;
    }
    rebuildDepthEditors();
    rebuildNodeCombos();
    m_wellView->setSelectedIndex(m_selectedNode);
    refreshCards();
    refreshCharts();
}

void MainWindow::onDepthChanged(int meters)
{
    m_wellView->setTotalDepth(meters);
    // 同步各节点深度编辑器的上限
    for (int i = 1; i < m_nodeDepthSpins.size(); ++i) {
        m_nodeDepthSpins[i]->setRange(0, meters);
    }
}

void MainWindow::rebuildDepthEditors()
{
    // 清空旧行（保留末尾 stretch）：每行是子布局，子布局本身就是 item，
    // 只能 delete item 一次，先清空其内部控件
    while (m_nodeDepthLayout->count() > 1) {
        QLayoutItem *item = m_nodeDepthLayout->takeAt(0);
        if (QLayout *sub = item->layout()) {
            while (sub->count() > 0) {
                QLayoutItem *child = sub->takeAt(0);
                delete child->widget();
                delete child;
            }
        }
        delete item;
    }
    m_nodeDepthSpins.clear();

    const int count = m_nodeCountSpin->value();
    const int totalDepth = m_depthSpin->value();
    auto *content = m_nodeDepthLayout->parentWidget();

    for (int i = 0; i < count; ++i) {
        auto *row = new QHBoxLayout();
        QString name;
        if (i == 0) {
            name = QStringLiteral("井上节点");
        } else if (i == count - 1) {
            name = QStringLiteral("井下节点");
        } else {
            name = QStringLiteral("中继%1").arg(i);
        }

        auto *label = new QLabel(name, content);
        label->setMinimumWidth(70);
        auto *spin = new QSpinBox(content);
        spin->setRange(0, totalDepth);
        spin->setSingleStep(10);
        spin->setSuffix(" m");
        // 默认深度：按节点数均匀分布
        spin->setValue((i == 0) ? 0 : totalDepth * i / (count - 1));
        spin->setEnabled(i != 0);   // 井上节点深度恒为 0

        row->addWidget(label);
        row->addWidget(spin, 1);
        m_nodeDepthLayout->insertLayout(m_nodeDepthLayout->count() - 1, row);
        m_nodeDepthSpins.append(spin);

        if (i != 0) {
            connect(spin, QOverload<int>::of(&QSpinBox::valueChanged),
                    this, &MainWindow::onNodeDepthChanged);
        }
    }

    // 把已有深度同步到示意图
    for (int i = 1; i < m_nodeDepthSpins.size(); ++i) {
        m_wellView->setNodeDepth(i, m_nodeDepthSpins[i]->value());
    }
}

void MainWindow::onNodeDepthChanged()
{
    for (int i = 1; i < m_nodeDepthSpins.size(); ++i) {
        m_wellView->setNodeDepth(i, m_nodeDepthSpins[i]->value());
    }
}

void MainWindow::onStaleCheck()
{
    // 井下节点（索引 1 起）超过 60 秒无数据则退回未知状态
    // 井上节点（索引 0）状态由串口开关决定，不参与超时回退
    const QDateTime now = QDateTime::currentDateTime();
    const int count = qMin(m_nodeCountSpin->value(), m_nodeLastUpdate.size());
    for (int i = 1; i < count; ++i) {
        if (!m_nodeLastUpdate[i].isValid()) {
            continue;
        }
        if (m_nodeLastUpdate[i].secsTo(now) >= kStaleSeconds) {
            m_nodeLastUpdate[i] = QDateTime();
            WellNodeInfo node;
            node.state = 0;
            m_wellView->setNodeInfo(i, node);
        }
    }
}

void MainWindow::onExportChart()
{
    if (m_selectedNode < 0 || m_selectedNode >= m_samples.size()
        || m_samples[m_selectedNode].isEmpty()) {
        statusBar()->showMessage(QStringLiteral("当前节点暂无采样数据，无法导出"), 4000);
        return;
    }

    const QString defaultName = QStringLiteral("温压曲线_%1.png")
                                    .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
    const QString path = QFileDialog::getSaveFileName(
        this, QStringLiteral("导出当日温压曲线图片"),
        QDir::home().filePath(defaultName),
        QStringLiteral("PNG 图片 (*.png)"));
    if (path.isEmpty()) {
        return;
    }

    // 导出前强制切到 24 小时窗口，保证"当日"完整
    const int savedWin = m_xWindowCombo->currentIndex();
    m_xWindowCombo->blockSignals(true);
    m_xWindowCombo->setCurrentIndex(3);
    m_xWindowCombo->blockSignals(false);
    refreshCharts();

    // 拼接双图为一张竖排图片
    const QSize sz(1200, 900);
    QImage img(sz, QImage::Format_ARGB32);
    img.fill(Qt::white);
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);

    QFont titleFont = p.font();
    titleFont.setPointSize(12);
    titleFont.setBold(true);
    p.setFont(titleFont);
    p.setPen(QColor(40, 52, 64));
    p.drawText(QRect(0, 8, sz.width(), 28), Qt::AlignCenter,
               QStringLiteral("温压曲线  %1  %2")
                   .arg(m_wellView->nodeName(m_selectedNode))
                   .arg(QDateTime::currentDateTime().toString("yyyy-MM-dd")));

    const QRect tempRect(20, 44, sz.width() - 40, sz.height() / 2 - 60);
    const QRect pressRect(20, sz.height() / 2 + 4, sz.width() - 40, sz.height() / 2 - 40);
    m_tempView->render(&p, tempRect, m_tempView->rect());
    m_pressView->render(&p, pressRect, m_pressView->rect());
    p.end();

    if (img.save(path, "PNG")) {
        statusBar()->showMessage(QStringLiteral("曲线已导出: %1").arg(path), 6000);
    } else {
        statusBar()->showMessage(QStringLiteral("导出失败，请检查路径权限"), 5000);
    }

    // 恢复用户原时间窗口
    m_xWindowCombo->blockSignals(true);
    m_xWindowCombo->setCurrentIndex(savedWin);
    m_xWindowCombo->blockSignals(false);
    refreshCharts();
}

void MainWindow::appendLog(const QString &text)
{
    m_log->appendPlainText(text);
}