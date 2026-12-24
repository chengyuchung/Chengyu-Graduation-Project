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
#include <QPainterPath>
#include <QSplitter>
#include <QTableWidget>
#include <QHeaderView>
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
#include <QFile>
#include <QTextStream>
#include <QStandardPaths>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QLineEdit>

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

/**
 * @brief 数据卡片迷你火花线
 * @details 绘制选中节点最近若干采样点的趋势折线与半透明填充
 */
class SparkLine : public QWidget
{
public:
    explicit SparkLine(QWidget *parent = nullptr)
        : QWidget(parent)
    {
        setFixedHeight(34);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    }

    void setData(const QVector<double> &values, const QColor &color)
    {
        m_values = values;
        m_color = color;
        update();
    }

protected:
    void paintEvent(QPaintEvent *event) override
    {
        Q_UNUSED(event);
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        if (m_values.size() < 2) {
            return;
        }
        double mn = m_values.first();
        double mx = mn;
        for (double v : m_values) {
            mn = qMin(mn, v);
            mx = qMax(mx, v);
        }
        if (qAbs(mx - mn) < 1e-9) {
            mn -= 1.0;
            mx += 1.0;
        }
        const QRectF r = rect().adjusted(2, 3, -2, -3);
        QPainterPath path;
        for (int i = 0; i < m_values.size(); ++i) {
            const double x = r.left() + r.width() * i / (m_values.size() - 1);
            const double y = r.bottom() - r.height() * (m_values[i] - mn) / (mx - mn);
            if (i == 0) {
                path.moveTo(x, y);
            } else {
                path.lineTo(x, y);
            }
        }
        QPainterPath area = path;
        area.lineTo(r.bottomRight());
        area.lineTo(r.bottomLeft());
        area.closeSubpath();
        QColor fill = m_color;
        fill.setAlpha(45);
        p.fillPath(area, fill);
        p.setPen(QPen(m_color, 1.6));
        p.drawPath(path);
    }

private:
    QVector<double> m_values;
    QColor m_color;
};

namespace {
constexpr int kStaleSeconds = 60;   // 节点数据超时（秒）退回休眠状态
constexpr int kRetentionDays = 365; // 采样数据保留期（天）

// 协议地址模型（与固件 bsw_node_id.h 对齐）：0=井上，49=井下底节，1~48=中继
constexpr int kProtoAddrBottom = 49;   // 井下底节固定地址
constexpr int kNodeCountMax    = 50;   // 节点总数上限（地址 0..49）

// 命令应答超时预算（与固件 APP/app_link 定时参数对齐，BIT=200ms）
constexpr int kShortFrameTxMs   = 21800; // 短帧发送预算 = LBT 2600 + 空中 19200（app_link.c SHORT_TX）
constexpr int kDataFrameTxMs    = 44200; // 数据帧发送预算 = LBT 2600 + 空中 41600（app_link.c DATA_TX）
constexpr int kBaseMarginMs     = 15000; // 固定基础余量（app_link.c BASE_MARGIN = 75×BIT）
constexpr int kHostMarginMs     = 2000;  // 主机侧串口链路附加余量
constexpr int kVersionTimeoutMs = 2000;  // v 为本地回显，无无线往返
constexpr int kFirstHopAliveMs  = 51600; // 心跳首跳 ALIVE 预警阈值（app_link.c HOP_ALIVE_TIMEOUT）

/** 节点采样 CSV 路径：baseDir 为空时用桌面数据文件夹，否则用用户指定目录 */
QString sampleFilePath(int nodeIndex, const QString &baseDir)
{
    const QString dir = baseDir.isEmpty()
                            ? QStandardPaths::writableLocation(QStandardPaths::DesktopLocation)
                                  + QStringLiteral("/油井采样数据")
                            : baseDir;
    QDir().mkpath(dir);
    return dir + QStringLiteral("/node%1.csv").arg(nodeIndex);
}

/** 采样字段序列化：无值写字段空串 */
QString sampleField(double v)
{
    return (v <= kSampleNoValue / 2) ? QString() : QString::number(v, 'f', 3);
}

double parseSampleField(const QString &text)
{
    return text.isEmpty() ? kSampleNoValue : text.toDouble();
}

/** 新建采样 CSV 时写 UTF-8 BOM + 中文表头（Excel 直开不乱码） */
void writeSampleHeader(QFile &file)
{
    file.write("\xEF\xBB\xBF");
    file.write("时间,温度(℃),压力(MPa),电量(%)\n");
}

/** Qt Charts 不走 QSS，深色主题需逐个画刷设置 */
void styleChartDark(QChart *chart, QAbstractAxis *axisX, QAbstractAxis *axisY)
{
    chart->setBackgroundBrush(QColor(0x0e, 0x1a, 0x30));
    chart->setBackgroundPen(QPen(QColor(0x1d, 0x3a, 0x6e)));
    chart->setPlotAreaBackgroundBrush(QColor(0x0d, 0x18, 0x30));
    chart->setPlotAreaBackgroundVisible(true);
    for (QAbstractAxis *axis : {axisX, axisY}) {
        axis->setLinePenColor(QColor(0x2b, 0x45, 0x70));
        axis->setGridLineColor(QColor(0x1d, 0x3a, 0x6e));
    }
    axisX->setLabelsColor(QColor(0x94, 0xa3, 0xb8));
}

/** 节点索引 → 协议地址：0=井上(0)、末端=井下底节(49)、其余=中继(索引 1~48) */
int protoAddrOf(int index, int nodeCount)
{
    if (index <= 0) {
        return 0;
    }
    if (index >= nodeCount - 1) {
        return kProtoAddrBottom;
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
    m_dataDir = m_settings->value("data/saveDir").toString();
    loadSamples();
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

    // 待回复凭据超时扫描（RTT 结算 / 首跳预警 / 超时告警）
    m_pendingTimer = new QTimer(this);
    m_pendingTimer->setInterval(250);
    connect(m_pendingTimer, &QTimer::timeout, this, &MainWindow::onPendingTimeoutCheck);
    m_pendingTimer->start();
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

    auto *titleLabel = new QLabel(QStringLiteral("◈ 油井双向通信系统远程终端"), toolbar);
    titleLabel->setObjectName("toolTitle");
    toolbar->addWidget(titleLabel);
    auto *portLabel = new QLabel(QStringLiteral("   串口:"), toolbar);
    toolbar->addWidget(portLabel);
    toolbar->addWidget(m_portCombo);
    toolbar->addWidget(m_refreshBtn);
    auto *baudLabel = new QLabel(QStringLiteral("  波特率:"), toolbar);
    toolbar->addWidget(baudLabel);
    toolbar->addWidget(m_baudCombo);
    m_linkStateLabel = new QLabel(QStringLiteral("● 未连接"), toolbar);
    m_linkStateLabel->setStyleSheet(QStringLiteral("color:#94a3b8;"));
    toolbar->addWidget(m_linkStateLabel);
    toolbar->addWidget(m_openBtn);
    auto *settingsBtn = new QPushButton(QStringLiteral("设置"), toolbar);
    settingsBtn->setObjectName("settingsBtn");
    toolbar->addWidget(settingsBtn);
    connect(settingsBtn, &QPushButton::clicked, this, [this]() {
        m_tabs->setCurrentIndex(3);
    });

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
    connect(m_btnHeartbeat, &QPushButton::clicked, this, &MainWindow::onSendHeartbeat);
    connect(m_btnHelp, &QPushButton::clicked, this, &MainWindow::onSendHelp);
    connect(m_btnSetId, &QPushButton::clicked, this, &MainWindow::onSendSetId);
    connect(m_btnNoise, &QPushButton::clicked, this, &MainWindow::onSendNoise);

    statusBar()->showMessage(QStringLiteral("就绪"));
}

QWidget *MainWindow::buildMonitorPage()
{
    // 左：井筒示意图；右：实时数据卡片
    auto *page = new QWidget(this);
    auto *splitter = new QSplitter(Qt::Horizontal, page);
    auto *root = new QVBoxLayout(page);
    root->setContentsMargins(4, 4, 4, 4);

    // 左面板：面板头 + 井筒示意图
    auto *wellPanel = new QWidget(splitter);
    wellPanel->setObjectName("panel");
    auto *wellLayout = new QVBoxLayout(wellPanel);
    wellLayout->setContentsMargins(10, 8, 10, 10);
    wellLayout->setSpacing(6);
    auto *wellHeader = new QLabel(QStringLiteral("◈ 油井结构与节点分布"), wellPanel);
    wellHeader->setObjectName("panelHeader");
    wellLayout->addWidget(wellHeader);
    m_wellView = new WellboreView(wellPanel);
    wellLayout->addWidget(m_wellView, 1);
    splitter->addWidget(wellPanel);

    // 右列：节点信息表 + 数据卡片 + 版本 + 通信频点
    auto *cardsPanel = new QWidget(splitter);
    auto *cardsLayout = new QVBoxLayout(cardsPanel);
    cardsLayout->setContentsMargins(0, 0, 0, 0);
    cardsLayout->setSpacing(8);

    // 节点信息表（名称/编号/深度/在线状态）
    auto *tableBox = new QGroupBox(QStringLiteral("节点信息"), cardsPanel);
    tableBox->setObjectName("panel");
    auto *tableLayout = new QVBoxLayout(tableBox);
    m_nodeTable = new QTableWidget(0, 4, tableBox);
    m_nodeTable->setHorizontalHeaderLabels({QStringLiteral("节点名称"), QStringLiteral("节点编号"),
                                            QStringLiteral("节点深度"), QStringLiteral("在线状态")});
    m_nodeTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_nodeTable->setSelectionMode(QAbstractItemView::SingleSelection);
    m_nodeTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_nodeTable->verticalHeader()->setVisible(false);
    m_nodeTable->setMaximumHeight(230);
    tableLayout->addWidget(m_nodeTable);
    cardsLayout->addWidget(tableBox);

    // 展示节点选择 + 卡片单位（点击示意图节点/表格行/下拉框均可切换）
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

    // 三张数据卡片：温度/压力（带迷你火花线）、电量（带电量条）
    auto *cardsRow = new QHBoxLayout();
    cardsRow->setSpacing(12);
    auto *tempPanel = new QGroupBox(QStringLiteral("温度"), cardsPanel);
    tempPanel->setObjectName("card");
    auto *tempLayout = new QVBoxLayout(tempPanel);
    tempLayout->setContentsMargins(14, 14, 14, 14);
    m_tempLabel = new QLabel("--.- C", tempPanel);
    m_tempLabel->setAlignment(Qt::AlignCenter);
    m_tempLabel->setObjectName("numTemp");
    m_tempSpark = new SparkLine(tempPanel);
    tempLayout->addWidget(m_tempLabel);
    tempLayout->addWidget(m_tempSpark);
    cardsRow->addWidget(tempPanel);

    auto *pressPanel = new QGroupBox(QStringLiteral("压力"), cardsPanel);
    pressPanel->setObjectName("card");
    auto *pressLayout = new QVBoxLayout(pressPanel);
    pressLayout->setContentsMargins(14, 14, 14, 14);
    m_pressLabel = new QLabel("--.- MPa", pressPanel);
    m_pressLabel->setAlignment(Qt::AlignCenter);
    m_pressLabel->setObjectName("numPress");
    m_pressSpark = new SparkLine(pressPanel);
    pressLayout->addWidget(m_pressLabel);
    pressLayout->addWidget(m_pressSpark);
    cardsRow->addWidget(pressPanel);

    auto *battPanel = new QGroupBox(QStringLiteral("电量"), cardsPanel);
    battPanel->setObjectName("card");
    auto *battLayout = new QVBoxLayout(battPanel);
    battLayout->setContentsMargins(14, 14, 14, 14);
    m_batteryLabel = new QLabel("-- %", battPanel);
    m_batteryLabel->setAlignment(Qt::AlignCenter);
    m_batteryLabel->setObjectName("numBatt");
    m_batteryBar = new QProgressBar(battPanel);
    m_batteryBar->setRange(0, 100);
    m_batteryBar->setValue(0);
    m_batteryBar->setTextVisible(false);
    battLayout->addWidget(m_batteryLabel);
    battLayout->addWidget(m_batteryBar);
    cardsRow->addWidget(battPanel);
    cardsLayout->addLayout(cardsRow);

    // 版本（横向紧凑）
    auto *verPanel = new QGroupBox(QStringLiteral("版本"), cardsPanel);
    auto *verLayout = new QHBoxLayout(verPanel);
    m_swLabel = new QLabel("--", verPanel);
    m_hwLabel = new QLabel("--", verPanel);
    m_swLabel->setObjectName("verLabel");
    m_hwLabel->setObjectName("verLabel");
    verLayout->addWidget(new QLabel(QStringLiteral("软件:"), verPanel));
    verLayout->addWidget(m_swLabel, 1);
    verLayout->addWidget(new QLabel(QStringLiteral("硬件:"), verPanel));
    verLayout->addWidget(m_hwLabel, 1);
    cardsLayout->addWidget(verPanel);

    // 通信频点面板：保留展示上/下行频对 f0/f1
    auto *freqPanel = new QGroupBox(QStringLiteral("通信频点"), cardsPanel);
    freqPanel->setObjectName("panel");
    auto *freqLayout = new QFormLayout(freqPanel);
    m_upFreqLabel = new QLabel("--", freqPanel);
    m_dnFreqLabel = new QLabel("--", freqPanel);
    m_upFreqLabel->setObjectName("freqLabel");
    m_dnFreqLabel->setObjectName("freqLabel");
    freqLayout->addRow(QStringLiteral("上行:"), m_upFreqLabel);
    freqLayout->addRow(QStringLiteral("下行:"), m_dnFreqLabel);
    cardsLayout->addWidget(freqPanel);

    cardsLayout->addStretch(1);
    splitter->addWidget(cardsPanel);
    splitter->setStretchFactor(0, 3);
    splitter->setStretchFactor(1, 2);

    // 展示节点切换：下拉框 / 点击示意图节点 / 点击表格行 三向同步
    connect(m_monitorNodeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onNodeSelected);
    connect(m_tempUnitMonitorCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCards(); });
    connect(m_pressUnitMonitorCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCards(); });
    connect(m_freqUnitMonitorCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { refreshCards(); });
    auto nodeClickHandler = [this](int index) {
        if (m_monitorNodeCombo->currentIndex() == index) {
            onNodeSelected(index);
        } else {
            m_monitorNodeCombo->setCurrentIndex(index);
        }
    };
    connect(m_wellView, &WellboreView::nodeClicked, this, nodeClickHandler);
    connect(m_nodeTable, &QTableWidget::cellClicked, this,
            [nodeClickHandler](int row, int) { nodeClickHandler(row); });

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
                              QStringLiteral("12小时"), QStringLiteral("24小时"),
                              QStringLiteral("3天"), QStringLiteral("7天"),
                              QStringLiteral("30天"), QStringLiteral("90天"),
                              QStringLiteral("180天")});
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
    m_exportDataBtn = new QPushButton(QStringLiteral("导出数据 (CSV)"), cfgGroup);
    cfgLayout->addWidget(m_exportBtn);
    cfgLayout->addWidget(m_exportDataBtn);
    root->addWidget(cfgGroup);

    // ---- 温度/压力分离双图（可拖拽分割，带采样点数值标注） ----
    auto *splitter = new QSplitter(Qt::Vertical, page);

    m_tempView = new ValueLabelChartView(splitter);
    m_tempView->setRenderHint(QPainter::Antialiasing);
    splitter->addWidget(m_tempView);

    m_pressView = new ValueLabelChartView(splitter);
    m_pressView->setRenderHint(QPainter::Antialiasing);
    splitter->addWidget(m_pressView);

    m_battView = new ValueLabelChartView(splitter);
    m_battView->setRenderHint(QPainter::Antialiasing);
    splitter->addWidget(m_battView);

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
    connect(m_exportDataBtn, &QPushButton::clicked, this, &MainWindow::onExportData);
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
    // 固件电量采集未接线（_handle_query_battery 故意不回包），禁用避免假超时告警
    m_btnBattery->setEnabled(false);
    m_btnBattery->setToolTip(QStringLiteral("固件电量采集未接线，暂不支持查询（硬件就绪后启用）"));
    m_btnFreq = new QPushButton(QStringLiteral("查询频点 (f)"), cmdGroup);
    m_btnScan = new QPushButton(QStringLiteral("命令扫频 (s)"), cmdGroup);
    m_btnHeartbeat = new QPushButton(QStringLiteral("心跳排查 (h)"), cmdGroup);
    m_btnHelp = new QPushButton(QStringLiteral("帮助 (?)"), cmdGroup);
    m_btnNoise = new QPushButton(QStringLiteral("噪声监测 (n)"), cmdGroup);

    // 查询目标节点：按当前节点数动态生成（中继1~N-2 + 井下底节），见 rebuildNodeCombos
    m_targetCombo = new QComboBox(cmdGroup);

    m_addrSpin = new QSpinBox(cmdGroup);
    m_addrSpin->setRange(0, kProtoAddrBottom);
    m_addrSpin->setValue(0);
    m_btnSetId = new QPushButton(QStringLiteral("设置本机地址"), cmdGroup);
    m_noiseLabel = new QLabel(QStringLiteral("--"), cmdGroup);

    cmdLayout->addWidget(m_btnVersion);
    cmdLayout->addWidget(m_btnTempPress);
    cmdLayout->addWidget(m_btnBattery);
    cmdLayout->addWidget(m_btnFreq);
    cmdLayout->addWidget(m_btnScan);
    cmdLayout->addWidget(m_btnHeartbeat);
    cmdLayout->addWidget(m_btnHelp);
    cmdLayout->addWidget(m_btnNoise);
    cmdLayout->addWidget(new QLabel(QStringLiteral("查询目标:"), cmdGroup));
    cmdLayout->addWidget(m_targetCombo);
    cmdLayout->addStretch(1);
    cmdLayout->addWidget(new QLabel(QStringLiteral("地址(0~49):"), cmdGroup));
    cmdLayout->addWidget(m_addrSpin);
    cmdLayout->addWidget(m_btnSetId);
    cmdLayout->addWidget(m_noiseLabel);
    root->addWidget(cmdGroup);

    // 在途命令倒计时：发出命令后按超时预算实时递减（250ms 刷新）
    auto *pendingRow = new QHBoxLayout();
    m_pendingLabel = new QLabel(QStringLiteral("无在途命令"), page);
    m_pendingLabel->setMinimumWidth(360);
    m_pendingLabel->setStyleSheet(QStringLiteral("color:#94a3b8;"));
    m_pendingBar = new QProgressBar(page);
    m_pendingBar->setRange(0, 1000);
    m_pendingBar->setValue(0);
    m_pendingBar->setTextVisible(false);
    m_pendingBar->setFixedHeight(14);
    pendingRow->addWidget(m_pendingLabel);
    pendingRow->addWidget(m_pendingBar, 1);
    root->addLayout(pendingRow);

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
    m_nodeCountSpin->setRange(2, kNodeCountMax);
    m_nodeCountSpin->setValue(2);

    m_depthSpin = new QSpinBox(cfgGroup);
    m_depthSpin->setRange(10, 10000);
    m_depthSpin->setSingleStep(100);
    m_depthSpin->setValue(1000);
    m_depthSpin->setSuffix(" m");

    cfgLayout->addRow(QStringLiteral("节点总数:"), m_nodeCountSpin);
    cfgLayout->addRow(QStringLiteral("井筒总长:"), m_depthSpin);

    // 本地接入节点地址：串口实际所接节点，超时预算/可用命令按接入点换算
    m_localAddrSpin = new QSpinBox(cfgGroup);
    m_localAddrSpin->setRange(0, kProtoAddrBottom);
    m_localAddrSpin->setValue(0);
    auto *localRow = new QHBoxLayout();
    localRow->addWidget(m_localAddrSpin);
    localRow->addWidget(new QLabel(QStringLiteral("串口所接节点（0=井上，49=井下底节）"), cfgGroup));
    cfgLayout->addRow(QStringLiteral("本地接入节点地址:"), localRow);

    // 数据保存目录：留空 = 默认应用数据目录；指定后所有采样自动写入该目录
    auto *dirRow = new QHBoxLayout();
    m_dataDirEdit = new QLineEdit(cfgGroup);
    m_dataDirEdit->setReadOnly(true);
    m_dataDirEdit->setPlaceholderText(QStringLiteral("默认（桌面/油井采样数据）"));
    m_dataDirBtn = new QPushButton(QStringLiteral("浏览..."), cfgGroup);
    dirRow->addWidget(m_dataDirEdit, 1);
    dirRow->addWidget(m_dataDirBtn);
    cfgLayout->addRow(QStringLiteral("数据保存目录:"), dirRow);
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
    connect(m_localAddrSpin, QOverload<int>::of(&QSpinBox::valueChanged),
            this, [this](int addr) {
        m_localAddr = addr;
        refreshLocalAccessUi();
        saveSettings();
    });
    connect(m_dataDirBtn, &QPushButton::clicked, this, &MainWindow::onBrowseDataDir);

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
    styleChartDark(m_tempChart, m_axisXTemp, m_axisYTemp);
    m_tempView->setChart(m_tempChart);
    static_cast<ValueLabelChartView *>(m_tempView)
        ->setValueLabels(m_tempSeries, QColor(255, 171, 105), 1);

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
    styleChartDark(m_pressChart, m_axisXPress, m_axisYPress);
    m_pressView->setChart(m_pressChart);
    static_cast<ValueLabelChartView *>(m_pressView)
        ->setValueLabels(m_pressSeries, QColor(129, 212, 250), 2);

    // 电量图
    m_battChart = new QChart();
    m_battChart->setBackgroundRoundness(6);
    m_battSeries = new QLineSeries();
    m_battSeries->setName(QStringLiteral("电量"));
    QPen battPen(QColor(46, 125, 50));
    battPen.setWidth(2);
    m_battSeries->setPen(battPen);
    m_battChart->addSeries(m_battSeries);

    m_battScatter = new QScatterSeries();
    m_battScatter->setMarkerShape(QScatterSeries::MarkerShapeCircle);
    m_battScatter->setMarkerSize(7);
    m_battScatter->setBorderColor(QColor(27, 94, 32));
    m_battScatter->setColor(QColor(102, 187, 106));
    m_battChart->addSeries(m_battScatter);

    m_axisXBatt = new QDateTimeAxis();
    m_axisXBatt->setFormat("HH:mm");
    m_axisXBatt->setTitleText(QStringLiteral("时间"));
    m_axisYBatt = new QValueAxis();
    m_axisYBatt->setTitleText(QStringLiteral("电量(%)"));
    m_axisYBatt->setTitleBrush(QBrush(QColor(102, 187, 106)));
    m_axisYBatt->setLabelsBrush(QBrush(QColor(102, 187, 106)));
    m_battChart->addAxis(m_axisXBatt, Qt::AlignBottom);
    m_battChart->addAxis(m_axisYBatt, Qt::AlignLeft);
    m_battSeries->attachAxis(m_axisXBatt);
    m_battSeries->attachAxis(m_axisYBatt);
    m_battScatter->attachAxis(m_axisXBatt);
    m_battScatter->attachAxis(m_axisYBatt);
    m_battChart->legend()->setVisible(false);
    styleChartDark(m_battChart, m_axisXBatt, m_axisYBatt);
    m_battView->setChart(m_battChart);
    static_cast<ValueLabelChartView *>(m_battView)
        ->setValueLabels(m_battSeries, QColor(178, 255, 165), 0);
}

void MainWindow::loadSamples()
{
    const QDateTime cutoff =
        QDateTime::currentDateTime().addDays(-kRetentionDays);
    m_samples.clear();
    for (int i = 0; i < kNodeCountMax; ++i) {
        QFile file(sampleFilePath(i, m_dataDir));
        if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
            continue;
        }
        QTextStream in(&file);
        QVector<Sample> loaded;
        bool pruned = false;
        while (!in.atEnd()) {
            const QStringList cols = in.readLine().split(',');
            if (cols.size() < 4) {
                continue;
            }
            const QDateTime time =
                QDateTime::fromString(cols[0], QStringLiteral("yyyy-MM-dd HH:mm:ss"));
            if (!time.isValid()) {
                continue;   // 表头或坏行
            }
            if (time < cutoff) {
                pruned = true;
                continue;
            }
            Sample s;
            s.time = time;
            s.tempC = parseSampleField(cols[1]);
            s.pressMPa = parseSampleField(cols[2]);
            s.batteryPct = parseSampleField(cols[3]);
            loaded.append(s);
        }
        file.close();
        // 超保留期的行落盘裁剪，防文件无限增长
        if (pruned && file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            writeSampleHeader(file);
            QTextStream out(&file);
            for (const Sample &s : loaded) {
                out << formatSampleRow(s) << '\n';
            }
        }
        if (!loaded.isEmpty()) {
            if (i >= m_samples.size()) {
                m_samples.resize(i + 1);
            }
            m_samples[i] = loaded;
        }
    }
}

void MainWindow::appendSampleFile(int nodeIndex, const Sample &sample)
{
    QFile file(sampleFilePath(nodeIndex, m_dataDir));
    if (!file.open(QIODevice::Append | QIODevice::Text)) {
        return;
    }
    if (file.size() == 0) {
        writeSampleHeader(file);
    }
    QTextStream out(&file);
    out << formatSampleRow(sample) << '\n';
}

QString MainWindow::formatSampleRow(const Sample &s) const
{
    const QString batt = (s.batteryPct <= kSampleNoValue / 2)
                             ? QString()
                             : QString::number(s.batteryPct, 'f', 0);
    return s.time.toString(QStringLiteral("yyyy-MM-dd HH:mm:ss"))
           + ',' + sampleField(s.tempC)
           + ',' + sampleField(s.pressMPa)
           + ',' + batt;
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

QString MainWindow::formatFreq(quint16 dhz) const
{
    if (dhz == 0) {
        return QStringLiteral("--");   // 未锁定
    }
    if (m_freqUnitMonitorCombo && m_freqUnitMonitorCombo->currentIndex() == 1) {
        return QStringLiteral("%1 kHz").arg(dhz / 10000.0, 0, 'f', 4);
    }
    return QStringLiteral("%1 Hz").arg(dhz / 10.0, 0, 'f', 1);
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
    m_nodeTable->selectRow(index);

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

    refreshSparkLines();
    refreshNodeTable();
}

void MainWindow::refreshCharts()
{
    if (!m_tempChart || !m_pressChart) {
        return;
    }

    const QString tempUnit = m_tempUnitCombo->currentText();
    const QString pressUnit = m_pressUnitCombo->currentText();
    // 纵轴只标物理量+单位：展示节点由上方下拉框选择，不在轴标题重复
    m_axisYTemp->setTitleText(QStringLiteral("温度(%1)").arg(tempUnit));
    m_axisYPress->setTitleText(QStringLiteral("压力(%1)").arg(pressUnit));

    // 时间窗口（天，覆盖小时级到半年）
    const double windowDays[] = {1.0 / 24, 6.0 / 24, 12.0 / 24, 1.0,
                                 3.0, 7.0, 30.0, 90.0, 180.0};
    const int winIdx = qBound(0, m_xWindowCombo->currentIndex(), 8);
    const qint64 windowMs = static_cast<qint64>(windowDays[winIdx] * 24.0 * 3600.0 * 1000.0);
    // 刻度格式随窗口跨度自适应
    const QString xFormat = (winIdx <= 3) ? QStringLiteral("HH:mm")
                          : (winIdx <= 5) ? QStringLiteral("MM-dd HH:mm")
                                          : QStringLiteral("yy-MM-dd");
    m_axisXTemp->setFormat(xFormat);
    m_axisXPress->setFormat(xFormat);
    m_axisXBatt->setFormat(xFormat);

    const QDateTime now = QDateTime::currentDateTime();
    const QDateTime from = now.addMSecs(-windowMs);

    // 重建三条序列（线 + 散点标记）
    m_tempSeries->clear();
    m_pressSeries->clear();
    m_battSeries->clear();
    m_tempScatter->clear();
    m_pressScatter->clear();
    m_battScatter->clear();

    double tMin = 1e18, tMax = -1e18;
    double pMin = 1e18, pMax = -1e18;
    double bMin = 1e18, bMax = -1e18;

    // 仅绘制当前选中节点的采样序列（温压与电量分时到达，按字段过滤）
    const QVector<Sample> &nodeSamples =
        (m_selectedNode >= 0 && m_selectedNode < m_samples.size())
            ? m_samples[m_selectedNode]
            : QVector<Sample>();

    for (const Sample &s : nodeSamples) {
        if (s.time < from) {
            continue;
        }
        const qreal x = static_cast<qreal>(s.time.toMSecsSinceEpoch());
        if (s.tempC > kSampleNoValue / 2) {
            const double tv = convertTemp(s.tempC);
            m_tempSeries->append(x, tv);
            m_tempScatter->append(x, tv);
            tMin = qMin(tMin, tv);
            tMax = qMax(tMax, tv);
        }
        if (s.pressMPa > kSampleNoValue / 2) {
            const double pv = convertPress(s.pressMPa);
            m_pressSeries->append(x, pv);
            m_pressScatter->append(x, pv);
            pMin = qMin(pMin, pv);
            pMax = qMax(pMax, pv);
        }
        if (s.batteryPct > kSampleNoValue / 2) {
            m_battSeries->append(x, s.batteryPct);
            m_battScatter->append(x, s.batteryPct);
            bMin = qMin(bMin, s.batteryPct);
            bMax = qMax(bMax, s.batteryPct);
        }
    }

    // X 轴范围
    m_axisXTemp->setRange(from, now);
    m_axisXPress->setRange(from, now);
    m_axisXBatt->setRange(from, now);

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

    // 电量 Y 轴：自动收放但钳制在 0~100%
    if (bMin > bMax) {
        m_axisYBatt->setRange(0, 100);
    } else {
        const double pad = qMax(1.0, (bMax - bMin) * 0.15);
        m_axisYBatt->setRange(qMax(0.0, bMin - pad), qMin(100.0, bMax + pad));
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
    m_localAddrSpin->blockSignals(true);
    m_localAddrSpin->setValue(m_settings->value("link/localAddr", 0).toInt());
    m_localAddrSpin->blockSignals(false);
    m_localAddr = m_localAddrSpin->value();
    refreshLocalAccessUi();

    m_wellView->setTotalDepth(depth);
    m_wellView->setNodeCount(nodeCount);
    m_dataDirEdit->setText(m_dataDir);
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
    m_settings->setValue("link/localAddr", m_localAddrSpin->value());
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
        m_pending.clear();   // 串口已关，在途凭据不再结算
        m_openBtn->setText(QStringLiteral("打开串口"));
        m_portCombo->setEnabled(true);
        m_baudCombo->setEnabled(true);
        refreshLocalAccessUi();
        m_linkStateLabel->setStyleSheet(QStringLiteral("color:#94a3b8;"));
        statusBar()->showMessage(QStringLiteral("串口已关闭"), 3000);

        // 井上节点退回休眠状态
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
        refreshLocalAccessUi();
        m_linkStateLabel->setStyleSheet(QStringLiteral("color:#4ade80;font-weight:bold;"));
        statusBar()->showMessage(QStringLiteral("串口已打开"), 3000);
        appendLog(QStringLiteral("[SYS] 串口已打开: %1 @ %2")
                      .arg(m_portCombo->currentText(), m_baudCombo->currentText()));
        saveSettings();
        // 告知井上真实链深（固件应答预算按此换算）；仅接入井上时下发
        if (m_localAddr == 0) {
            sendLine(QStringLiteral("d %1").arg(m_nodeCountSpin->value() - 1));
        }

        // 井上节点标记在线
        WellNodeInfo info;
        info.state = 1;
        info.info = QStringLiteral("串口在线");
        info.lastUpdate = QDateTime::currentDateTime();
        m_wellView->setNodeInfo(0, info);
    }
    // 失败时错误信息经 errorOccurred 信号在状态栏提示
}

// v 为本地回显（src=所接节点地址），无无线往返；不按 src 匹配（0xFF），避免接入非井上节点时假超时
void MainWindow::onSendVersion()   { sendLine(QStringLiteral("v"), QueryResult::Type::Version, 0xFF); }
void MainWindow::onSendTempPress() { const int addr = protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()); sendLine(QStringLiteral("t %1").arg(addr), QueryResult::Type::TempPress, static_cast<quint8>(addr)); }
void MainWindow::onSendBattery()   { const int addr = protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()); sendLine(QStringLiteral("b %1").arg(addr), QueryResult::Type::Battery, static_cast<quint8>(addr)); }
void MainWindow::onSendFreq()      { const int addr = protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()); sendLine(QStringLiteral("f %1").arg(addr), QueryResult::Type::Freq, static_cast<quint8>(addr)); }
void MainWindow::onSendScan()      { sendLine(QStringLiteral("s %1").arg(protoAddrOf(m_targetCombo->currentData().toInt(), m_nodeCountSpin->value()))); }   // 扫频无端到端回复，不登记凭据
void MainWindow::onSendHeartbeat() { sendLine(QStringLiteral("h"), QueryResult::Type::Heartbeat, kProtoAddrBottom); }   // 固件固定查至底节（地址 49）
void MainWindow::onSendHelp()      { sendLine("?"); }

void MainWindow::onSendSetId()
{
    sendLine(QStringLiteral("id %1").arg(m_addrSpin->value()));
}

void MainWindow::onSendNoise()
{
    sendLine(QStringLiteral("n"));   // 噪声监测开关，无端到端回复，不登记凭据
}

void MainWindow::sendLine(const QString &cmd, QueryResult::Type expectType, quint8 expectSrc)
{
    if (!m_serial->isOpen()) {
        statusBar()->showMessage(QStringLiteral("串口未打开"), 3000);
        return;
    }
    appendLog(QStringLiteral("[TX] %1").arg(cmd));
    m_serial->sendCommand(cmd);

    if (expectType == QueryResult::Type::Unknown) {
        return;   // s/id/n/? 等无端到端回复，不登记凭据
    }
    PendingCmd p;
    p.cmd = cmd;
    p.expectType = expectType;
    p.expectSrc = expectSrc;
    p.timeoutMs = timeoutForCmd(expectType, expectSrc);
    p.timer.start();
    m_pending.append(p);
    refreshPendingDisplay();
}

int MainWindow::timeoutForCmd(QueryResult::Type type, quint8 src) const
{
    // 按本地接入点换算：跳数 = 目标与接入点在链上的位置距离
    const int origin = chainPosOf(m_localAddr);
    switch (type) {
    case QueryResult::Type::Version:
        return kVersionTimeoutMs;
    case QueryResult::Type::Heartbeat: {
        // 心跳 h：接入点下行至底节每中继 2 帧（先回 ALIVE 再转发）+ 上行每跳 1 帧
        const int hops = qMax(0, (m_nodeCountSpin->value() - 1) - origin);
        if (hops == 0) {
            return kVersionTimeoutMs;   // 接入点即底节，本地回显
        }
        return (3 * hops - 1) * kShortFrameTxMs + kBaseMarginMs + kHostMarginMs;
    }
    case QueryResult::Type::TempPress:
    case QueryResult::Type::Battery:
    case QueryResult::Type::Freq: {
        const int hops = qAbs(chainPosOf(src) - origin);
        if (hops == 0) {
            return kVersionTimeoutMs;   // 查询接入节点自身，本地回显
        }
        return hops * (kShortFrameTxMs + kDataFrameTxMs) + kBaseMarginMs + kHostMarginMs;
    }
    default:
        return kBaseMarginMs + kHostMarginMs;
    }
}

int MainWindow::chainPosOf(int addr) const
{
    if (addr <= 0) {
        return 0;
    }
    if (addr >= kProtoAddrBottom) {
        return m_nodeCountSpin->value() - 1;
    }
    return addr;
}

void MainWindow::refreshLocalAccessUi()
{
    // h/s/t/f/n 在固件中均为井上专属命令（app_remote_cmd 角色门控）：仅接入井上节点时可用
    // b 恒禁用（固件电量采集未接线，见 buildCommandPage）
    const bool surface = (m_localAddr == 0);
    const QString tip = surface ? QString()
                                : QStringLiteral("固件限定该命令仅井上节点可用，接入地址0时才能发送");
    m_btnScan->setEnabled(surface);
    m_btnHeartbeat->setEnabled(surface);
    m_btnTempPress->setEnabled(surface);
    m_btnFreq->setEnabled(surface);
    m_btnNoise->setEnabled(surface);
    m_btnScan->setToolTip(tip);
    m_btnHeartbeat->setToolTip(tip);
    m_btnTempPress->setToolTip(tip);
    m_btnFreq->setToolTip(tip);
    m_btnNoise->setToolTip(tip);

    if (!m_serial->isOpen()) {
        m_linkStateLabel->setText(QStringLiteral("● 未连接"));
        return;
    }
    QString name;
    if (m_localAddr == 0) {
        name = QStringLiteral("井上节点");
    } else if (m_localAddr == kProtoAddrBottom) {
        name = QStringLiteral("井下节点");
    } else {
        name = QStringLiteral("中继%1").arg(m_localAddr);
    }
    m_linkStateLabel->setText(QStringLiteral("● 已连接 · 接入:%1 %2")
                                  .arg(m_localAddr).arg(name));
}

void MainWindow::onLineReceived(const QString &line)
{
    appendLog(QStringLiteral("[RX] %1").arg(line));
    const QueryResult res = ProtocolParser::parse(line);
    settlePending(res);
    handleResult(res);
}

void MainWindow::settlePending(const QueryResult &res)
{
    if (res.type == QueryResult::Type::LinkFail && res.linkNodeB != 0xFF) {
        // 真实相邻节点断链才中止心跳；0xFF 只是扫频未发现新下级，不清除在途凭据。
        for (int i = m_pending.size() - 1; i >= 0; --i) {
            if (m_pending[i].expectType == QueryResult::Type::Heartbeat) {
                appendLog(QStringLiteral("[WARN] 心跳排查中止：节点 %1 与节点 %2 之间断链")
                              .arg(res.linkNodeA).arg(res.linkNodeB));
                m_pending.remove(i);
            }
        }
        return;
    }

    if (res.type == QueryResult::Type::HeartbeatAlive) {
        // 首跳中继存活证明：不结算心跳凭据，仅标记首跳已见（供首跳预警）
        for (PendingCmd &p : m_pending) {
            if (p.expectType == QueryResult::Type::Heartbeat) {
                p.firstHopSeen = true;
            }
        }
        return;
    }

    // 按 (类型, src) 匹配结算并计算 RTT
    for (int i = 0; i < m_pending.size(); ++i) {
        const PendingCmd &p = m_pending[i];
        if (res.type != p.expectType) {
            continue;
        }
        if (res.src != 0xFF && p.expectSrc != 0xFF && res.src != p.expectSrc) {
            continue;
        }
        const qint64 rtt = p.timer.elapsed();
        appendLog(QStringLiteral("[OK] \"%1\" 用时 %2 ms").arg(p.cmd).arg(rtt));
        statusBar()->showMessage(QStringLiteral("命令 %1 响应 %2 ms").arg(p.cmd).arg(rtt), 5000);
        m_pending.remove(i);
        return;
    }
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

            // 存入该节点采样序列（保留最近 365 天）并落盘，重绘曲线
            if (idx >= m_samples.size()) {
                m_samples.resize(idx + 1);
            }
            Sample sample;
            sample.time = QDateTime::currentDateTime();
            sample.tempC = temp;
            sample.pressMPa = press;
            m_samples[idx].append(sample);
            appendSampleFile(idx, sample);
            const QDateTime cutoff = sample.time.addDays(-kRetentionDays);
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

            // 电量采样独立成行入序列并落盘
            if (idx >= m_samples.size()) {
                m_samples.resize(idx + 1);
            }
            Sample sample;
            sample.time = QDateTime::currentDateTime();
            sample.batteryPct = res.batteryPct;
            m_samples[idx].append(sample);
            appendSampleFile(idx, sample);
            const QDateTime cutoff = sample.time.addDays(-kRetentionDays);
            while (!m_samples[idx].isEmpty() && m_samples[idx].first().time < cutoff) {
                m_samples[idx].removeFirst();
            }
        }
        refreshCards();
        refreshCharts();
        break;
    }

    case QueryResult::Type::Freq: {
        const int idx = updateNodeBySrc(res.src,
                                        QStringLiteral("up=%1,%2 dn=%3,%4 Hz")
                                            .arg(res.upF0 / 10.0, 0, 'f', 1).arg(res.upF1 / 10.0, 0, 'f', 1)
                                            .arg(res.dnF0 / 10.0, 0, 'f', 1).arg(res.dnF1 / 10.0, 0, 'f', 1), 1);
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

    case QueryResult::Type::Heartbeat: {
        // 全链路心跳回执到达：底节应答逐跳上行，所有节点存活
        const int count = m_nodeCountSpin->value();
        const QDateTime now = QDateTime::currentDateTime();
        for (int i = 0; i < count; ++i) {
            WellNodeInfo node;
            node.state = 1;
            node.info = QStringLiteral("心跳存活");
            node.lastUpdate = now;
            m_wellView->setNodeInfo(i, node);
            if (i >= m_nodeLastUpdate.size()) {
                m_nodeLastUpdate.resize(i + 1);
            }
            m_nodeLastUpdate[i] = now;
        }
        refreshNodeTable();
        statusBar()->showMessage(QStringLiteral("全链路心跳正常（src=%1）").arg(res.src), 5000);
        break;
    }

    case QueryResult::Type::HeartbeatAlive:
        // 首跳中继逐跳存活确认（ALIVE 逐跳消费，井上只会收到中继1 的这一帧）
        updateNodeBySrc(res.src, QStringLiteral("逐跳存活"), 1);
        refreshNodeTable();
        break;

    case QueryResult::Type::LinkFail:
        if (res.linkNodeB == 0xFF) {
            // 扫描执行者与上游仍正常连接；0xFF 仅表示未发现新下级，不是节点地址。
            appendLog(QStringLiteral("[WARN] 节点 %1 扫频未发现或未能建立新下级")
                          .arg(res.linkNodeA));
            statusBar()->showMessage(QStringLiteral("节点 %1 扫频未发现或未能建立新下级")
                                         .arg(res.linkNodeA), 10000);
            break;
        }
        // 断点归因精确到相邻两节点：两侧均置故障
        updateNodeBySrc(res.linkNodeA, QStringLiteral("断链(向节点%1)").arg(res.linkNodeB), 2);
        updateNodeBySrc(res.linkNodeB, QStringLiteral("断链(向节点%1)").arg(res.linkNodeA), 2);
        refreshNodeTable();
        appendLog(QStringLiteral("[WARN] 链路断裂：节点 %1 与节点 %2 之间")
                      .arg(res.linkNodeA).arg(res.linkNodeB));
        statusBar()->showMessage(QStringLiteral("链路断裂：节点 %1 与节点 %2 之间")
                                     .arg(res.linkNodeA).arg(res.linkNodeB), 10000);
        break;

    case QueryResult::Type::LinkRestore:
        updateNodeBySrc(res.linkNodeA, QStringLiteral("链路恢复"), 1);
        updateNodeBySrc(res.linkNodeB, QStringLiteral("链路恢复"), 1);
        refreshNodeTable();
        statusBar()->showMessage(QStringLiteral("链路恢复：节点 %1 与节点 %2 之间")
                                     .arg(res.linkNodeA).arg(res.linkNodeB), 5000);
        break;

    case QueryResult::Type::Noise:
        if (res.noiseSwitch >= 0) {
            m_noiseLabel->setText(QStringLiteral("噪声监测: %1")
                                      .arg(res.noiseSwitch ? QStringLiteral("开") : QStringLiteral("关")));
        } else {
            m_noiseLabel->setText(QStringLiteral("rms_sq=%1 thr=%2 %3")
                                      .arg(res.noiseRmsSq).arg(res.noiseThr)
                                      .arg(res.noiseBusy ? QStringLiteral("BUSY") : QStringLiteral("QUIET")));
        }
        statusBar()->showMessage(res.message, 5000);
        break;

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

void MainWindow::refreshNodeTable()
{
    if (m_nodeTable == nullptr) {
        return;
    }
    const int count = m_nodeCountSpin->value();
    const int keepRow = m_nodeTable->currentRow();
    m_nodeTable->setRowCount(count);
    for (int i = 0; i < count; ++i) {
        const WellNodeInfo node = m_wellView->nodeInfo(i);
        const int depth = (i == 0) ? 0
                          : (i < m_nodeDepthSpins.size() ? m_nodeDepthSpins[i]->value() : 0);
        // 状态：故障 / 在线 / 休眠；从未收到过数据的节点显示横杠
        const int st = qBound(0, node.state, 2);
        QString statusText;
        QColor statusColor;
        if (st == 2) {
            statusText = QStringLiteral("故障");
            statusColor = QColor(248, 113, 113);
        } else if (st == 1) {
            statusText = QStringLiteral("在线");
            statusColor = QColor(74, 222, 128);
        } else {
            const NodeData emptyData;
            const NodeData &d = (i < m_nodeData.size()) ? m_nodeData[i] : emptyData;
            const bool everSeen = d.hasTempPress || d.hasBattery
                                || d.hasVersion || d.hasFreq;
            if (i != 0 && everSeen) {
                statusText = QStringLiteral("休眠");
                statusColor = QColor(148, 163, 184);
            } else {
                statusText = QStringLiteral("—");
                statusColor = QColor(100, 116, 139);
            }
        }
        // 状态胶囊（cell widget；透明鼠标保证行点击联动不被拦截）
        auto *pill = new QLabel(statusText);
        pill->setAlignment(Qt::AlignCenter);
        pill->setAttribute(Qt::WA_TransparentForMouseEvents);
        const QColor pillText = statusColor.lighter(120);
        pill->setStyleSheet(QStringLiteral(
            "QLabel { margin:2px 6px; background:rgba(%1,%2,%3,28);"
            " border:1px solid rgba(%1,%2,%3,90); border-radius:8px;"
            " color:rgb(%4,%5,%6); font-size:9px; font-weight:bold; }")
            .arg(statusColor.red()).arg(statusColor.green()).arg(statusColor.blue())
            .arg(pillText.red()).arg(pillText.green()).arg(pillText.blue()));
        // 分列着色：名称白粗 / 编号蓝 / 深度琥珀，一眼区分列内容
        auto *nameItem = new QTableWidgetItem(m_wellView->nodeName(i));
        nameItem->setForeground(QColor(0xf1, 0xf5, 0xf9));
        QFont nameFont = nameItem->font();
        nameFont.setBold(true);
        nameItem->setFont(nameFont);
        auto *addrItem = new QTableWidgetItem(QString::number(protoAddrOf(i, count)));
        addrItem->setForeground(QColor(0x38, 0xbd, 0xf8));
        addrItem->setTextAlignment(Qt::AlignCenter);
        auto *depthItem = new QTableWidgetItem(QStringLiteral("%1 m").arg(depth));
        depthItem->setForeground(QColor(0xfb, 0xbf, 0x24));
        depthItem->setTextAlignment(Qt::AlignCenter);
        m_nodeTable->setItem(i, 0, nameItem);
        m_nodeTable->setItem(i, 1, addrItem);
        m_nodeTable->setItem(i, 2, depthItem);
        m_nodeTable->setCellWidget(i, 3, pill);
    }
    m_nodeTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    if (keepRow >= 0 && keepRow < count) {
        m_nodeTable->selectRow(keepRow);
    }
}

void MainWindow::refreshSparkLines()
{
    QVector<double> temps;
    QVector<double> press;
    if (m_selectedNode >= 0 && m_selectedNode < m_samples.size()) {
        const QVector<Sample> &s = m_samples[m_selectedNode];
        const int n = qMin(60, static_cast<int>(s.size()));
        for (int i = static_cast<int>(s.size()) - n; i < s.size(); ++i) {
            if (s[i].tempC > kSampleNoValue / 2) {
                temps.append(convertTemp(s[i].tempC));
            }
            if (s[i].pressMPa > kSampleNoValue / 2) {
                press.append(convertPress(s[i].pressMPa));
            }
        }
    }
    m_tempSpark->setData(temps, QColor(0xfb, 0x92, 0x3c));
    m_pressSpark->setData(press, QColor(0x38, 0xbd, 0xf8));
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
    } else if (src == kProtoAddrBottom) {
        // 协议地址 49 = 井下底节
        index = count - 1;
    } else {
        // 协议地址 1~48 = 中继，索引与地址一致；超出当前节点数时收敛到末端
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
    // 节点数变化：重新告知井上链深（串口打开且接入井上时）
    if (m_serial->isOpen() && m_localAddr == 0) {
        sendLine(QStringLiteral("d %1").arg(count - 1));
    }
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
    refreshNodeTable();
}

void MainWindow::onPendingTimeoutCheck()
{
    for (int i = m_pending.size() - 1; i >= 0; --i) {
        PendingCmd &p = m_pending[i];
        const qint64 elapsed = p.timer.elapsed();

        // 心跳首跳预警：中继1 的 ALIVE 最坏约 51.6s 内应到达，无需等全链路超时
        if (p.expectType == QueryResult::Type::Heartbeat && !p.firstHopSeen
            && elapsed >= kFirstHopAliveMs) {
            p.firstHopSeen = true;   // 只预警一次
            appendLog(QStringLiteral("[WARN] 心跳首跳 ALIVE %1 s 内未到达，井上↔中继1 链路疑似断裂")
                          .arg(kFirstHopAliveMs / 1000));
        }

        if (elapsed >= p.timeoutMs) {
            appendLog(QStringLiteral("[超时] \"%1\" 等待 %2 ms 未响应，链路可能断裂，建议重发或执行心跳排查(h)")
                          .arg(p.cmd).arg(elapsed));
            statusBar()->showMessage(QStringLiteral("命令 \"%1\" 未在 %2 ms 内收到回复，可能链路断裂，建议重新发送或执行心跳排查(h)")
                                         .arg(p.cmd).arg(elapsed), 10000);
            m_pending.remove(i);
        }
    }
    refreshPendingDisplay();
}

void MainWindow::refreshPendingDisplay()
{
    if (m_pending.isEmpty()) {
        m_pendingLabel->setText(QStringLiteral("无在途命令"));
        m_pendingLabel->setStyleSheet(QStringLiteral("color:#94a3b8;"));
        m_pendingBar->setValue(0);
        return;
    }
    // 展示最近发出的一条在途命令（多条时附带在途数量）
    const PendingCmd &p = m_pending.last();
    const qint64 elapsed = p.timer.elapsed();
    const qint64 remaining = qMax<qint64>(0, p.timeoutMs - elapsed);
    const QString head = (m_pending.size() > 1)
                             ? QStringLiteral("等待回复(%1): %2").arg(m_pending.size()).arg(p.cmd)
                             : QStringLiteral("等待回复: %1").arg(p.cmd);
    m_pendingLabel->setText(QStringLiteral("%1   剩余 %2 s / 预算 %3 s")
                                .arg(head)
                                .arg(remaining / 1000.0, 0, 'f', 1)
                                .arg(p.timeoutMs / 1000.0, 0, 'f', 1));
    // 剩余不足 1/4 预算时橙色预警
    const bool urgent = (p.timeoutMs > 0 && remaining * 4 <= p.timeoutMs);
    m_pendingLabel->setStyleSheet(urgent ? QStringLiteral("color:#f59e0b; font-weight:bold;")
                                         : QStringLiteral("color:#7dd3fc;"));
    // 进度条按剩余比例递减（满=刚发出，空=超时）
    m_pendingBar->setValue(p.timeoutMs > 0
                               ? static_cast<int>(remaining * 1000 / p.timeoutMs)
                               : 0);
}

void MainWindow::onStaleCheck()
{
    // 井下节点（索引 1 起）超过 60 秒无数据则退回休眠状态
    // 井上节点（索引 0）状态由串口开关决定，不参与超时回退
    const QDateTime now = QDateTime::currentDateTime();
    const int count = qMin(m_nodeCountSpin->value(), m_nodeLastUpdate.size());
    bool changed = false;
    for (int i = 1; i < count; ++i) {
        if (!m_nodeLastUpdate[i].isValid()) {
            continue;
        }
        if (m_nodeLastUpdate[i].secsTo(now) >= kStaleSeconds) {
            m_nodeLastUpdate[i] = QDateTime();
            WellNodeInfo node;
            node.state = 0;
            m_wellView->setNodeInfo(i, node);
            changed = true;
        }
    }
    if (changed) {
        refreshNodeTable();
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

void MainWindow::onBrowseDataDir()
{
    const QString startDir = m_dataDir.isEmpty()
                                 ? QStandardPaths::writableLocation(QStandardPaths::DesktopLocation)
                                 : m_dataDir;
    const QString dir = QFileDialog::getExistingDirectory(
        this, QStringLiteral("选择数据保存目录"), startDir);
    if (dir.isEmpty()) {
        return;
    }

    // 迁移已有采样 CSV 到新目录（新目录已有同名文件则不覆盖），保证历史曲线不断档
    for (int i = 0; i < kNodeCountMax; ++i) {
        const QString oldPath = sampleFilePath(i, m_dataDir);
        const QString newPath = sampleFilePath(i, dir);
        if (QFile::exists(oldPath) && !QFile::exists(newPath)) {
            QFile::copy(oldPath, newPath);
        }
    }

    m_dataDir = dir;
    m_settings->setValue("data/saveDir", dir);
    m_dataDirEdit->setText(dir);
    loadSamples();
    refreshCharts();
    statusBar()->showMessage(QStringLiteral("数据保存目录已改为: %1").arg(dir), 5000);
}

void MainWindow::onExportData()
{
    if (m_selectedNode < 0 || m_selectedNode >= m_samples.size()
        || m_samples[m_selectedNode].isEmpty()) {
        statusBar()->showMessage(QStringLiteral("当前节点暂无采样数据，无法导出"), 4000);
        return;
    }

    const QString defaultName = QStringLiteral("节点数据_%1_%2.csv")
                                    .arg(m_wellView->nodeName(m_selectedNode))
                                    .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
    const QString path = QFileDialog::getSaveFileName(
        this, QStringLiteral("导出节点历史数据"),
        QDir::home().filePath(defaultName),
        QStringLiteral("CSV 表格 (*.csv)"));
    if (path.isEmpty()) {
        return;
    }

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        statusBar()->showMessage(QStringLiteral("导出失败，请检查路径权限"), 5000);
        return;
    }
    // UTF-8 带 BOM + 中文表头：Excel 直接打开不乱码
    writeSampleHeader(file);
    QTextStream out(&file);
    for (const Sample &s : m_samples[m_selectedNode]) {
        out << formatSampleRow(s) << '\n';
    }
    statusBar()->showMessage(QStringLiteral("数据已导出: %1").arg(path), 6000);
}

void MainWindow::appendLog(const QString &text)
{
    m_log->appendPlainText(text);
}