#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QDateTime>
#include <QVector>
#include <QElapsedTimer>

#include "protocolparser.h"

/** 采样字段无值哨兵（温压与电量分时到达，按字段过滤绘图） */
constexpr double kSampleNoValue = -1e9;

class SerialManager;
class WellboreView;
class SparkLine;

QT_BEGIN_NAMESPACE
class QComboBox;
class QTableWidget;
class QPushButton;
class QSpinBox;
class QLabel;
class QProgressBar;
class QPlainTextEdit;
class QSettings;
class QCloseEvent;
class QSplitter;
class QTimer;
class QVBoxLayout;
class QTabWidget;
class QCheckBox;
class QDoubleSpinBox;
class QLineEdit;
class QDateTimeAxis;
class QChart;
class QChartView;
class QLineSeries;
class QScatterSeries;
class QValueAxis;
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

protected:
    void closeEvent(QCloseEvent *event) override;

private slots:
    void onRefreshPorts();
    void onToggleOpen();
    void onSendVersion();
    void onSendTempPress();
    void onSendBattery();
    void onSendFreq();
    void onSendScan();
    void onSendHeartbeat();
    void onSendHelp();
    void onSendSetId();
    void onSendNoise();
    void onLineReceived(const QString &line);
    void onNodeCountChanged(int count);
    void onDepthChanged(int meters);
    void onNodeDepthChanged();
    void onStaleCheck();
    void onPendingTimeoutCheck();
    void onExportChart();
    /** 导出选中节点历史采样为 CSV（Excel 可直接打开） */
    void onExportData();
    /** 选择数据保存目录（指定后所有采样自动写入该目录） */
    void onBrowseDataDir();
    /** 示意图/下拉框选中节点变化：刷新卡片与曲线 */
    void onNodeSelected(int index);

private:
    void buildUi();
    QWidget *buildMonitorPage();   // 页1：井筒示意图 + 实时数据卡片
    QWidget *buildChartPage();     // 页2：温压曲线
    QWidget *buildCommandPage();   // 页3：命令控制 + 原始日志
    QWidget *buildSettingsPage();  // 页4：节点数/井筒总长/各节点深度
    void buildChart();
    void refreshPorts();
    void applySettings();
    void saveSettings();
    void handleResult(const QueryResult &res);
    /** 发送命令；expectType 非 Unknown 时登记待回复凭据（超时扫描/RTT 结算用） */
    void sendLine(const QString &cmd,
                  QueryResult::Type expectType = QueryResult::Type::Unknown,
                  quint8 expectSrc = 0xFF);
    /** 按回显类型/来源结算在途凭据（心跳首跳 ALIVE 标记、断链清凭据、匹配算 RTT） */
    void settlePending(const QueryResult &res);
    /** 动态超时阈值（按接入点/跳数，与固件定时参数对齐，见设计方案 §4.7） */
    int timeoutForCmd(QueryResult::Type type, quint8 src) const;
    /** 协议地址 → 链上位置（0=井上，49=底节取节点数-1，中继地址即位置） */
    int chainPosOf(int addr) const;
    /** 按本地接入点刷新可用命令（h/s 仅井上）与顶栏连接标签 */
    void refreshLocalAccessUi();
    /** 刷新在途命令倒计时显示（最近一条凭据的剩余/预算与进度条） */
    void refreshPendingDisplay();
    void appendLog(const QString &text);
    /** 按回显源地址更新井筒示意图节点（src=0 时兼容旧固件，落到井下末端节点）
     *  @return 映射后的节点索引 */
    int updateNodeBySrc(quint8 src, const QString &info, int state);
    /** 刷新节点信息表（名称/编号/深度/状态） */
    void refreshNodeTable();
    /** 刷新温度/压力卡片迷你火花线 */
    void refreshSparkLines();
    /** 按当前节点数重建各节点深度编辑行 */
    void rebuildDepthEditors();
    /** 按当前节点数重建 监控页/曲线页 节点选择下拉框与命令页查询目标下拉框 */
    void rebuildNodeCombos();
    /** 按选中节点刷新实时监控卡片 */
    void refreshCards();
    /** 按当前采样数据/单位/坐标设置重绘温压两张曲线 */
    void refreshCharts();
    double convertTempUnit(double celsius, int unitIdx) const;
    double convertPressUnit(double mpa, int unitIdx) const;
    /** 频点按当前频点单位格式化（输入 0.1Hz 单位 deciHz；显示 Hz / kHz） */
    QString formatFreq(quint16 dhz) const;
    double convertTemp(double celsius) const;
    double convertPress(double mpa) const;

    SerialManager *m_serial = nullptr;
    QTabWidget *m_tabs = nullptr;

    // 井筒示意图
    WellboreView *m_wellView = nullptr;
    QTableWidget *m_nodeTable = nullptr;   // 节点信息表（名称/编号/深度/状态）
    QLabel *m_linkStateLabel = nullptr;    // 顶栏连接状态（绿点已连接/灰点未连接）
    QSpinBox *m_nodeCountSpin = nullptr;
    QSpinBox *m_depthSpin = nullptr;
    QSpinBox *m_localAddrSpin = nullptr;   // 本地接入节点地址（串口所接节点）
    int m_localAddr = 0;                   // 本地接入节点协议地址（0=井上）
    QLineEdit *m_dataDirEdit = nullptr;      // 数据保存目录显示（只读）
    QPushButton *m_dataDirBtn = nullptr;     // 浏览选择目录
    QTimer *m_staleTimer = nullptr;
    QVBoxLayout *m_nodeDepthLayout = nullptr;      // 节点深度编辑行容器
    QVector<QSpinBox *> m_nodeDepthSpins;          // 各节点深度编辑器（索引 0 为井上，禁用）

    // 串口区
    QComboBox *m_portCombo = nullptr;
    QComboBox *m_baudCombo = nullptr;
    QPushButton *m_refreshBtn = nullptr;
    QPushButton *m_openBtn = nullptr;

    // 命令按钮
    QPushButton *m_btnVersion = nullptr;
    QPushButton *m_btnTempPress = nullptr;
    QPushButton *m_btnBattery = nullptr;
    QPushButton *m_btnFreq = nullptr;
    QPushButton *m_btnScan = nullptr;
    QPushButton *m_btnHeartbeat = nullptr;
    QPushButton *m_btnHelp = nullptr;
    QPushButton *m_btnNoise = nullptr;    // 噪声监测开关 (n)
    QSpinBox *m_addrSpin = nullptr;
    QComboBox *m_targetCombo = nullptr;   // 查询目标节点（井下底节49/中继1~48）
    QPushButton *m_btnSetId = nullptr;
    QLabel *m_noiseLabel = nullptr;       // 噪声监测状态/采样显示
    QLabel *m_pendingLabel = nullptr;     // 在途命令倒计时文本（剩余/预算）
    QProgressBar *m_pendingBar = nullptr; // 在途命令超时进度条（剩余比例递减）

    // 数据卡片
    SparkLine *m_tempSpark = nullptr;          // 温度卡片迷你火花线
    SparkLine *m_pressSpark = nullptr;         // 压力卡片迷你火花线
    QComboBox *m_monitorNodeCombo = nullptr;   // 监控页展示节点选择
    QComboBox *m_tempUnitMonitorCombo = nullptr;   // 监控页温度单位
    QComboBox *m_pressUnitMonitorCombo = nullptr;  // 监控页压力单位
    QComboBox *m_freqUnitMonitorCombo = nullptr;   // 监控页频点单位 Hz/kHz
    QLabel *m_swLabel = nullptr;
    QLabel *m_hwLabel = nullptr;
    QLabel *m_tempLabel = nullptr;
    QLabel *m_pressLabel = nullptr;
    QLabel *m_batteryLabel = nullptr;
    QProgressBar *m_batteryBar = nullptr;
    QLabel *m_upFreqLabel = nullptr;    // 上行频对 f0/f1
    QLabel *m_dnFreqLabel = nullptr;    // 下行频对 f0/f1

    // 日志
    QPlainTextEdit *m_log = nullptr;

    // 曲线（温度/压力/电量分离三图）
    QChart *m_tempChart = nullptr;
    QChart *m_pressChart = nullptr;
    QChart *m_battChart = nullptr;
    QChartView *m_tempView = nullptr;
    QChartView *m_pressView = nullptr;
    QChartView *m_battView = nullptr;
    QLineSeries *m_tempSeries = nullptr;
    QLineSeries *m_pressSeries = nullptr;
    QLineSeries *m_battSeries = nullptr;
    QScatterSeries *m_tempScatter = nullptr;
    QScatterSeries *m_pressScatter = nullptr;
    QScatterSeries *m_battScatter = nullptr;
    QDateTimeAxis *m_axisXTemp = nullptr;
    QDateTimeAxis *m_axisXPress = nullptr;
    QDateTimeAxis *m_axisXBatt = nullptr;
    QValueAxis *m_axisYTemp = nullptr;
    QValueAxis *m_axisYPress = nullptr;
    QValueAxis *m_axisYBatt = nullptr;

    // 曲线设置
    QLabel *m_dateLabel = nullptr;
    QComboBox *m_chartNodeCombo = nullptr;   // 曲线页展示节点选择
    QComboBox *m_xWindowCombo = nullptr;
    QComboBox *m_tempUnitCombo = nullptr;
    QComboBox *m_pressUnitCombo = nullptr;
    QCheckBox *m_tempAutoY = nullptr;
    QCheckBox *m_pressAutoY = nullptr;
    QDoubleSpinBox *m_tempYMin = nullptr;
    QDoubleSpinBox *m_tempYMax = nullptr;
    QDoubleSpinBox *m_pressYMin = nullptr;
    QDoubleSpinBox *m_pressYMax = nullptr;
    QPushButton *m_exportBtn = nullptr;
    QPushButton *m_exportDataBtn = nullptr;

    // 采样数据（曲线重绘与导出用，磁盘持久化保留最近 365 天）
    struct Sample {
        QDateTime time;
        double tempC = kSampleNoValue;      // 原始温度 ℃（无值=哨兵）
        double pressMPa = kSampleNoValue;   // 原始压力 MPa（无值=哨兵）
        double batteryPct = kSampleNoValue; // 电量 %（无值=哨兵）
    };
    QVector<QVector<Sample>> m_samples;   // 外层索引 = 节点索引（与示意图一致）

    /** 采样数据保存目录（空 = 默认桌面/油井采样数据） */
    QString m_dataDir;

    /** 从磁盘载入历史采样（按节点 CSV），并裁剪超过保留期的数据 */
    void loadSamples();
    /** 单条采样追加写入节点 CSV */
    void appendSampleFile(int nodeIndex, const Sample &sample);
    /** 采样行序列化：可读时间 + 原始单位（温压3位小数/电量整数），无值字段空串 */
    QString formatSampleRow(const Sample &s) const;

    // 各节点最近一次查询数据（卡片展示用）
    struct NodeData {
        bool hasTempPress = false;
        bool hasBattery = false;
        bool hasVersion = false;
        bool hasFreq = false;
        double tempC = 0.0;
        double pressMPa = 0.0;
        quint8 batteryPct = 0;
        quint32 sw = 0;
        quint32 hw = 0;
        quint16 upF0 = 0;   // 上行频对（0.1Hz 单位 deciHz，0=未锁定）
        quint16 upF1 = 0;
        quint16 dnF0 = 0;   // 下行频对（0.1Hz 单位 deciHz，0=未锁定）
        quint16 dnF1 = 0;
    };
    QVector<NodeData> m_nodeData;
    int m_selectedNode = -1;   // 当前选中展示节点索引（-1 = 未选中）

    // 各节点最近一次数据时间（索引与示意图一致，用于超时回退）
    QVector<QDateTime> m_nodeLastUpdate;

    QSettings *m_settings = nullptr;

    // 待回复凭据队列：发出命令即登记，收到匹配回复结算 RTT，超时未回告警
    struct PendingCmd {
        QString cmd;                    // 原命令文本（日志用）
        QueryResult::Type expectType;   // 期望回复类型
        quint8 expectSrc = 0xFF;        // 期望来源地址（0xFF = 不按 src 匹配）
        QElapsedTimer timer;            // 自发送时刻计时
        int timeoutMs = 0;              // 动态超时阈值（按跳数）
        bool firstHopSeen = false;      // 心跳专用：是否已收到首跳 ALIVE（首跳预警只报一次）
    };
    QVector<PendingCmd> m_pending;
    QTimer *m_pendingTimer = nullptr;   // 凭据超时扫描定时器
};

#endif // MAINWINDOW_H