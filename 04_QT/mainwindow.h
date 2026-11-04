#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QDateTime>
#include <QVector>

#include "protocolparser.h"

class SerialManager;
class WellboreView;

QT_BEGIN_NAMESPACE
class QComboBox;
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
    void onSendHelp();
    void onSendSetId();
    void onLineReceived(const QString &line);
    void onNodeCountChanged(int count);
    void onDepthChanged(int meters);
    void onNodeDepthChanged();
    void onStaleCheck();
    void onExportChart();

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
    void sendLine(const QString &cmd);
    void appendLog(const QString &text);
    /** 按回显源地址更新井筒示意图节点（src=0 时兼容旧固件，落到井下末端节点） */
    void updateNodeBySrc(quint8 src, const QString &info, int state);
    /** 按当前节点数重建各节点深度编辑行 */
    void rebuildDepthEditors();
    /** 按当前采样数据/单位/坐标设置重绘温压两张曲线 */
    void refreshCharts();
    double convertTemp(double celsius) const;
    double convertPress(double mpa) const;

    SerialManager *m_serial = nullptr;
    QTabWidget *m_tabs = nullptr;

    // 井筒示意图
    WellboreView *m_wellView = nullptr;
    QSpinBox *m_nodeCountSpin = nullptr;
    QSpinBox *m_depthSpin = nullptr;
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
    QPushButton *m_btnHelp = nullptr;
    QSpinBox *m_addrSpin = nullptr;
    QPushButton *m_btnSetId = nullptr;

    // 数据卡片
    QLabel *m_swLabel = nullptr;
    QLabel *m_hwLabel = nullptr;
    QLabel *m_tempLabel = nullptr;
    QLabel *m_pressLabel = nullptr;
    QLabel *m_batteryLabel = nullptr;
    QProgressBar *m_batteryBar = nullptr;

    // 日志
    QPlainTextEdit *m_log = nullptr;

    // 曲线（温度/压力分离双图）
    QChart *m_tempChart = nullptr;
    QChart *m_pressChart = nullptr;
    QChartView *m_tempView = nullptr;
    QChartView *m_pressView = nullptr;
    QLineSeries *m_tempSeries = nullptr;
    QLineSeries *m_pressSeries = nullptr;
    QScatterSeries *m_tempScatter = nullptr;
    QScatterSeries *m_pressScatter = nullptr;
    QDateTimeAxis *m_axisXTemp = nullptr;
    QDateTimeAxis *m_axisXPress = nullptr;
    QValueAxis *m_axisYTemp = nullptr;
    QValueAxis *m_axisYPress = nullptr;

    // 曲线设置
    QLabel *m_dateLabel = nullptr;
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

    // 采样数据（曲线重绘与导出用，保留最近 24 小时）
    struct Sample {
        QDateTime time;
        double tempC = 0.0;     // 原始温度 ℃
        double pressMPa = 0.0;  // 原始压力 MPa
    };
    QVector<Sample> m_samples;

    // 各节点最近一次数据时间（索引与示意图一致，用于超时回退）
    QVector<QDateTime> m_nodeLastUpdate;

    QSettings *m_settings = nullptr;
};

#endif // MAINWINDOW_H