#ifndef WELLBOREVIEW_H
#define WELLBOREVIEW_H

#include <QWidget>
#include <QVector>
#include <QString>
#include <QDateTime>

/**
 * @brief 井筒示意图上单个节点的显示信息
 */
struct WellNodeInfo
{
    int addr = 0;            // 节点协议地址（0=井上，49=井下底节，1~48=中继）
    int state = 0;           // 0=未知 1=在线 2=告警
    QString info;            // 附加信息（温压/电量等）
    QDateTime lastUpdate;    // 最近一次数据时间
};

/**
 * @brief 油管/井筒剖面示意图控件
 *
 * @details
 * 自上而下绘制井架、地面、套管与油管剖面、深度标尺，
 * 并把各节点按用户配置的深度布置在油管对应位置上：
 *   - 索引 0 为井上节点（画在井口旁）
 *   - 中间索引为中继节点（中继1、中继2...）
 *   - 最后一个索引为井下节点（画在配置的井深处）
 * 节点颜色表示状态：灰蓝=休眠、绿=在线、红=故障。
 */
class WellboreView : public QWidget
{
    Q_OBJECT
public:
    explicit WellboreView(QWidget *parent = nullptr);

    /** 节点显示名称：井上节点 / 中继N / 井下节点 */
    QString nodeName(int index) const;

    /** 读取指定节点显示信息（主窗口节点信息表用） */
    WellNodeInfo nodeInfo(int index) const { return m_nodes.value(index); }

public slots:
    /** 设置节点总数（含井上/井下节点，范围 2~50） */
    void setNodeCount(int count);
    /** 设置井深（米），用于深度标尺刻度与井下节点默认位置 */
    void setTotalDepth(int meters);
    /** 设置指定索引节点的深度（米）；索引 0 为井上节点（深度恒为 0） */
    void setNodeDepth(int index, int meters);
    /** 更新指定位置节点的信息（索引 0 = 井上节点） */
    void setNodeInfo(int index, const WellNodeInfo &info);
    /** 设置当前选中节点索引（-1 = 无选中），选中节点绘制高亮环 */
    void setSelectedIndex(int index);

signals:
    /** 鼠标点击某个节点时发出（参数为节点索引） */
    void nodeClicked(int index);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;

private:
    /** 命中检测：返回点击位置所在节点索引，未命中返回 -1 */
    int nodeHitIndex(const QPoint &pos) const;

    int m_nodeCount = 2;
    int m_totalDepth = 1000;
    int m_selectedIndex = -1;
    QVector<WellNodeInfo> m_nodes;
    QVector<int> m_nodeDepths;   // 各节点深度（米），索引 0 恒为 0
    QVector<QRect> m_nodeRects;  // 各节点点击命中区域（paintEvent 中更新）
};

#endif // WELLBOREVIEW_H