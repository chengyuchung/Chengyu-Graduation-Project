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
    int addr = 0;            // 节点地址（1 基）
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
 * 节点颜色表示状态：灰=未知、绿=在线、红=告警。
 */
class WellboreView : public QWidget
{
    Q_OBJECT
public:
    explicit WellboreView(QWidget *parent = nullptr);

public slots:
    /** 设置节点总数（含井上/井下节点，范围 2~14） */
    void setNodeCount(int count);
    /** 设置井深（米），用于深度标尺刻度与井下节点默认位置 */
    void setTotalDepth(int meters);
    /** 设置指定索引节点的深度（米）；索引 0 为井上节点（深度恒为 0） */
    void setNodeDepth(int index, int meters);
    /** 更新指定位置节点的信息（索引 0 = 井上节点） */
    void setNodeInfo(int index, const WellNodeInfo &info);

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    /** 节点显示名称：井上节点 / 中继N / 井下节点 */
    QString nodeName(int index) const;

    int m_nodeCount = 2;
    int m_totalDepth = 1000;
    QVector<WellNodeInfo> m_nodes;
    QVector<int> m_nodeDepths;   // 各节点深度（米），索引 0 恒为 0
};

#endif // WELLBOREVIEW_H