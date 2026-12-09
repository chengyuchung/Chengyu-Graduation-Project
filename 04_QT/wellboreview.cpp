#include "wellboreview.h"

#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QMouseEvent>
#include <QFont>
#include <QPen>
#include <QBrush>
#include <QColor>
#include <QLinearGradient>
#include <QRadialGradient>
#include <QtMath>

namespace {
/** 按协议地址表换算节点显示地址：索引0=井上(0)、末端=井下底节(49)、其余=中继(索引) */
int protoAddr(int index, int nodeCount)
{
    if (index == 0) {
        return 0;
    }
    if (index == nodeCount - 1) {
        return 49;
    }
    return index;
}
} // namespace

WellboreView::WellboreView(QWidget *parent)
    : QWidget(parent)
{
    setMinimumSize(320, 460);
    setMouseTracking(true);
    m_nodes.resize(m_nodeCount);
    m_nodeDepths.resize(m_nodeCount);
    m_nodeRects.resize(m_nodeCount);
    for (int i = 0; i < m_nodeCount; ++i) {
        m_nodes[i].addr = protoAddr(i, m_nodeCount);
        m_nodeDepths[i] = (i == 0) ? 0 : m_totalDepth;
    }
}

void WellboreView::setNodeCount(int count)
{
    count = qBound(2, count, 50);
    if (count == m_nodeCount) {
        return;
    }
    m_nodeCount = count;
    m_nodes.resize(count);
    m_nodeDepths.resize(count);
    m_nodeRects.resize(count);
    if (m_selectedIndex >= count) {
        m_selectedIndex = count - 1;
    }
    for (int i = 0; i < count; ++i) {
        m_nodes[i].addr = protoAddr(i, count);
        if (i == 0) {
            m_nodeDepths[i] = 0;
        } else if (m_nodeDepths[i] <= 0) {
            // 新增节点默认均匀分布
            m_nodeDepths[i] = m_totalDepth * i / (count - 1);
        }
    }
    update();
}

void WellboreView::setTotalDepth(int meters)
{
    m_totalDepth = qMax(10, meters);
    // 井深变化时，未手动设置过的井下末端节点跟随井深
    if (m_nodeCount >= 2 && m_nodeDepths[m_nodeCount - 1] > m_totalDepth) {
        m_nodeDepths[m_nodeCount - 1] = m_totalDepth;
    }
    update();
}

void WellboreView::setNodeDepth(int index, int meters)
{
    if (index <= 0 || index >= m_nodeDepths.size()) {
        return;   // 井上节点深度恒为 0
    }
    m_nodeDepths[index] = qBound(0, meters, m_totalDepth);
    update();
}

void WellboreView::setNodeInfo(int index, const WellNodeInfo &info)
{
    if (index < 0 || index >= m_nodes.size()) {
        return;
    }
    m_nodes[index] = info;
    m_nodes[index].addr = protoAddr(index, m_nodeCount);
    update();
}

void WellboreView::setSelectedIndex(int index)
{
    if (index < -1 || index >= m_nodeCount) {
        return;
    }
    if (index == m_selectedIndex) {
        return;
    }
    m_selectedIndex = index;
    update();
}

int WellboreView::nodeHitIndex(const QPoint &pos) const
{
    for (int i = 0; i < m_nodeRects.size(); ++i) {
        if (m_nodeRects[i].contains(pos)) {
            return i;
        }
    }
    return -1;
}

void WellboreView::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        const int idx = nodeHitIndex(event->pos());
        if (idx >= 0) {
            emit nodeClicked(idx);
            return;
        }
    }
    QWidget::mousePressEvent(event);
}

void WellboreView::mouseMoveEvent(QMouseEvent *event)
{
    // 悬停节点时显示手型光标，提示可点击
    setCursor(nodeHitIndex(event->pos()) >= 0 ? Qt::PointingHandCursor : Qt::ArrowCursor);
    QWidget::mouseMoveEvent(event);
}

QString WellboreView::nodeName(int index) const
{
    if (index == 0) {
        return QStringLiteral("井上节点");
    }
    if (index == m_nodeCount - 1) {
        return QStringLiteral("井下节点");
    }
    return QStringLiteral("中继%1").arg(index);
}

void WellboreView::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);

    const int w = width();
    const int h = height();

    // ---- 背景：冷调深色竖渐变（无网格/地层/井架等工程图画）----
    QLinearGradient bg(0, 0, 0, h);
    bg.setColorAt(0.0, QColor(0x0b, 0x12, 0x20));
    bg.setColorAt(1.0, QColor(0x0a, 0x0f, 0x1e));
    p.setPen(Qt::NoPen);
    p.setBrush(bg);
    p.drawRect(rect());

    const int spineX = 72;
    const int topY = 40;
    const int botY = h - 28;
    const int span = qMax(1, botY - topY);

    // ---- 深度刻度（左）：主刻度数字 + 细副刻度 ----
    QFont scaleFont = font();
    scaleFont.setPointSize(9);
    p.setFont(scaleFont);
    const int rulerX = 56;
    p.setPen(QPen(QColor(0x1e, 0x29, 0x3b), 1));
    p.drawLine(rulerX, topY, rulerX, botY);
    const int segments = 20;   // 5 个主间隔，每间隔 4 小格
    for (int i = 0; i <= segments; ++i) {
        const int y = topY + span * i / segments;
        const bool major = (i % 4 == 0);
        p.setPen(QPen(major ? QColor(0x64, 0x74, 0x8b) : QColor(0x1e, 0x29, 0x3b), 1));
        p.drawLine(rulerX - (major ? 6 : 3), y, rulerX, y);
        if (major) {
            p.setPen(QColor(0x64, 0x74, 0x8b));
            const QString txt = QStringLiteral("%1 m").arg(m_totalDepth * i / segments);
            p.drawText(QRect(2, y - 8, rulerX - 10, 16),
                       Qt::AlignRight | Qt::AlignVCenter, txt);
        }
    }

    // ---- 井筒脊柱：细渐变竖线 ----
    QLinearGradient spine(spineX, topY, spineX, botY);
    spine.setColorAt(0.0, QColor(0x1e, 0x3a, 0x5f));
    spine.setColorAt(0.5, QColor(0x38, 0xbd, 0xf8));
    spine.setColorAt(1.0, QColor(0x1e, 0x3a, 0x5f));
    p.setPen(Qt::NoPen);
    p.setBrush(spine);
    p.drawRoundedRect(QRect(spineX - 1, topY, 3, span), 1.5, 1.5);

    // ---- 节点行：发光状态点 + 名称/地址 + 状态胶囊 ----
    const QColor stateColors[3] = {
        QColor(148, 163, 184),   // 休眠 灰蓝
        QColor(74, 222, 128),    // 在线 绿
        QColor(248, 113, 113)    // 告警 红
    };
    const QString stateText[3] = {
        QStringLiteral("休眠"), QStringLiteral("在线"), QStringLiteral("告警")
    };

    QFont nameFont = font();
    nameFont.setPointSize(12);
    nameFont.setBold(true);
    QFont pillFont = font();
    pillFont.setPointSize(9);
    pillFont.setBold(true);

    auto drawRow = [&](int index) {
        const int depth = (index == 0) ? 0 : qBound(0, m_nodeDepths[index], m_totalDepth);
        const int y = topY + span * depth / m_totalDepth;
        const WellNodeInfo &node = m_nodes[index];
        const int st = qBound(0, node.state, 2);
        const QColor c = stateColors[st];
        const bool selected = (index == m_selectedIndex);

        // 选中：整行淡蓝底 + 左强调条
        if (selected) {
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(56, 189, 248, 18));
            p.drawRoundedRect(QRect(8, y - 14, w - 16, 28), 6, 6);
            p.setBrush(QColor(0x38, 0xbd, 0xf8));
            p.drawRoundedRect(QRect(8, y - 14, 3, 28), 1.5, 1.5);
        }

        // 状态圆点：径向光晕 + 亮核；选中加外环（半径收紧，密集节点不糊）
        QRadialGradient glow(spineX, y, 7);
        glow.setColorAt(0.0, QColor(c.red(), c.green(), c.blue(), 90));
        glow.setColorAt(1.0, QColor(c.red(), c.green(), c.blue(), 0));
        p.setPen(Qt::NoPen);
        p.setBrush(glow);
        p.drawEllipse(QPoint(spineX, y), 7, 7);
        if (selected) {
            p.setPen(QPen(QColor(0x38, 0xbd, 0xf8), 1.5));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(QPoint(spineX, y), 6, 6);
        }
        p.setPen(Qt::NoPen);
        p.setBrush(c.lighter(130));
        p.drawEllipse(QPoint(spineX, y), 4, 4);

        // 仅井上/井下端点显示名称+状态胶囊；中继只留状态点，避免 50 节点文字重叠
        if (index == 0 || index == m_nodeCount - 1) {
            p.setPen(QPen(QColor(0x33, 0x44, 0x5f), 1));
            p.drawLine(spineX + 2, y, 96, y);
            p.setFont(nameFont);
            p.setPen(QColor(0xf1, 0xf5, 0xf9));
            p.drawText(QRect(100, y - 8, w - 100 - 78, 16),
                       Qt::AlignLeft | Qt::AlignVCenter, nodeName(index));
            p.setFont(pillFont);
            const QString stTxt = stateText[st];
            const int pw = p.fontMetrics().horizontalAdvance(stTxt) + 16;
            const QRect pill(w - 12 - pw, y - 8, pw, 16);
            p.setBrush(QColor(c.red(), c.green(), c.blue(), 28));
            p.setPen(QPen(QColor(c.red(), c.green(), c.blue(), 90), 1));
            p.drawRoundedRect(pill, 8, 8);
            p.setPen(c.lighter(120));
            p.drawText(pill, Qt::AlignCenter, stTxt);
        }

        // 整行命中区
        m_nodeRects[index] = QRect(8, y - 14, w - 16, 28);
    };

    for (int i = 0; i < m_nodeCount; ++i) {
        drawRow(i);
    }
}