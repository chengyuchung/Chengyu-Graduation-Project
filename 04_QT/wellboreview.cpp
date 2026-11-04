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
/** 按协议地址表换算节点显示地址：索引0=井上(0)、末端=井下(14)、其余=中继(索引) */
int protoAddr(int index, int nodeCount)
{
    if (index == 0) {
        return 0;
    }
    if (index == nodeCount - 1) {
        return 14;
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
    count = qBound(2, count, 14);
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

    // ---- 背景：天空渐变 ----
    const int groundY = 96;
    QLinearGradient skyGrad(0, 0, 0, groundY);
    skyGrad.setColorAt(0.0, QColor(214, 234, 248));
    skyGrad.setColorAt(1.0, QColor(240, 248, 252));
    p.fillRect(0, 0, w, groundY, skyGrad);

    const int leftMargin = 58;
    const int rightMargin = 16;
    const int derrickTop = 14;
    const int wellBottom = h - 26;
    const int centerX = leftMargin + (w - leftMargin - rightMargin) * 4 / 10;
    const int depthSpan = wellBottom - groundY;

    // ---- 地下地层：按深度分段着不同颜色 ----
    const struct {
        double from;    // 起始深度比例
        double to;      // 结束深度比例
        QColor color;
        QString name;
    } strata[] = {
        {0.00, 0.15, QColor(224, 208, 168), QStringLiteral("表土层")},
        {0.15, 0.35, QColor(206, 178, 128), QStringLiteral("砂岩层")},
        {0.35, 0.55, QColor(176, 186, 158), QStringLiteral("泥岩层")},
        {0.55, 0.78, QColor(158, 172, 190), QStringLiteral("灰岩层")},
        {0.78, 1.00, QColor(140, 132, 120), QStringLiteral("基岩层")},
    };
    p.setPen(Qt::NoPen);
    for (const auto &st : strata) {
        const int y0 = groundY + static_cast<int>(depthSpan * st.from);
        const int y1 = groundY + static_cast<int>(depthSpan * st.to);
        p.fillRect(0, y0, w, y1 - y0, st.color);
    }
    // 地层界面虚线 + 层名
    QFont stratumFont = font();
    stratumFont.setPointSize(8);
    for (const auto &st : strata) {
        const int y0 = groundY + static_cast<int>(depthSpan * st.from);
        const int y1 = groundY + static_cast<int>(depthSpan * st.to);
        if (st.from > 0.0) {
            p.setPen(QPen(QColor(120, 105, 80, 160), 1, Qt::DashLine));
            p.drawLine(6, y0, w - 6, y0);
        }
        p.setPen(QColor(90, 78, 60));
        p.setFont(stratumFont);
        p.drawText(leftMargin + 6, y0, 60, y1 - y0,
                   Qt::AlignLeft | Qt::AlignVCenter, st.name);
    }
    p.setPen(Qt::NoPen);

    // ---- 井架 ----
    QPen derrickPen(QColor(70, 84, 96), 3);
    derrickPen.setCapStyle(Qt::RoundCap);
    p.setPen(derrickPen);
    p.drawLine(centerX - 36, groundY, centerX, derrickTop);
    p.drawLine(centerX + 36, groundY, centerX, derrickTop);
    QPen crossPen(QColor(70, 84, 96), 2);
    p.setPen(crossPen);
    p.drawLine(centerX - 26, groundY - 28, centerX + 26, groundY - 28);
    p.drawLine(centerX - 17, groundY - 56, centerX + 17, groundY - 56);
    // 天车
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(70, 84, 96));
    p.drawEllipse(centerX - 5, derrickTop - 5, 10, 10);

    // ---- 地面线 ----
    QPen groundPen(QColor(90, 74, 52), 3);
    p.setPen(groundPen);
    p.drawLine(6, groundY, w - 6, groundY);
    // 草丛点缀
    QPen grassPen(QColor(110, 160, 90), 2);
    p.setPen(grassPen);
    for (int x = 16; x < w - 16; x += 34) {
        if (qAbs(x - centerX) < 44) {
            continue;   // 井口附近不画
        }
        p.drawLine(x, groundY - 1, x - 3, groundY - 7);
        p.drawLine(x, groundY - 1, x + 3, groundY - 7);
    }

    // ---- 套管（外层） ----
    const int casingW = 46;
    QLinearGradient casingGrad(centerX - casingW / 2, 0, centerX + casingW / 2, 0);
    casingGrad.setColorAt(0.0, QColor(168, 178, 188));
    casingGrad.setColorAt(0.5, QColor(222, 228, 234));
    casingGrad.setColorAt(1.0, QColor(150, 160, 170));
    p.setPen(QPen(QColor(110, 120, 130), 1));
    p.setBrush(casingGrad);
    p.drawRect(centerX - casingW / 2, groundY, casingW, wellBottom - groundY);

    // ---- 油管（内层） ----
    const int tubingW = 20;
    QLinearGradient tubingGrad(centerX - tubingW / 2, 0, centerX + tubingW / 2, 0);
    tubingGrad.setColorAt(0.0, QColor(120, 134, 148));
    tubingGrad.setColorAt(0.5, QColor(186, 198, 210));
    tubingGrad.setColorAt(1.0, QColor(104, 118, 132));
    p.setPen(QPen(QColor(90, 102, 114), 1));
    p.setBrush(tubingGrad);
    p.drawRect(centerX - tubingW / 2, groundY, tubingW, wellBottom - groundY);

    // ---- 井底 ----
    p.setPen(QPen(QColor(90, 74, 52), 3));
    p.drawLine(centerX - casingW / 2 - 8, wellBottom, centerX + casingW / 2 + 8, wellBottom);

    // ---- 深度标尺 ----
    p.setPen(QColor(80, 80, 80));
    QFont scaleFont = font();
    scaleFont.setPointSize(8);
    p.setFont(scaleFont);
    const int rulerX = leftMargin - 8;
    p.drawLine(rulerX, groundY, rulerX, wellBottom);
    const int tickCount = 5;
    for (int i = 0; i <= tickCount; ++i) {
        const int y = groundY + (wellBottom - groundY) * i / tickCount;
        p.drawLine(rulerX - 4, y, rulerX, y);
        const int depth = m_totalDepth * i / tickCount;
        p.drawText(2, y - 8, rulerX - 8, 16,
                   Qt::AlignRight | Qt::AlignVCenter,
                   QStringLiteral("%1m").arg(depth));
    }

    // ---- 节点绘制 ----
    const QColor stateColors[3] = {
        QColor(158, 164, 170),   // 未知 灰
        QColor(67, 160, 71),     // 在线 绿
        QColor(229, 57, 53)      // 告警 红
    };

    QFont nodeFont = font();
    nodeFont.setPointSize(9);
    nodeFont.setBold(true);
    QFont nameFont = font();
    nameFont.setPointSize(9);
    nameFont.setBold(true);
    QFont infoFont = font();
    infoFont.setPointSize(8);

    auto drawNode = [&](int index, int x, int y) {
        const WellNodeInfo &node = m_nodes[index];
        const QColor c = stateColors[qBound(0, node.state, 2)];

        // 记录点击命中区域（节点圆 + 右侧名称/信息文本）
        m_nodeRects[index] = QRect(x - 16, y - 16, 200, 36);

        // 选中高亮环
        if (index == m_selectedIndex) {
            p.setPen(QPen(QColor(255, 167, 38), 3));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(x - 17, y - 17, 34, 34);
        }

        // 节点与油管连接虚线
        p.setPen(QPen(c.darker(110), 1, Qt::DashLine));
        p.drawLine(centerX + casingW / 2 + 2, y, x - 15, y);

        // 光晕
        QRadialGradient halo(x, y, 20);
        halo.setColorAt(0.0, QColor(c.red(), c.green(), c.blue(), 70));
        halo.setColorAt(1.0, QColor(c.red(), c.green(), c.blue(), 0));
        p.setPen(Qt::NoPen);
        p.setBrush(halo);
        p.drawEllipse(x - 20, y - 20, 40, 40);

        // 节点圆（带高光）
        QRadialGradient bodyGrad(x - 4, y - 4, 26);
        bodyGrad.setColorAt(0.0, c.lighter(135));
        bodyGrad.setColorAt(1.0, c);
        p.setBrush(bodyGrad);
        p.setPen(QPen(c.darker(140), 2));
        p.drawEllipse(x - 12, y - 12, 24, 24);

        // 地址编号
        p.setPen(Qt::white);
        p.setFont(nodeFont);
        p.drawText(x - 12, y - 12, 24, 24, Qt::AlignCenter,
                   QString::number(node.addr));

        // 名称 + 信息（右侧两行）
        const int textX = x + 20;
        const int textW = w - textX - 8;
        p.setPen(QColor(45, 55, 66));
        p.setFont(nameFont);
        p.drawText(textX, y - 16, textW, 14,
                   Qt::AlignLeft | Qt::AlignVCenter, nodeName(index));
        p.setFont(infoFont);
        if (!node.info.isEmpty()) {
            p.setPen(QColor(90, 100, 110));
            p.drawText(textX, y + 2, textW, 14,
                       Qt::AlignLeft | Qt::AlignVCenter, node.info);
        }
    };

    // 井上节点：深度 0m，与地面线（0m 刻度）对齐
    drawNode(0, centerX + 96, groundY);

    // 井下/中继节点：按配置深度定位
    for (int i = 1; i < m_nodeCount; ++i) {
        const int depth = qBound(0, m_nodeDepths[i], m_totalDepth);
        const int y = groundY + depthSpan * depth / m_totalDepth;
        drawNode(i, centerX + 96, y);
    }

    // ---- 标题 ----
    p.setPen(QColor(40, 52, 64));
    QFont titleFont = font();
    titleFont.setPointSize(11);
    titleFont.setBold(true);
    p.setFont(titleFont);
    p.drawText(leftMargin, 6, w - leftMargin - rightMargin, 22,
               Qt::AlignLeft | Qt::AlignVCenter,
               QStringLiteral("井筒节点分布"));
}