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

    // ---- 背景：天空渐变 + 云团 ----
    const int groundY = 92;
    QLinearGradient skyGrad(0, 0, 0, groundY);
    skyGrad.setColorAt(0.0, QColor(52, 124, 182));
    skyGrad.setColorAt(1.0, QColor(146, 208, 240));
    p.setPen(Qt::NoPen);
    p.setBrush(skyGrad);
    p.drawRect(0, 0, w, groundY);
    p.setBrush(QColor(255, 255, 255, 190));
    const struct {
        int x;
        int y;
        float s;
    } clouds[] = {
        {70, 30, 1.0f}, {w / 2 + 110, 20, 0.8f}, {w - 110, 44, 1.1f},
    };
    for (const auto &c : clouds) {
        p.drawEllipse(c.x - 26, c.y - 8, static_cast<int>(52 * c.s), static_cast<int>(16 * c.s));
        p.drawEllipse(c.x - 10, c.y - 16, static_cast<int>(30 * c.s), static_cast<int>(14 * c.s));
        p.drawEllipse(c.x + 8, c.y - 10, static_cast<int>(26 * c.s), static_cast<int>(12 * c.s));
    }

    const int leftMargin = 82;   // 留足深度刻度文字宽度（如 10000 m）
    const int rightMargin = 16;
    const int derrickTop = 12;
    const int wellBottom = h - 22;
    const int centerX = leftMargin + (w - leftMargin - rightMargin) * 4 / 10;
    const int depthSpan = wellBottom - groundY;

    // ---- 地下地层：波纹边界 + 纵向渐变 + 斑点纹理 ----
    const struct {
        double from;    // 起始深度比例
        double to;      // 结束深度比例
        QColor top;
        QColor bottom;
        QString name;
    } strata[] = {
        {0.00, 0.15, QColor(214, 190, 148), QColor(196, 170, 126), QStringLiteral("表土层")},
        {0.15, 0.35, QColor(198, 164, 110), QColor(176, 142, 90), QStringLiteral("砂岩层")},
        {0.35, 0.55, QColor(158, 168, 140), QColor(136, 146, 120), QStringLiteral("泥岩层")},
        {0.55, 0.78, QColor(140, 154, 172), QColor(116, 130, 150), QStringLiteral("灰岩层")},
        {0.78, 1.00, QColor(124, 116, 104), QColor(100, 92, 82), QStringLiteral("基岩层")},
    };
    auto waveY = [](int x, int baseY, int phase) {
        return baseY + static_cast<int>(3.0 * qSin(x * 0.045 + phase));
    };
    p.setPen(Qt::NoPen);
    for (int li = 0; li < 5; ++li) {
        const auto &st = strata[li];
        const int y0 = groundY + static_cast<int>(depthSpan * st.from);
        const int y1 = groundY + static_cast<int>(depthSpan * st.to);
        QLinearGradient g(0, y0, 0, y1);
        g.setColorAt(0.0, st.top);
        g.setColorAt(1.0, st.bottom);
        QPainterPath path;
        path.moveTo(0, waveY(0, y0, li * 2));
        for (int x = 8; x <= w; x += 8) {
            path.lineTo(x, waveY(x, y0, li * 2));
        }
        path.lineTo(w, y1 + 6);
        path.lineTo(0, y1 + 6);
        path.closeSubpath();
        p.fillPath(path, g);
        // 确定性斑点纹理，模拟岩土颗粒
        QColor speck = st.bottom.darker(135);
        speck.setAlpha(45);
        p.setBrush(speck);
        for (int k = 0; k < 60; ++k) {
            const int sx = (k * 137 + li * 61) % w;
            const int sy = y0 + 6 + (k * 89 + li * 31) % qMax(1, y1 - y0 - 10);
            p.drawEllipse(sx, sy, 3, 2);
        }
        p.setPen(Qt::NoPen);
    }

    // ---- 层名暗色标签 ----
    QFont chipFont = font();
    chipFont.setPointSize(8);
    for (const auto &st : strata) {
        const int y0 = groundY + static_cast<int>(depthSpan * st.from);
        const int y1 = groundY + static_cast<int>(depthSpan * st.to);
        const QRect chip(leftMargin + 4, (y0 + y1) / 2 - 11, 58, 22);
        p.setBrush(QColor(15, 23, 42, 190));
        p.setPen(Qt::NoPen);
        p.drawRoundedRect(chip, 6, 6);
        p.setPen(QColor(226, 232, 240));
        p.setFont(chipFont);
        p.drawText(chip, Qt::AlignCenter, st.name);
    }

    // ---- 草皮地面 ----
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(96, 148, 82));
    p.drawRect(0, groundY - 4, w, 6);
    p.setBrush(QColor(70, 110, 60));
    p.drawRect(0, groundY + 2, w, 3);

    // ---- 井架 ----
    QPen derrickPen(QColor(45, 55, 66), 3);
    derrickPen.setCapStyle(Qt::RoundCap);
    p.setPen(derrickPen);
    p.drawLine(centerX - 34, groundY - 4, centerX, derrickTop);
    p.drawLine(centerX + 34, groundY - 4, centerX, derrickTop);
    QPen crossPen(QColor(45, 55, 66), 2);
    p.setPen(crossPen);
    p.drawLine(centerX - 25, groundY - 30, centerX + 25, groundY - 30);
    p.drawLine(centerX - 16, groundY - 56, centerX + 16, groundY - 56);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(45, 55, 66));
    p.drawEllipse(centerX - 5, derrickTop - 5, 10, 10);

    // ---- 套管（金属渐变 + 高光 + 井底法兰） ----
    const int casingW = 34;
    QLinearGradient casingGrad(centerX - casingW / 2, 0, centerX + casingW / 2, 0);
    casingGrad.setColorAt(0.0, QColor(120, 132, 146));
    casingGrad.setColorAt(0.35, QColor(226, 232, 240));
    casingGrad.setColorAt(0.65, QColor(168, 180, 194));
    casingGrad.setColorAt(1.0, QColor(96, 108, 122));
    p.setPen(QPen(QColor(70, 82, 96), 1));
    p.setBrush(casingGrad);
    p.drawRoundedRect(QRect(centerX - casingW / 2, groundY, casingW, wellBottom - groundY), 3, 3);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 255, 255, 70));
    p.drawRect(centerX - 4, groundY, 3, wellBottom - groundY);
    p.setBrush(QColor(60, 70, 84));
    p.drawRoundedRect(QRect(centerX - casingW / 2 - 8, wellBottom - 4, casingW + 16, 8), 2, 2);

    // ---- 深度标尺：白色刻度 + 描边文字 ----
    QFont scaleFont = font();
    scaleFont.setPointSize(8);
    scaleFont.setBold(true);
    p.setFont(scaleFont);
    const int rulerX = leftMargin - 10;
    p.setPen(QPen(QColor(255, 255, 255, 200), 1.5));
    p.drawLine(rulerX, groundY, rulerX, wellBottom);
    const int tickCount = 5;
    for (int i = 0; i <= tickCount; ++i) {
        const int y = groundY + (wellBottom - groundY) * i / tickCount;
        p.drawLine(rulerX - 5, y, rulerX, y);
        const QString txt = QStringLiteral("%1 m").arg(m_totalDepth * i / tickCount);
        p.setPen(QColor(15, 23, 42, 200));
        p.drawText(QRect(2, y - 7, rulerX - 10, 16), Qt::AlignRight | Qt::AlignVCenter, txt);
        p.setPen(QColor(240, 246, 252));
        p.drawText(QRect(2, y - 8, rulerX - 10, 16), Qt::AlignRight | Qt::AlignVCenter, txt);
        p.setPen(QPen(QColor(255, 255, 255, 200), 1.5));
    }

    // ---- 节点绘制：光晕 + 状态色环 + 暗色名称标签 ----
    const QColor stateColors[3] = {
        QColor(148, 163, 184),   // 休眠 灰蓝
        QColor(74, 222, 128),    // 在线 绿
        QColor(248, 113, 113)    // 故障 红
    };

    QFont nameFont = font();
    nameFont.setPointSize(9);
    nameFont.setBold(true);

    auto drawNode = [&](int index, int x, int y) {
        const WellNodeInfo &node = m_nodes[index];
        const QColor c = stateColors[qBound(0, node.state, 2)];

        // 光晕
        QRadialGradient halo(x, y, 26);
        halo.setColorAt(0.0, QColor(c.red(), c.green(), c.blue(), 110));
        halo.setColorAt(1.0, QColor(c.red(), c.green(), c.blue(), 0));
        p.setPen(Qt::NoPen);
        p.setBrush(halo);
        p.drawEllipse(x - 26, y - 26, 52, 52);

        // 选中高亮环
        if (index == m_selectedIndex) {
            p.setPen(QPen(QColor(255, 167, 38), 3));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(x - 15, y - 15, 30, 30);
        }

        // 与套管连接虚线
        p.setPen(QPen(QColor(255, 255, 255, 160), 1, Qt::DashLine));
        p.drawLine(centerX + casingW / 2 + 2, y, x - 12, y);

        // 节点环：状态色环 + 白底 + 色心
        p.setPen(QPen(c, 3.5));
        p.setBrush(QColor(255, 255, 255));
        p.drawEllipse(x - 10, y - 10, 20, 20);
        p.setPen(Qt::NoPen);
        p.setBrush(c);
        p.drawEllipse(x - 4, y - 4, 8, 8);

        // 暗色名称标签
        p.setFont(nameFont);
        const QString name = nodeName(index);
        const int tw = p.fontMetrics().horizontalAdvance(name) + 16;
        const QRect chip(x + 16, y - 11, tw, 22);
        p.setBrush(QColor(15, 23, 42, 205));
        p.drawRoundedRect(chip, 6, 6);
        p.setPen(QColor(240, 246, 252));
        p.drawText(chip, Qt::AlignCenter, name);

        // 点击命中区域（节点环 + 名称标签）
        m_nodeRects[index] = QRect(x - 16, y - 16, 32 + tw + 16, 34);
    };

    // 井上节点：深度 0m，与地面线（0m 刻度）对齐
    drawNode(0, centerX + 96, groundY);

    // 井下/中继节点：按配置深度定位
    for (int i = 1; i < m_nodeCount; ++i) {
        const int depth = qBound(0, m_nodeDepths[i], m_totalDepth);
        const int y = groundY + depthSpan * depth / m_totalDepth;
        drawNode(i, centerX + 96, y);
    }
}