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

    const int leftMargin = 82;   // 留足深度刻度文字宽度（如 10000 m）
    const int rightMargin = 16;
    const int groundY = 92;
    const int derrickTop = 16;
    const int wellBottom = h - 22;
    const int centerX = leftMargin + (w - leftMargin - rightMargin) * 4 / 10;
    const int depthSpan = wellBottom - groundY;

    // ---- 背景：深色工程底色 ----
    QLinearGradient bgGrad(0, 0, 0, h);
    bgGrad.setColorAt(0.0, QColor(0x1b, 0x2c, 0x47));
    bgGrad.setColorAt(1.0, QColor(0x0d, 0x18, 0x30));
    p.setPen(Qt::NoPen);
    p.setBrush(bgGrad);
    p.drawRect(rect());

    // 地上区域工程图纸细网格
    p.setPen(QPen(QColor(255, 255, 255, 14), 1));
    for (int gx = 0; gx < w; gx += 24) {
        p.drawLine(gx, 0, gx, groundY);
    }
    for (int gy = 0; gy < groundY; gy += 24) {
        p.drawLine(0, gy, w, gy);
    }

    // ---- 地下地层：低饱和地质色 + 岩性纹理 + 微起伏层界 ----
    struct Stratum {
        double from;
        double to;
        QColor top;
        QColor bottom;
        Qt::BrushStyle pattern;   // 岩性填充纹理
        QString name;
    };
    const Stratum strata[] = {
        {0.00, 0.15, QColor(0xc6, 0xae, 0x86), QColor(0xac, 0x94, 0x6c), Qt::Dense6Pattern,    QStringLiteral("表土层")},
        {0.15, 0.35, QColor(0xb6, 0x92, 0x60), QColor(0x9d, 0x7c, 0x4e), Qt::Dense5Pattern,    QStringLiteral("砂岩层")},
        {0.35, 0.55, QColor(0x8c, 0x98, 0x80), QColor(0x76, 0x82, 0x6c), Qt::HorPattern,       QStringLiteral("泥岩层")},
        {0.55, 0.78, QColor(0x7c, 0x8c, 0xa2), QColor(0x64, 0x74, 0x8a), Qt::BDiagPattern,     QStringLiteral("灰岩层")},
        {0.78, 1.00, QColor(0x6c, 0x65, 0x5c), QColor(0x54, 0x4e, 0x47), Qt::DiagCrossPattern, QStringLiteral("基岩层")},
    };
    auto waveY = [](int x, int baseY, int phase) {
        return baseY + static_cast<int>(2.0 * qSin(x * 0.03 + phase));
    };
    p.setPen(Qt::NoPen);
    for (int li = 0; li < 5; ++li) {
        const Stratum &st = strata[li];
        const int y0 = groundY + static_cast<int>(depthSpan * st.from);
        const int y1 = groundY + static_cast<int>(depthSpan * st.to);

        QPainterPath path;
        path.moveTo(0, waveY(0, y0, li * 2));
        for (int x = 8; x <= w; x += 8) {
            path.lineTo(x, waveY(x, y0, li * 2));
        }
        path.lineTo(w, y1 + 4);
        path.lineTo(0, y1 + 4);
        path.closeSubpath();

        QLinearGradient g(0, y0, 0, y1);
        g.setColorAt(0.0, st.top);
        g.setColorAt(1.0, st.bottom);
        p.fillPath(path, g);

        // 岩性纹理叠加（半透明黑，保持底色层次）
        p.save();
        p.setPen(Qt::NoPen);
        p.setBrush(QBrush(QColor(12, 18, 30, 42), st.pattern));
        p.drawPath(path);
        p.restore();

        // 层界分界线
        p.setPen(QPen(QColor(12, 18, 30, 170), 1));
        for (int x = 0; x < w; x += 8) {
            p.drawLine(x, waveY(x, y0, li * 2), x + 8, waveY(x + 8, y0, li * 2));
        }
        p.setPen(Qt::NoPen);
    }

    // ---- 地层标签：深色底 + 左侧岩性色条 ----
    QFont chipFont = font();
    chipFont.setPointSize(8);
    p.setFont(chipFont);
    for (const Stratum &st : strata) {
        const int y0 = groundY + static_cast<int>(depthSpan * st.from);
        const int y1 = groundY + static_cast<int>(depthSpan * st.to);
        const QRect chip(leftMargin + 4, (y0 + y1) / 2 - 11, 64, 22);
        p.setPen(QPen(QColor(0x33, 0x44, 0x5f), 1));
        p.setBrush(QColor(0x10, 0x1c, 0x30, 235));
        p.drawRoundedRect(chip, 5, 5);
        p.setPen(Qt::NoPen);
        p.setBrush(st.top);
        p.drawRoundedRect(QRect(chip.left() + 3, chip.top() + 3, 5, chip.height() - 6), 2, 2);
        p.setPen(QColor(0xe2, 0xe8, 0xf0));
        p.drawText(chip.adjusted(10, 0, 0, 0), Qt::AlignCenter, st.name);
    }

    // ---- 地表：混凝土层（斜纹）+ 分界亮线 ----
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0x6b, 0x76, 0x84));
    p.drawRect(0, groundY - 5, w, 5);
    p.save();
    p.setClipRect(0, groundY - 5, w, 5);
    p.setPen(QPen(QColor(0x4a, 0x55, 0x63), 1));
    for (int gx = -10; gx < w + 10; gx += 10) {
        p.drawLine(gx, groundY, gx + 8, groundY - 5);
    }
    p.restore();
    p.setPen(QPen(QColor(0x94, 0xa3, 0xb8), 1));
    p.drawLine(0, groundY - 5, w, groundY - 5);

    // ---- 井架：A 型桁架（横撑 + X 斜撑 + 天车）----
    const int footY = groundY - 6;
    const int spanY = footY - derrickTop;
    auto derrickPt = [&](double ratio, int side) {
        return QPoint(centerX + static_cast<int>(36 * ratio) * side,
                      derrickTop + static_cast<int>(spanY * ratio));
    };
    QPen legPen(QColor(0x52, 0x60, 0x73), 2.5);
    legPen.setCapStyle(Qt::RoundCap);
    p.setPen(legPen);
    p.drawLine(derrickPt(1.0, -1), derrickPt(0.0, 1));
    p.drawLine(derrickPt(1.0, 1), derrickPt(0.0, -1));
    QPen bracePen(QColor(0x44, 0x52, 0x66), 1.3);
    p.setPen(bracePen);
    for (int k = 0; k < 4; ++k) {
        const double rUp = k / 4.0;
        const double rDn = (k + 1) / 4.0;
        p.drawLine(derrickPt(rDn, -1), derrickPt(rDn, 1));                 // 横撑
        p.drawLine(derrickPt(rUp, -1), derrickPt(rDn, 1));                 // X 斜撑
        p.drawLine(derrickPt(rUp, 1), derrickPt(rDn, -1));
    }
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0x52, 0x60, 0x73));
    p.drawRoundedRect(QRect(centerX - 8, derrickTop - 8, 16, 7), 2, 2);   // 天车
    p.drawEllipse(QPoint(centerX, derrickTop - 10), 4, 4);

    // ---- 井口装置：法兰 + 阀门手轮 ----
    QLinearGradient flangeGrad(0, groundY - 9, 0, groundY);
    flangeGrad.setColorAt(0.0, QColor(0xb8, 0xc2, 0xce));
    flangeGrad.setColorAt(1.0, QColor(0x6a, 0x76, 0x84));
    p.setPen(QPen(QColor(0x33, 0x3d, 0x4a), 1));
    p.setBrush(flangeGrad);
    p.drawRoundedRect(QRect(centerX - 18, groundY - 9, 36, 9), 2, 2);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0x7d, 0x8a, 0x9c));
    p.drawRect(centerX - 4, groundY - 17, 8, 8);
    p.setPen(QPen(QColor(0x9a, 0xa6, 0xb4), 2));
    p.drawLine(centerX - 9, groundY - 17, centerX + 9, groundY - 17);

    // ---- 多层管柱剖面：水泥环 / 套管壁 / 井筒流体 / 油管 ----
    const int cementW = 48;
    const int casingW = 36;
    const int innerW = casingW - 8;
    const int tubingW = 11;

    QLinearGradient cementGrad(centerX - cementW / 2, 0, centerX + cementW / 2, 0);
    cementGrad.setColorAt(0.0, QColor(0x76, 0x7f, 0x89));
    cementGrad.setColorAt(0.5, QColor(0x9a, 0xa3, 0xad));
    cementGrad.setColorAt(1.0, QColor(0x66, 0x6f, 0x79));
    p.setPen(QPen(QColor(0x3a, 0x44, 0x52), 1));
    p.setBrush(cementGrad);
    p.drawRoundedRect(QRect(centerX - cementW / 2, groundY, cementW, wellBottom - groundY), 2, 2);

    QLinearGradient metalGrad(centerX - casingW / 2, 0, centerX + casingW / 2, 0);
    metalGrad.setColorAt(0.0, QColor(0x4b, 0x57, 0x66));
    metalGrad.setColorAt(0.35, QColor(0xc3, 0xcc, 0xd6));
    metalGrad.setColorAt(0.65, QColor(0x7d, 0x8a, 0x99));
    metalGrad.setColorAt(1.0, QColor(0x3c, 0x47, 0x56));
    p.setPen(Qt::NoPen);
    p.setBrush(metalGrad);
    p.drawRect(centerX - casingW / 2, groundY, casingW, wellBottom - groundY);

    p.setBrush(QColor(0x14, 0x1e, 0x2e));   // 井筒内部（流体）
    p.drawRect(centerX - innerW / 2, groundY, innerW, wellBottom - groundY);

    QLinearGradient tubingGrad(centerX - tubingW / 2, 0, centerX + tubingW / 2, 0);
    tubingGrad.setColorAt(0.0, QColor(0x5e, 0x6c, 0x7d));
    tubingGrad.setColorAt(0.5, QColor(0xe2, 0xe8, 0xf0));
    tubingGrad.setColorAt(1.0, QColor(0x4c, 0x58, 0x69));
    p.setBrush(tubingGrad);
    p.drawRect(centerX - tubingW / 2, groundY + 2, tubingW, wellBottom - groundY - 8);
    p.setBrush(QColor(0x0f, 0x17, 0x26));   // 油管内孔
    p.drawRect(centerX - 2, groundY + 2, 4, wellBottom - groundY - 8);

    // 油管接箍（三等分点）
    for (int i = 1; i <= 3; ++i) {
        const int yy = groundY + (wellBottom - groundY) * i / 4;
        p.setBrush(QColor(0x9a, 0xa6, 0xb4));
        p.drawRect(centerX - tubingW / 2 - 2, yy - 3, tubingW + 4, 6);
        p.setBrush(QColor(0x0f, 0x17, 0x26));
        p.drawRect(centerX - 2, yy - 3, 4, 6);
    }

    // 井底水泥塞 + 井底法兰
    p.setBrush(QColor(0x5a, 0x62, 0x6e));
    p.drawRect(centerX - innerW / 2, wellBottom - 14, innerW, 12);
    p.setBrush(cementGrad);
    p.setPen(QPen(QColor(0x3a, 0x44, 0x52), 1));
    p.drawRoundedRect(QRect(centerX - cementW / 2 - 6, wellBottom - 5, cementW + 12, 9), 2, 2);
    p.setPen(Qt::NoPen);

    // ---- 深度标尺：主/副刻度 + 描边数字 ----
    QFont scaleFont = font();
    scaleFont.setPointSize(8);
    scaleFont.setBold(true);
    p.setFont(scaleFont);
    const int rulerX = leftMargin - 10;
    p.setPen(QPen(QColor(0x94, 0xa3, 0xb8), 1.5));
    p.drawLine(rulerX, groundY, rulerX, wellBottom);
    const int segments = 15;   // 5 个主间隔，每间隔 3 小格
    for (int i = 0; i <= segments; ++i) {
        const int y = groundY + (wellBottom - groundY) * i / segments;
        const bool major = (i % 3 == 0);
        p.drawLine(rulerX - (major ? 8 : 4), y, rulerX, y);
        if (major) {
            const QString txt = QStringLiteral("%1 m").arg(m_totalDepth * i / segments);
            const QRect tr(2, y - 8, rulerX - 12, 16);
            p.setPen(QColor(8, 14, 26, 210));
            p.drawText(tr, Qt::AlignRight | Qt::AlignVCenter, txt);
            p.setPen(QColor(0xcb, 0xd5, 0xe1));
            p.drawText(tr.adjusted(0, -1, 0, -1), Qt::AlignRight | Qt::AlignVCenter, txt);
        }
        p.setPen(QPen(QColor(0x94, 0xa3, 0xb8), 1.5));
    }

    // ---- 节点：井下仪器短节（金属外壳 + 状态 LED + 小屏）----
    const QColor stateColors[3] = {
        QColor(148, 163, 184),   // 休眠 灰蓝
        QColor(74, 222, 128),    // 在线 绿
        QColor(248, 113, 113)    // 故障 红
    };

    QFont nameFont = font();
    nameFont.setPointSize(9);
    nameFont.setBold(true);
    QFont tinyFont = font();
    tinyFont.setPointSize(6);
    tinyFont.setBold(true);

    auto drawNode = [&](int index, int x, int y) {
        const WellNodeInfo &node = m_nodes[index];
        const QColor c = stateColors[qBound(0, node.state, 2)];

        // 套管 → 设备引线
        p.setPen(QPen(QColor(0x64, 0x74, 0x8b), 1.2));
        p.drawLine(centerX + cementW / 2 + 2, y, x - 13, y);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(0x64, 0x74, 0x8b));
        p.drawEllipse(QPoint(centerX + cementW / 2 + 2, y), 3, 3);

        // 选中高亮环
        if (index == m_selectedIndex) {
            p.setPen(QPen(QColor(255, 167, 38), 2.5));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(QRect(x - 15, y - 21, 30, 42), 7, 7);
            p.setPen(Qt::NoPen);
        }

        // 上下接头
        p.setBrush(QColor(0x7d, 0x8a, 0x9c));
        p.drawRoundedRect(QRect(x - 7, y - 20, 14, 5), 2, 2);
        p.drawRoundedRect(QRect(x - 7, y + 15, 14, 5), 2, 2);

        // 仪器外壳
        const QRect body(x - 12, y - 17, 24, 34);
        QLinearGradient bodyGrad(body.left(), 0, body.right(), 0);
        bodyGrad.setColorAt(0.0, QColor(0x33, 0x43, 0x5c));
        bodyGrad.setColorAt(0.5, QColor(0x55, 0x68, 0x86));
        bodyGrad.setColorAt(1.0, QColor(0x27, 0x34, 0x49));
        p.setPen(QPen(QColor(0x14, 0x1e, 0x30), 1));
        p.setBrush(bodyGrad);
        p.drawRoundedRect(body, 5, 5);

        // 状态 LED（带微光晕）
        QRadialGradient led(x, y - 9, 7);
        led.setColorAt(0.0, QColor(c.red(), c.green(), c.blue(), 120));
        led.setColorAt(1.0, QColor(c.red(), c.green(), c.blue(), 0));
        p.setPen(Qt::NoPen);
        p.setBrush(led);
        p.drawEllipse(QPoint(x, y - 9), 7, 7);
        p.setBrush(c.lighter(135));
        p.drawEllipse(QPoint(x, y - 9), 4, 4);

        // 状态小屏
        p.setBrush(QColor(0x0e, 0x17, 0x26));
        p.drawRoundedRect(QRect(x - 7, y - 2, 14, 10), 2, 2);
        p.setFont(tinyFont);
        p.setPen(c);
        const QString stateTxt = (node.state == 1) ? QStringLiteral("ON")
                               : (node.state == 2) ? QStringLiteral("ERR")
                                                   : QStringLiteral("--");
        p.drawText(QRect(x - 7, y - 2, 14, 10), Qt::AlignCenter, stateTxt);
        p.setPen(Qt::NoPen);

        // 名称标签
        p.setFont(nameFont);
        const QString name = nodeName(index);
        const int tw = p.fontMetrics().horizontalAdvance(name) + 16;
        const QRect chip(x + 16, y - 11, tw, 22);
        p.setBrush(QColor(15, 23, 42, 215));
        p.setPen(QPen(QColor(0x33, 0x44, 0x5f), 1));
        p.drawRoundedRect(chip, 6, 6);
        p.setPen(QColor(240, 246, 252));
        p.drawText(chip, Qt::AlignCenter, name);
        p.setPen(Qt::NoPen);

        // 点击命中区域（设备体 + 名称标签）
        m_nodeRects[index] = QRect(x - 16, y - 22, 32 + tw + 18, 46);
    };

    // 井上节点：地面设备，布置在地表线以上，引线连井口
    drawNode(0, centerX + 96, groundY - 24);

    // 井下/中继节点：按配置深度定位
    for (int i = 1; i < m_nodeCount; ++i) {
        const int depth = qBound(0, m_nodeDepths[i], m_totalDepth);
        const int y = groundY + depthSpan * depth / m_totalDepth;
        drawNode(i, centerX + 96, y);
    }
}