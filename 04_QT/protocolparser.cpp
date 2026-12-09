#include "protocolparser.h"

#include <QRegularExpression>

QueryResult ProtocolParser::parse(const QString &line)
{
    QueryResult r;
    const QString s = line.trimmed();
    r.raw = s;
    if (s.isEmpty()) {
        return r;
    }

    // 源节点地址：src=%u（旧固件无此字段时保持 0）
    {
        static const QRegularExpression srcRe("src=(\\d+)",
                                              QRegularExpression::CaseInsensitiveOption);
        const auto srcMatch = srcRe.match(s);
        if (srcMatch.hasMatch()) {
            r.src = static_cast<quint8>(srcMatch.captured(1).toUInt());
        }
    }

    // VERSION sw=%u hw=%u
    if (s.startsWith("VERSION", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Version;
        const QRegularExpression re("sw=(\\d+)\\s+hw=(\\d+)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.sw = m.captured(1).toUInt();
            r.hw = m.captured(2).toUInt();
        }
        return r;
    }

    // TEMPPRESS src=%u temp=%d press=%u kPa（press 单位 kPa，尾部单位自然忽略）
    if (s.startsWith("TEMPPRESS", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::TempPress;
        const QRegularExpression re("temp=(-?\\d+)\\s+press=(\\d+)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.tempRaw  = static_cast<qint16>(m.captured(1).toInt());
            r.pressRaw = m.captured(2).toUInt();
        }
        return r;
    }

    // BATTERY pct=%u%%
    if (s.startsWith("BATTERY", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Battery;
        const QRegularExpression re("pct=(\\d+)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.batteryPct = static_cast<quint8>(m.captured(1).toUInt());
        }
        return r;
    }

    // FREQ src=%u up=%u.%uHz,%u.%uHz dn=%u.%uHz,%u.%uHz（0.1Hz 精度，整数.小数拆印）
    if (s.startsWith("FREQ", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Freq;
        const QRegularExpression re(
            "up=(\\d+)\\.(\\d+)Hz,(\\d+)\\.(\\d+)Hz\\s+dn=(\\d+)\\.(\\d+)Hz,(\\d+)\\.(\\d+)Hz",
            QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.upF0 = static_cast<quint16>(m.captured(1).toUInt() * 10 + m.captured(2).toUInt());
            r.upF1 = static_cast<quint16>(m.captured(3).toUInt() * 10 + m.captured(4).toUInt());
            r.dnF0 = static_cast<quint16>(m.captured(5).toUInt() * 10 + m.captured(6).toUInt());
            r.dnF1 = static_cast<quint16>(m.captured(7).toUInt() * 10 + m.captured(8).toUInt());
        }
        return r;
    }

    // HEARTBEAT ALIVE src=%u hop ok（逐跳存活确认，须先于 HEARTBEAT OK 判断）
    if (s.startsWith("HEARTBEAT ALIVE", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::HeartbeatAlive;
        r.message = s;
        return r;
    }

    // HEARTBEAT OK src=%u full link alive（全链路心跳回执）
    if (s.startsWith("HEARTBEAT", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Heartbeat;
        r.message = s;
        return r;
    }

    // LINK FAIL between node %u and %u（断链告警，断点归因到相邻两节点）
    if (s.startsWith("LINK FAIL", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::LinkFail;
        const QRegularExpression re("between node (\\d+) and (\\d+)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.linkNodeA = static_cast<quint8>(m.captured(1).toUInt());
            r.linkNodeB = static_cast<quint8>(m.captured(2).toUInt());
        }
        r.message = s;
        return r;
    }

    // LINK RESTORE between node %u and %u（断链重建）
    if (s.startsWith("LINK RESTORE", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::LinkRestore;
        const QRegularExpression re("between node (\\d+) and (\\d+)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.linkNodeA = static_cast<quint8>(m.captured(1).toUInt());
            r.linkNodeB = static_cast<quint8>(m.captured(2).toUInt());
        }
        r.message = s;
        return r;
    }

    // [LINK] heartbeat: first-hop alive timeout...（井上首跳存活超时诊断行）
    // 语义等同 井上(0)↔中继1(1) 断链，归一化为 LinkFail 统一处理
    if (s.startsWith("[LINK] heartbeat: first-hop alive timeout", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::LinkFail;
        r.linkNodeA = 0;
        r.linkNodeB = 1;
        r.message = s;
        return r;
    }

    // 其余 [LINK] 诊断行（WARN / surface query answer timeout 等）→ Error 上状态栏
    if (s.startsWith("[LINK]", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Error;
        r.message = s;
        return r;
    }

    // NOISE monitor ON (interval 1000ms) / NOISE monitor OFF（噪声监测开关回显）
    if (s.startsWith("NOISE monitor ON", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Noise;
        r.noiseSwitch = 1;
        r.message = s;
        return r;
    }
    if (s.startsWith("NOISE monitor OFF", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Noise;
        r.noiseSwitch = 0;
        r.message = s;
        return r;
    }

    // NOISE node=%u rms_sq=%lu thr=%u BUSY|QUIET（噪声监测采样）
    if (s.startsWith("NOISE", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Noise;
        const QRegularExpression re("node=(\\d+)\\s+rms_sq=(\\d+)\\s+thr=(\\d+)\\s+(BUSY|QUIET)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.noiseNode  = static_cast<quint8>(m.captured(1).toUInt());
            r.noiseRmsSq = m.captured(2).toUInt();
            r.noiseThr   = m.captured(3).toUInt();
            r.noiseBusy  = (m.captured(4).compare("BUSY", Qt::CaseInsensitive) == 0);
        }
        r.message = s;
        return r;
    }

    // ALARM msg=%u
    if (s.startsWith("ALARM", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Alarm;
        const QRegularExpression re("msg=(\\d+)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.alarmMsg = static_cast<quint8>(m.captured(1).toUInt());
        }
        r.message = s;
        return r;
    }

    // CMD: ... （帮助）
    if (s.startsWith("CMD", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Help;
        r.message = s;
        return r;
    }

    // OK ...
    if (s.startsWith("OK", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Ok;
        r.message = s;
        return r;
    }

    // ERR ...
    if (s.startsWith("ERR", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Error;
        r.message = s;
        return r;
    }

    r.type = QueryResult::Type::Unknown;
    r.message = s;
    return r;
}