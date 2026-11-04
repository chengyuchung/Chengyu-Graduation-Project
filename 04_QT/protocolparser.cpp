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

    // TEMPPRESS temp=%d press=%u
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

    // FREQ src=%u up=%u,%u dn=%u,%u
    if (s.startsWith("FREQ", Qt::CaseInsensitive)) {
        r.type = QueryResult::Type::Freq;
        const QRegularExpression re("up=(\\d+),(\\d+)\\s+dn=(\\d+),(\\d+)",
                                    QRegularExpression::CaseInsensitiveOption);
        const auto m = re.match(s);
        if (m.hasMatch()) {
            r.upF0 = static_cast<quint16>(m.captured(1).toUInt());
            r.upF1 = static_cast<quint16>(m.captured(2).toUInt());
            r.dnF0 = static_cast<quint16>(m.captured(3).toUInt());
            r.dnF1 = static_cast<quint16>(m.captured(4).toUInt());
        }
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