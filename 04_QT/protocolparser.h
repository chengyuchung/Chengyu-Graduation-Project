#ifndef PROTOCOLPARSER_H
#define PROTOCOLPARSER_H

#include <QString>
#include <QtGlobal>

/**
 * @brief 单条串口回显的结构化解析结果。
 *
 * 井上节点回显均为 ASCII 文本行，格式约定（当前固件 app_remote_cmd.c）：
 *   VERSION src=%u sw=%u hw=%u
 *   TEMPPRESS src=%u temp=%d press=%u kPa   (temp: int16, 0.01°C; press: uint16, kPa)
 *   BATTERY src=%u pct=%u%%
 *   FREQ src=%u up=%u.%uHz,%u.%uHz dn=%u.%uHz,%u.%uHz  (上/下行频对 f0,f1，0.1Hz 精度)
 *   HEARTBEAT OK src=%u full link alive   (全链路心跳回执，底节逐跳上行)
 *   HEARTBEAT ALIVE src=%u hop ok         (逐跳存活确认，井上只收首跳中继的)
 *   LINK FAIL between node %u and %u      (断链告警，断点在两节点之间)
 *   LINK RESTORE between node %u and %u   (断链重建)
 *   NOISE node=%u rms_sq=%lu thr=%u BUSY|QUIET   (噪声监测采样)
 *   NOISE monitor ON (interval 1000ms) / NOISE monitor OFF  (噪声监测开关)
 *   CMD: v=local ver t|b|f|s[ <node 0..49>] h=full-link heartbeat id=<0..49> n=noise mon ?=help
 *   OK ... / ERR ...
 */
struct QueryResult
{
    enum class Type {
        Version,
        TempPress,
        Battery,
        Freq,
        Heartbeat,        // 全链路心跳回执（底节 RESPOND_HEARTBEAT 到达井上）
        HeartbeatAlive,   // 逐跳存活确认（首跳中继 ALIVE，逐跳消费不上转）
        LinkFail,         // 断链告警（断点在 linkNodeA ↔ linkNodeB 之间）
        LinkRestore,      // 断链重建
        Noise,            // 噪声监测（采样行或开关回显）
        Alarm,
        Help,
        Ok,
        Error,
        Unknown
    };

    Type type = Type::Unknown;
    QString raw;   // 去回车后的原始行

    // 源节点地址（回显帧的 addr.src）。
    // 哨兵 0xFF = 回显无 src 字段（旧固件）；0 是合法地址（井上主机）。
    quint8 src = 0xFF;

    // VERSION
    quint32 sw = 0;
    quint32 hw = 0;

    // TEMPPRESS（原始值）
    qint16  tempRaw  = 0;   // 0.01°C
    quint32 pressRaw = 0;   // kPa

    // BATTERY
    quint8 batteryPct = 0;  // 0~100

    // FREQ（0.1Hz 单位 deciHz，0 = 未锁定）
    quint16 upF0 = 0;
    quint16 upF1 = 0;
    quint16 dnF0 = 0;
    quint16 dnF1 = 0;

    // ALARM
    quint8 alarmMsg = 0;    // 告警子类型

    // LINK FAIL / LINK RESTORE：断点（或重建点）两侧节点地址
    quint8 linkNodeA = 0;
    quint8 linkNodeB = 0;

    // NOISE（噪声监测）
    quint8  noiseNode   = 0;     // 采样节点地址
    quint32 noiseRmsSq  = 0;     // 噪声 RMS 平方
    quint32 noiseThr    = 0;     // 忙判定阈值
    bool    noiseBusy   = false; // BUSY=true / QUIET=false
    int     noiseSwitch = -1;    // 开关回显：-1=非开关行，0=OFF，1=ON

    // CMD/OK/ERR/未知 的文本
    QString message;

    // 便捷换算
    double tempCelsius() const { return tempRaw / 100.0; }   // °C
    double pressMPa()    const { return pressRaw / 1000.0; }  // MPa（kPa→MPa）
};

class ProtocolParser
{
public:
    static QueryResult parse(const QString &line);
};

#endif // PROTOCOLPARSER_H