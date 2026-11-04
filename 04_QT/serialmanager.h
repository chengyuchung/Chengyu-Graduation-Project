#ifndef SERIALMANAGER_H
#define SERIALMANAGER_H

#include <QObject>
#include <QByteArray>
#include <QStringList>

#include <QSerialPort>

/**
 * @brief 串口管理类：封装 QSerialPort，负责端口枚举、开关、发送，
 *        并把接收字节流按行切分后以 lineReceived 信号抛出。
 */
class SerialManager : public QObject
{
    Q_OBJECT
public:
    explicit SerialManager(QObject *parent = nullptr);
    ~SerialManager() override;

    /** 枚举当前可用的串口名列表 */
    static QStringList availablePorts();
    /** 默认波特率（与井上节点 USART1 一致） */
    static qint32 defaultBaud() { return 115200; }

    /** 以 115200/8N1/无流控 打开指定串口 */
    bool openPort(const QString &portName, qint32 baudRate);
    void closePort();
    bool isOpen() const;

    /** 发送一行命令，自动补 '\n' 结尾 */
    bool sendCommand(const QString &line);

signals:
    /** 收到一行完整数据（已去掉行尾 '\r'） */
    void lineReceived(const QString &line);
    void opened();
    void closed();
    void errorOccurred(const QString &message);

private slots:
    void onReadyRead();
    void onErrorOccurred(QSerialPort::SerialPortError error);

private:
    QSerialPort *m_port = nullptr;
    QByteArray m_rxBuffer;
};

#endif // SERIALMANAGER_H