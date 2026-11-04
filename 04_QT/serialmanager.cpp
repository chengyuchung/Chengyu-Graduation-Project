#include "serialmanager.h"

#include <QSerialPortInfo>

SerialManager::SerialManager(QObject *parent)
    : QObject(parent)
    , m_port(new QSerialPort(this))
{
    connect(m_port, &QSerialPort::readyRead, this, &SerialManager::onReadyRead);
    connect(m_port, &QSerialPort::errorOccurred, this, &SerialManager::onErrorOccurred);
}

SerialManager::~SerialManager()
{
    closePort();
}

QStringList SerialManager::availablePorts()
{
    QStringList list;
    const auto ports = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo &info : ports) {
        list << info.portName();
    }
    return list;
}

bool SerialManager::openPort(const QString &portName, qint32 baudRate)
{
    if (m_port->isOpen()) {
        m_port->close();
    }

    m_port->setPortName(portName);
    m_port->setBaudRate(baudRate);
    m_port->setDataBits(QSerialPort::Data8);
    m_port->setParity(QSerialPort::NoParity);
    m_port->setStopBits(QSerialPort::OneStop);
    m_port->setFlowControl(QSerialPort::NoFlowControl);

    if (!m_port->open(QIODevice::ReadWrite)) {
        emit errorOccurred(m_port->errorString());
        return false;
    }

    m_rxBuffer.clear();
    emit opened();
    return true;
}

void SerialManager::closePort()
{
    if (m_port && m_port->isOpen()) {
        m_port->close();
        emit closed();
    }
}

bool SerialManager::isOpen() const
{
    return m_port && m_port->isOpen();
}

bool SerialManager::sendCommand(const QString &line)
{
    if (!isOpen()) {
        return false;
    }

    QByteArray data = line.toUtf8();
    if (!data.endsWith('\n')) {
        data.append('\n');
    }

    qint64 written = m_port->write(data);
    return written == data.size();
}

void SerialManager::onReadyRead()
{
    m_rxBuffer.append(m_port->readAll());

    int idx;
    while ((idx = m_rxBuffer.indexOf('\n')) >= 0) {
        QByteArray line = m_rxBuffer.left(idx);
        m_rxBuffer.remove(0, idx + 1);

        if (line.endsWith('\r')) {
            line.chop(1);
        }

        if (!line.isEmpty()) {
            emit lineReceived(QString::fromUtf8(line));
        }
    }
}

void SerialManager::onErrorOccurred(QSerialPort::SerialPortError error)
{
    if (error == QSerialPort::NoError) {
        return;
    }

    // 串口被拔出 / 驱动异常时自动关闭
    if (error == QSerialPort::ResourceError) {
        closePort();
        emit errorOccurred(QStringLiteral("串口连接中断"));
    }
}