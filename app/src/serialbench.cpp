#include "serialbench.hpp"

#include <QSerialPort>
#include <QSerialPortInfo>
#include <QThread>
#include <algorithm>

using aether::ConnectionError;

SerialBench::SerialBench(QString portName, qint32 baud, int timeoutMs)
    : name_(std::move(portName)), baud_(baud), timeoutMs_(timeoutMs), dev_(new QSerialPort),
      port_(static_cast<QSerialPort*>(dev_.get())),
      channel_(dev_.get(), aether::WireMode::Ascii, timeoutMs, describe(), [this] { return lostReason(); })
{
    port_->setPortName(name_);
    port_->setBaudRate(baud_);
    port_->setDataBits(QSerialPort::Data8);
    port_->setParity(QSerialPort::NoParity);
    port_->setStopBits(QSerialPort::OneStop);
    port_->setFlowControl(QSerialPort::NoFlowControl);
}

SerialBench::SerialBench(std::unique_ptr<QIODevice> device, QString label, int timeoutMs)
    : name_(std::move(label)), timeoutMs_(timeoutMs), dev_(std::move(device)),
      channel_(dev_.get(), aether::WireMode::Ascii, timeoutMs, describe(), [this] { return lostReason(); })
{
}

SerialBench::~SerialBench() = default;

QString SerialBench::describe() const
{
    return baud_ > 0 ? QString("%1, %2 baud").arg(name_).arg(baud_) : name_;
}

// A port that went away (adapter unplugged) reports an error other than a timeout, and a closed device is gone too.
QString SerialBench::lostReason() const
{
    if (port_ && port_->error() != QSerialPort::NoError && port_->error() != QSerialPort::TimeoutError)
        return "The serial link to " + describe() + " was lost: " + port_->errorString() + " (adapter unplugged?)";
    if (!dev_->isOpen()) return "The serial link to " + describe() + " was lost: the port is closed (adapter unplugged?)";
    return {};
}

bool SerialBench::connected() const { return shaken_ && dev_->isOpen() && lostReason().isEmpty(); }

void SerialBench::moveTo(QThread* thread) { dev_->moveToThread(thread); }

void SerialBench::connect()
{
    if (connected()) return;
    shaken_ = false;
    if (!dev_->isOpen() && !dev_->open(QIODevice::ReadWrite)) {
        throw ConnectionError(("Cannot open the serial port " + describe() + ": " + dev_->errorString() +
                               ". Wrong port, or another program has it open.").toStdString());
    }
    if (port_) port_->clear();
    channel_.reset();
    try {  // the handshake: nothing else is sent before the bridge has answered a duty 0 command
        channel_.send(0.0, 24.0);
        channel_.receive();
        shaken_ = true;
    } catch (const std::exception& e) {
        const QString detail = QString::fromUtf8(e.what());
        dev_->close();
        channel_.reset();
        throw ConnectionError(("The bench bridge on " + describe() + " did not answer (" + detail +
                               "). Wrong port, wrong baud rate, or the bridge is not powered.").toStdString());
    }
}

void SerialBench::disconnect()
{
    if (connected()) {
        try {
            command_duty(0.0);  // safe throttle before the link goes
            channel_.drain(timeoutMs_);
        } catch (const std::exception&) {
        }
    }
    dev_->close();
    channel_.reset();
    shaken_ = false;
}

void SerialBench::command_duty(double duty, double u_bus)
{
    if (!shaken_) throw ConnectionError("Not connected to the testbench at " + describe().toStdString());  // no handshake yet
    channel_.send(duty, u_bus);
}

aether::Telemetry SerialBench::read_telemetry() { return channel_.receive(); }

QVector<QPair<QString, QString>> serialPortList()
{
    QVector<QPair<QString, QString>> out;
    for (const QSerialPortInfo& i : QSerialPortInfo::availablePorts()) {
        const QString d = i.description();
        out.push_back({i.portName(), d.isEmpty() ? i.portName() : i.portName() + "  " + d});
    }
    std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    return out;
}
