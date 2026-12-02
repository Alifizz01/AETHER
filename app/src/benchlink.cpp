#include "benchlink.hpp"

#include <QTcpSocket>
#include <QThread>

using aether::ConnectionError;

TcpBench::TcpBench(QString host, quint16 port, aether::WireMode mode, int timeoutMs)
    : host_(std::move(host)), port_(port), mode_(mode), timeoutMs_(timeoutMs), socket_(new QTcpSocket),
      channel_(socket_.get(), mode, timeoutMs, describe(), [this] {
          return connected() ? QString() : QString("Bench connection closed unexpectedly");
      })
{
}

TcpBench::~TcpBench() = default;

QString TcpBench::describe() const
{
    return QString("%1:%2, %3").arg(host_).arg(port_).arg(mode_ == aether::WireMode::Ascii ? "ASCII" : "JSON");
}

bool TcpBench::connected() const { return socket_->state() == QAbstractSocket::ConnectedState; }

void TcpBench::moveTo(QThread* thread) { socket_->moveToThread(thread); }

void TcpBench::connect()
{
    if (connected()) return;
    channel_.reset();
    socket_->abort();
    socket_->connectToHost(host_, port_);
    if (!socket_->waitForConnected(timeoutMs_)) {
        const QString why = socket_->errorString();
        socket_->abort();
        throw ConnectionError(("Cannot connect to the bench at " + describe() + ": " + why + ". Nothing is listening there, or the host cannot be reached.").toStdString());
    }
    socket_->setSocketOption(QAbstractSocket::LowDelayOption, 1);  // one short frame per command: do not wait for more
}

void TcpBench::disconnect()
{
    if (connected()) {
        try {
            command_duty(0.0);  // safe throttle before the link goes
            channel_.drain(200);  // let the reply of the bench come, we do not need it
        } catch (const std::exception&) {
        }
    }
    socket_->abort();
    channel_.reset();
}

void TcpBench::command_duty(double duty, double u_bus) { channel_.send(duty, u_bus); }

aether::Telemetry TcpBench::read_telemetry() { return channel_.receive(); }
