#include "benchlink.hpp"

#include <QTcpSocket>
#include <QThread>
#include <QElapsedTimer>
#include <deque>

using aether::ConnectionError;

TcpBench::TcpBench(QString host, quint16 port, aether::WireMode mode, int timeoutMs)
    : host_(std::move(host)), port_(port), mode_(mode), timeoutMs_(timeoutMs), socket_(new QTcpSocket)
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
    buffer_.clear();
    pending_ = 0;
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
            socket_->waitForBytesWritten(timeoutMs_);
            if (pending_ > 0) socket_->waitForReadyRead(200);  // let the reply of the bench come, we do not need it
        } catch (const std::exception&) {
        }
    }
    socket_->abort();
    buffer_.clear();
    pending_ = 0;
}

void TcpBench::command_duty(double duty, double u_bus)
{
    if (!connected()) throw ConnectionError("Not connected to the testbench at " + describe().toStdString());
    const std::string frame = aether::client_command_frame(mode_, duty, u_bus);  // throws before anything is sent
    if (socket_->write(frame.data(), static_cast<qint64>(frame.size())) != static_cast<qint64>(frame.size()) ||
        !socket_->waitForBytesWritten(timeoutMs_))
        throw ConnectionError(("Sending to the bench failed: " + socket_->errorString()).toStdString());
    ++pending_;
}

aether::Telemetry TcpBench::read_telemetry()
{
    if (pending_ <= 0) throw ConnectionError("Read without a command: the bench answers once per command");
    if (!connected() && socket_->bytesAvailable() == 0) throw ConnectionError("Not connected to the testbench");
    std::deque<std::string> lines;
    QElapsedTimer clock;
    clock.start();
    while (static_cast<int>(lines.size()) < pending_) {
        for (std::string& l : aether::extract_lines(buffer_)) lines.push_back(std::move(l));
        if (static_cast<int>(lines.size()) >= pending_) break;
        const int left = timeoutMs_ - static_cast<int>(clock.elapsed());
        if (socket_->bytesAvailable() == 0 && (left <= 0 || !socket_->waitForReadyRead(left))) {
            if (!connected()) throw ConnectionError("Bench connection closed unexpectedly");
            throw ConnectionError(("The bench did not answer within " + QString::number(timeoutMs_) + " ms").toStdString());
        }
        const QByteArray chunk = socket_->readAll();
        buffer_.append(chunk.constData(), static_cast<std::size_t>(chunk.size()));
    }
    const std::string latest = lines.back();  // older replies are stale
    pending_ = 0;
    return aether::parse_telemetry_frame(mode_, latest);
}
