#include "benchchannel.hpp"

#include <QElapsedTimer>
#include <QIODevice>
#include <deque>

using aether::ConnectionError;

BenchChannel::BenchChannel(QIODevice* device, aether::WireMode mode, int timeoutMs, QString where, LostFn lost)
    : dev_(device), mode_(mode), timeoutMs_(timeoutMs), where_(std::move(where)), lost_(std::move(lost))
{
}

void BenchChannel::reset()
{
    buffer_.clear();
    pending_ = 0;
}

void BenchChannel::send(double duty, double u_bus)
{
    if (!dev_->isOpen() || !lost_().isEmpty()) throw ConnectionError("Not connected to the testbench at " + where_.toStdString());
    const std::string frame = aether::client_command_frame(mode_, duty, u_bus);  // throws before anything is written
    if (dev_->write(frame.data(), static_cast<qint64>(frame.size())) != static_cast<qint64>(frame.size()) ||
        !dev_->waitForBytesWritten(timeoutMs_)) {
        const QString lost = lost_();
        throw ConnectionError((lost.isEmpty() ? "Sending to the bench failed: " + dev_->errorString() : lost).toStdString());
    }
    ++pending_;
}

aether::Telemetry BenchChannel::receive()
{
    if (pending_ <= 0) throw ConnectionError("Read without a command: the bench answers once per command");
    if ((!dev_->isOpen() || !lost_().isEmpty()) && dev_->bytesAvailable() == 0) throw ConnectionError("Not connected to the testbench");
    std::deque<std::string> lines;
    QElapsedTimer clock;
    clock.start();
    while (static_cast<int>(lines.size()) < pending_) {
        for (std::string& l : aether::extract_lines(buffer_)) lines.push_back(std::move(l));
        if (static_cast<int>(lines.size()) >= pending_) break;
        const int left = timeoutMs_ - static_cast<int>(clock.elapsed());
        if (dev_->bytesAvailable() == 0 && (left <= 0 || !dev_->waitForReadyRead(left))) {
            const QString lost = lost_();
            if (!lost.isEmpty()) throw ConnectionError(lost.toStdString());
            throw ConnectionError(("The bench did not answer within " + QString::number(timeoutMs_) + " ms").toStdString());
        }
        const QByteArray chunk = dev_->readAll();
        buffer_.append(chunk.constData(), static_cast<std::size_t>(chunk.size()));
    }
    const std::string latest = lines.back();  // older replies are stale
    pending_ = 0;
    const aether::Telemetry t = aether::parse_telemetry_frame(mode_, latest);
    lastStatus_ = t.status;
    return t;
}

void BenchChannel::drain(int ms)
{
    if (pending_ > 0 && dev_->bytesAvailable() == 0) dev_->waitForReadyRead(ms);
    reset();
}
