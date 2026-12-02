#pragma once
#include "aether/interface.hpp"
#include "aether/wire.hpp"

#include <QString>
#include <functional>
#include <string>

class QIODevice;
class QThread;

// The part of a bench link that does not depend on the transport: one command frame out, the telemetry line in,
// the timeout and the error texts. It works on any QIODevice (a TCP socket, a serial port, or a fake bridge in
// the self-test) and moves the bytes only: the frames are built and parsed by the pure helpers of wire.hpp.
// Every call blocks the calling thread until it is done or `timeoutMs` has passed (ConnectionError).
class BenchChannel {
public:
    // `where`: how the link is called in the error texts ("127.0.0.1:8888, ASCII", "COM5, 115200 baud").
    // `lost`: asked when something fails or is not there: the reason why the link is gone, or "" while it is up.
    using LostFn = std::function<QString()>;
    BenchChannel(QIODevice* device, aether::WireMode mode, int timeoutMs, QString where, LostFn lost);

    void reset();  // forget partial lines and unanswered commands
    // ProtocolError for a duty that is not finite and within 0..1 (nan too): then nothing is written.
    // ConnectionError when the link is gone or the write fails.
    void send(double duty, double u_bus);
    // The reply to the latest command. Replies of older commands that were never read are dropped.
    // ConnectionError on timeout or a lost link, ProtocolError for a line that is not a telemetry frame.
    aether::Telemetry receive();
    void drain(int ms);  // lets a pending reply arrive and drops it

    int pending() const { return pending_; }
    int lastStatus() const { return lastStatus_; }  // status of the latest telemetry frame
    int timeoutMs() const { return timeoutMs_; }
    aether::WireMode mode() const { return mode_; }

private:
    QIODevice* dev_;
    aether::WireMode mode_;
    int timeoutMs_;
    QString where_;
    LostFn lost_;
    std::string buffer_;
    int pending_ = 0;  // commands sent whose reply has not been read yet
    int lastStatus_ = 0;
};

// A bench over a real link (TCP or serial) as the HardwareController sees it.
class RealBench : public aether::BenchInterface {
public:
    virtual bool connected() const = 0;
    virtual QString describe() const = 0;   // "127.0.0.1:8888, ASCII", "COM5, 115200 baud"
    virtual QString shortName() const = 0;  // "127.0.0.1:8888", "COM5": the status bar
    virtual QString kind() const = 0;       // "TCP bench", "serial bench"
    virtual int lastStatus() const = 0;     // status of the latest telemetry frame (0 = nothing latched)
    virtual void moveTo(QThread* thread) = 0;  // the link belongs to one thread at a time
};
