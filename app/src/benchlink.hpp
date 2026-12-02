#pragma once
#include "aether/interface.hpp"
#include "aether/wire.hpp"

#include <QString>
#include <memory>
#include <string>

class QTcpSocket;
class QThread;

// BenchInterface over a TCP socket (the Qt version of SocketBenchClient of the Python code). Moves the
// bytes only: the frames are built and parsed by the pure helpers of wire.hpp.
// Every call blocks the calling thread until it is done or `timeoutMs` has passed (ConnectionError).
// The socket belongs to one thread at a time: moveTo() hands it to the shadow-run thread and back.
class TcpBench : public aether::BenchInterface {
public:
    TcpBench(QString host, quint16 port, aether::WireMode mode, int timeoutMs = 2000);
    ~TcpBench() override;

    // ConnectionError with the host, the port and the reason when the bench cannot be reached.
    void connect() override;
    // Commands throttle 0 while the link is still up, then closes. Never throws.
    void disconnect() override;
    // ProtocolError for a duty that is not finite and within 0..1 (nan too): then nothing is sent.
    void command_duty(double duty, double u_bus = 24.0) override;
    // The reply to the latest command. Replies of older commands that were never read are dropped.
    aether::Telemetry read_telemetry() override;

    bool connected() const;
    QString host() const { return host_; }
    quint16 port() const { return port_; }
    aether::WireMode mode() const { return mode_; }
    QString describe() const;  // "127.0.0.1:8888, ASCII"
    void moveTo(QThread* thread);

private:
    QString host_;
    quint16 port_;
    aether::WireMode mode_;
    int timeoutMs_;
    std::unique_ptr<QTcpSocket> socket_;
    std::string buffer_;
    int pending_ = 0;  // commands sent whose reply has not been read yet
};
