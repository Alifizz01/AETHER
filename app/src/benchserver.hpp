#pragma once
#include "aether/emulator.hpp"
#include "aether/wire.hpp"

#include <QObject>
#include <QTcpServer>
#include <atomic>
#include <string>

class QTcpSocket;

// Serves a VirtualBench over TCP, one client at a time (the Qt version of SocketBenchServer). The bytes
// are handled by serve_request() and extract_lines() of wire.hpp. Listens on 127.0.0.1 only.
// A bad frame or a bench error closes the connection, and so does the end of the connection:
// the motor is parked (duty 0) in both cases.
// Create and use it in one thread with an event loop. lastDuty() and requests() may be read from others.
class BenchServer : public QObject {
    Q_OBJECT
public:
    BenchServer(aether::WireMode mode, const aether::VirtualBenchParams& params = aether::VirtualBenchParams(), QObject* parent = nullptr);
    bool listen(quint16 port = 0);  // 0: the system picks a free port
    quint16 port() const { return server_.serverPort(); }
    double lastDuty() const { return lastDuty_; }    // last duty the bench holds after clamping
    int requests() const { return requests_; }       // request lines that reached the bench
    int connections() const { return connections_; }

signals:
    void message(const QString& text);

private:
    void onConnection();
    void onReadyRead();
    void drop(const QString& why);
    void park();

    aether::WireMode mode_;
    aether::VirtualBench bench_;
    QTcpServer server_;
    QTcpSocket* client_ = nullptr;
    std::string buffer_;
    std::atomic<double> lastDuty_{0.0};
    std::atomic<int> requests_{0}, connections_{0};
};
