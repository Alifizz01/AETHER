#pragma once
#include "benchchannel.hpp"

#include <QPair>
#include <QString>
#include <QVector>
#include <memory>

class QIODevice;
class QSerialPort;
class QThread;

// BenchInterface over a serial port: the STM32 bridge behind a USB-to-TTL adapter, 8N1, no flow control, the ASCII
// wire protocol of the TCP bench. The frame, line and timeout logic is the BenchChannel it shares with TcpBench.
class SerialBench : public RealBench {
public:
    SerialBench(QString portName, qint32 baud, int timeoutMs = 300);
    // Test hook: any QIODevice stands in for the port (the self-test passes a fake bridge). connect() opens it
    // read/write when it is not open yet. `label` plays the role of the port name.
    SerialBench(std::unique_ptr<QIODevice> device, QString label, int timeoutMs = 300);
    ~SerialBench() override;

    // Opens the port, then the handshake: one command with duty 0 that must be answered with a telemetry frame.
    // ConnectionError when the port cannot be opened or the bridge does not answer (wrong port, wrong baud, bridge
    // not powered).
    void connect() override;
    // Commands throttle 0 while the link is still up, then closes. Never throws.
    void disconnect() override;
    // ProtocolError for a duty that is not finite and within 0..1 (nan too): then nothing is written.
    void command_duty(double duty, double u_bus = 24.0) override;
    aether::Telemetry read_telemetry() override;

    bool connected() const override;
    QString describe() const override;  // "COM5, 115200 baud"
    QString shortName() const override { return name_; }
    QString kind() const override { return "serial bench"; }
    int lastStatus() const override { return channel_.lastStatus(); }
    void moveTo(QThread* thread) override;

private:
    QString lostReason() const;

    QString name_;
    qint32 baud_ = 0;
    int timeoutMs_;
    std::unique_ptr<QIODevice> dev_;
    QSerialPort* port_ = nullptr;  // dev_ when it is a real port
    BenchChannel channel_;
    bool shaken_ = false;  // the bridge answered the handshake on this connection
};

// The serial ports found: (port name, "COM5  USB-SERIAL CH340"), sorted by name.
QVector<QPair<QString, QString>> serialPortList();
