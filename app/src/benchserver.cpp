#include "benchserver.hpp"

#include <QHostAddress>
#include <QTcpSocket>

BenchServer::BenchServer(aether::WireMode mode, const aether::VirtualBenchParams& params, QObject* parent)
    : QObject(parent), mode_(mode), bench_(params)
{
    bench_.connect();
    connect(&server_, &QTcpServer::newConnection, this, &BenchServer::onConnection);
}

bool BenchServer::listen(quint16 port)
{
    const bool ok = server_.listen(QHostAddress::LocalHost, port);
    emit message(ok ? QString("bench server listening on 127.0.0.1:%1, %2").arg(server_.serverPort()).arg(mode_ == aether::WireMode::Ascii ? "ASCII" : "JSON")
                    : "bench server cannot listen: " + server_.errorString());
    return ok;
}

void BenchServer::onConnection()
{
    while (QTcpSocket* s = server_.nextPendingConnection()) {
        if (client_) {  // one client at a time
            s->close();
            s->deleteLater();
            continue;
        }
        client_ = s;
        buffer_.clear();
        ++connections_;
        connect(s, &QTcpSocket::readyRead, this, &BenchServer::onReadyRead);
        connect(s, &QTcpSocket::disconnected, this, [this] { drop("client left"); });
        emit message("bench client connected");
    }
}

void BenchServer::park()
{
    try {
        bench_.command_duty(0.0);
    } catch (const std::exception&) {
    }
    lastDuty_ = bench_.duty();
}

void BenchServer::drop(const QString& why)
{
    if (!client_) return;
    QTcpSocket* s = client_;
    client_ = nullptr;
    s->disconnect(this);
    s->close();
    s->deleteLater();
    park();
    emit message("bench client dropped: " + why);
}

void BenchServer::onReadyRead()
{
    if (!client_) return;
    const QByteArray in = client_->readAll();
    buffer_.append(in.constData(), static_cast<std::size_t>(in.size()));
    for (const std::string& line : aether::extract_lines(buffer_)) {
        try {
            const std::string reply = aether::serve_request(bench_, line, mode_);
            ++requests_;
            lastDuty_ = bench_.duty();
            client_->write(reply.data(), static_cast<qint64>(reply.size()));
        } catch (const std::exception& e) {  // ProtocolError, ConnectionError: close like the Python server thread does
            drop(QString::fromUtf8(e.what()));
            return;
        }
    }
}
