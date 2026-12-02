#pragma once
#include <QTreeWidget>

// Read-only log: time stamp, severity (word and coloured square), message.
class DiagnosticViewer : public QTreeWidget {
    Q_OBJECT
public:
    enum Severity { Info, Warning, Error };
    explicit DiagnosticViewer(QWidget* parent = nullptr);
    void log(Severity severity, const QString& message);
};
