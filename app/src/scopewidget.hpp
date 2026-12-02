#pragma once
#include <QHash>
#include <QString>
#include <QVector>
#include <QWidget>

class PlotWidget;

// Rolling time window over a PlotWidget: time on x, autoscaled y, several named series.
class ScopeWidget : public QWidget {
    Q_OBJECT
public:
    explicit ScopeWidget(const QString& title, const QString& yUnit, QWidget* parent = nullptr);
    void addSeries(const QString& name);
    void append(const QString& name, double t, double y);  // unknown name adds the series
    void clearData();
    void setWindowSeconds(double s);

private:
    struct Track {
        int index;
        double first, last;  // time of the oldest and the newest point kept
    };
    void updateRange();

    PlotWidget* plot_;
    QHash<QString, Track> tracks_;
    double window_ = 60.0;
};

// 2 x 2 grid of scopes.
class ScopePanel : public QWidget {
    Q_OBJECT
public:
    explicit ScopePanel(QWidget* parent = nullptr);
    ScopeWidget* addScope(const QString& title, const QString& yUnit);
    const QVector<ScopeWidget*>& scopes() const { return scopes_; }
    void clearAll();
    void removeAll();  // deletes the scopes (a new vehicle brings its own four)

private:
    QVector<ScopeWidget*> scopes_;
};
