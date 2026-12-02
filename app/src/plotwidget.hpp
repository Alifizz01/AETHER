#pragma once
#include <QColor>
#include <QPoint>
#include <QString>
#include <QVector>
#include <QWidget>

enum class SeriesStyle { Line, Markers, LineAndMarkers, Dashed };

// General XY plot drawn with QPainter. One drawing implementation for the whole program:
// ScopeWidget is a rolling time window on top of this class.
// NaN and infinite values break a line. Error bar and band values are absolute y values,
// not offsets. The axis titles carry the unit, for example "Airspeed (m/s)".
class PlotWidget : public QWidget {
    Q_OBJECT
public:
    explicit PlotWidget(const QString& title = {}, QWidget* parent = nullptr);

    void setAxisTitles(const QString& x, const QString& y);
    int addSeries(const QString& name, SeriesStyle style = SeriesStyle::Line);  // returns the series index
    void setData(int series, const QVector<double>& x, const QVector<double>& y);
    void appendPoint(int series, double x, double y);
    void setErrorBars(int series, const QVector<double>& yLow, const QVector<double>& yHigh);
    void setBand(int series, const QVector<double>& yLow, const QVector<double>& yHigh);
    void addVLine(double x, const QString& label);
    void addHLine(double y, const QString& label);
    void setMarkerPoint(const QString& label, double x, double y);  // one point, replaced on every call

    void setXRange(double lo, double hi);
    void setYRange(double lo, double hi);
    void setAutoRange();  // both axes, default
    void clearSeriesData();
    void clearAll();

    // Used by the rolling scope: drop the points of one series with x < `x` (sorted series only).
    void trimBefore(int series, double x);
    // Keep the legend above the plot instead of choosing a free spot inside it (steady layout for live data).
    void setLegendAbove(bool above);
    // Stacked plots that share one x axis: the upper ones hide their x tick labels, all of them
    // keep the plot area at least `minLeftMargin` px from the left edge so the areas line up.
    void setXTickLabels(bool visible);
    void setMinLeftMargin(double px);
    QString toCsv() const;  // series,x,y,err_low,err_high,band_low,band_high

protected:
    void paintEvent(QPaintEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void leaveEvent(QEvent*) override;
    void contextMenuEvent(QContextMenuEvent*) override;

private:
    struct Series {
        QString name;
        SeriesStyle style;
        QColor color;
        QVector<double> x, y, errLo, errHi, bandLo, bandHi;
        bool sorted = true;  // x finite and non-decreasing: allows binary search and decimation
    };
    struct Line {
        double v;
        QString label;
    };

    QString title_, xTitle_, yTitle_;
    QVector<Series> series_;
    QVector<Line> vlines_, hlines_;
    bool hasMarker_ = false;
    double markerX_ = 0, markerY_ = 0;
    QString markerLabel_;
    bool xAuto_ = true, yAuto_ = true;
    double xLo_ = 0, xHi_ = 1, yLo_ = 0, yHi_ = 1;
    bool legendAbove_ = false;
    bool xTickLabels_ = true;
    double minLeftMargin_ = 0;
    QPoint hover_;
    bool hovering_ = false;
};
