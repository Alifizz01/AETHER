#pragma once
// What a study (or a shadow run) hands to its tab: plain Qt data, no layer headers. The layers are
// called in studies*.cpp, campaign.cpp, missionstudy.cpp and shadowrun.cpp, the tab only draws.
#include "plotwidget.hpp"

#include <QPair>
#include <QString>
#include <QStringList>
#include <QVector>

struct StudySeries {
    QString name;  // as in the header of the layer, for example "thrust_n"
    QVector<double> x, y;
    SeriesStyle style = SeriesStyle::Line;
    QVector<double> bandLo, bandHi;  // absolute y values, empty for none
};

struct StudyPlot {
    QString title;   // names the quantity and its unit, for example "Thrust (N)"
    QString xTitle;  // plots below each other with the same xTitle share one x axis
    QVector<StudySeries> series;
    QVector<QPair<double, QString>> vlines;
    QVector<QPair<double, QString>> hlines;
    double xLo = 0, xHi = 0;  // fixed x range when xHi > xLo, else automatic
    double yLo = 0, yHi = 0;  // fixed y range when yHi > yLo, else automatic
};

struct StudyTable {
    QString title;
    QStringList header;
    QVector<QStringList> rows;  // first column left, the others right aligned
};

struct StudyResult {
    QString name;        // centre tab text, also the key that re-opens the tab
    QString note;        // first line of the tab: what it ran on
    QString caution;     // optional second line, for example "measured series is emulated"
    QVector<StudyPlot> plots;
    StudyTable readout;  // key numbers, under the plots
    StudyTable perSignal;  // per-signal summary (bench campaign, shadow run), may be empty
    QString report;      // plain text report (bench campaign), may be empty
    bool ok = true;
    QString error;       // why ok is false
    bool followsVehicle = false;  // depends on the loaded vehicle: refreshed when the vehicle changes
};

inline StudyResult failedStudy(const QString& name, const QString& error)
{
    StudyResult r;
    r.name = name;
    r.ok = false;
    r.error = error;
    return r;
}

// "17.65 N": decimals then unit, "--" for NaN or infinity
QString num(double v, int decimals, const QString& unit = {});
