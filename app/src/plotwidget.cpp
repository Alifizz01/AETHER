#include "plotwidget.hpp"

#include "theme.hpp"

#include <QClipboard>
#include <QContextMenuEvent>
#include <QFileDialog>
#include <QGuiApplication>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QStringList>
#include <algorithm>
#include <climits>
#include <cmath>

namespace {
// Same palette the scopes always used.
const QColor kColors[] = {QColor("#1b6ec2"), QColor("#c8461e"), QColor("#2e8b57"),
                          QColor("#8a4fb0"), QColor("#b8860b"), QColor("#00838f")};
const QColor kGrid("#e2e2e2");
const QColor kMarkLine("#6a6a6a");
constexpr double kBig = 1e6;  // pixel coordinates are clamped so huge values cannot upset the rasteriser
constexpr double kMarkerR = 3.5;

double clampPx(double v) { return std::clamp(v, -kBig, kBig); }

// 1 / 2 / 5 step so that about `n` ticks cover `range`.
double niceStep(double range, int n)
{
    const double raw = range / std::max(1, n);
    const double mag = std::pow(10.0, std::floor(std::log10(raw)));
    const double m = raw / mag;
    return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 5 ? 5 : 10) * mag;
}

QString fmtTick(double v, double step)
{
    if (std::abs(v) < step * 1e-6) v = 0;
    if (step >= 1e6 || step < 1e-4 || std::abs(v) >= 1e7) return QString::number(v, 'g', 6);
    const int dec = std::max(0, static_cast<int>(-std::floor(std::log10(step) + 1e-9)));
    return QString::number(v, 'f', dec);
}

struct Axis {
    double lo = 0, hi = 1;
    QVector<double> v;
    QStringList s;
};

// Ticks at 1 / 2 / 5 steps. With `snap` the range grows to whole steps. Labels never overlap:
// the tick count is reduced until neighbours keep a gap.
Axis computeAxis(double lo, double hi, bool snap, double len, bool horizontal, const QFontMetricsF& fm)
{
    int n = std::clamp(static_cast<int>(len / (horizontal ? 70 : 30)), 2, 12);
    for (;; --n) {
        const double step = niceStep(hi - lo, n);
        Axis a;
        a.lo = snap ? std::floor(lo / step + 1e-9) * step : lo;
        a.hi = snap ? std::ceil(hi / step - 1e-9) * step : hi;
        for (double k = std::ceil(a.lo / step - 1e-9); k * step <= a.hi + step * 1e-9; k += 1) {
            a.v << k * step;
            a.s << fmtTick(k * step, step);
        }
        bool ok = true;
        for (int i = 1; i < a.v.size() && ok; ++i) {
            const double d = (a.v[i] - a.v[i - 1]) / (a.hi - a.lo) * len;
            ok = horizontal ? d >= (fm.horizontalAdvance(a.s[i - 1]) + fm.horizontalAdvance(a.s[i])) / 2 + 10
                            : d >= fm.height() + 2;
        }
        if (ok || n <= 2) return a;
    }
}

struct Frame {
    QRectF plot;
    Axis xa, ya;
    double px(double x) const { return clampPx(plot.left() + (x - xa.lo) / (xa.hi - xa.lo) * plot.width()); }
    double py(double y) const { return clampPx(plot.bottom() - (y - ya.lo) / (ya.hi - ya.lo) * plot.height()); }
};

// Pixel polylines, one per run of finite points. A sorted series with more than two points per
// pixel column is decimated to the minimum and maximum of each column.
QVector<QPolygonF> pixelRuns(const QVector<double>& xs, const QVector<double>& ys, bool sorted, bool allowDecimate,
                             const Frame& f)
{
    QVector<QPolygonF> out;
    const int n = std::min(xs.size(), ys.size());
    int i0 = 0, i1 = n;
    if (sorted && n > 0) {
        i0 = std::max<int>(0, std::lower_bound(xs.begin(), xs.begin() + n, f.xa.lo) - xs.begin() - 1);
        i1 = std::min<int>(n, std::upper_bound(xs.begin(), xs.begin() + n, f.xa.hi) - xs.begin() + 1);
    }
    const int pw = std::max(1, static_cast<int>(f.plot.width()));
    const bool dec = allowDecimate && sorted && i1 - i0 > 2 * pw;
    QPolygonF cur;
    int col = INT_MIN, imin = 0, imax = 0;
    QPointF prev;
    bool hasPrev = false;
    auto flushCol = [&] {
        if (col == INT_MIN) return;
        const double x = f.plot.left() + col;
        const int a = std::min(imin, imax), b = std::max(imin, imax);
        const QPointF pa(x, f.py(ys[a])), pb(x, f.py(ys[b]));
        // Short two-point pieces: one long zigzag polyline of overlapping strokes paints very slowly.
        if (hasPrev) out.push_back(QPolygonF({prev, pa}));
        out.push_back(QPolygonF({pa, pb}));
        prev = pb;
        hasPrev = true;
        col = INT_MIN;
    };
    auto endRun = [&] {
        flushCol();
        hasPrev = false;
        if (!cur.isEmpty()) out.push_back(cur);
        cur.clear();
    };
    for (int i = i0; i < i1; ++i) {
        if (!std::isfinite(xs[i]) || !std::isfinite(ys[i])) {
            endRun();
            continue;
        }
        if (!dec) {
            cur << QPointF(f.px(xs[i]), f.py(ys[i]));
            continue;
        }
        const int c = static_cast<int>(std::floor(f.px(xs[i]) - f.plot.left()));
        if (c != col) {
            flushCol();
            col = c;
            imin = imax = i;
        } else {
            if (ys[i] < ys[imin]) imin = i;
            if (ys[i] > ys[imax]) imax = i;
        }
    }
    endRun();
    return out;
}

// Text in the last "(...)" of an axis title, or the whole title when it is one short word (scope units).
QString unitOf(const QString& title)
{
    const int a = title.lastIndexOf('('), b = title.lastIndexOf(')');
    if (a >= 0 && b > a) return title.mid(a + 1, b - a - 1);
    return title.contains(' ') ? QString() : title;
}

QString num(double v) { return QString::number(v, 'g', 6); }
}  // namespace

PlotWidget::PlotWidget(const QString& title, QWidget* parent) : QWidget(parent), title_(title)
{
    setMouseTracking(true);
    setMinimumSize(160, 100);
}

void PlotWidget::setAxisTitles(const QString& x, const QString& y)
{
    xTitle_ = x;
    yTitle_ = y;
    update();
}

int PlotWidget::addSeries(const QString& name, SeriesStyle style)
{
    Series s;
    s.name = name;
    s.style = style;
    s.color = kColors[series_.size() % std::size(kColors)];
    series_.push_back(s);
    update();
    return series_.size() - 1;
}

void PlotWidget::setData(int series, const QVector<double>& x, const QVector<double>& y)
{
    if (series < 0 || series >= series_.size()) return;
    Series& s = series_[series];
    const int n = std::min(x.size(), y.size());
    s.x = x.mid(0, n);
    s.y = y.mid(0, n);
    s.sorted = true;
    for (int i = 0; i < n && s.sorted; ++i)
        if (!std::isfinite(s.x[i]) || (i > 0 && s.x[i] < s.x[i - 1])) s.sorted = false;
    update();
}

void PlotWidget::appendPoint(int series, double x, double y)
{
    if (series < 0 || series >= series_.size()) return;
    Series& s = series_[series];
    if (!std::isfinite(x) || (!s.x.isEmpty() && x < s.x.last())) s.sorted = false;
    s.x.push_back(x);
    s.y.push_back(y);
    update();
}

void PlotWidget::trimBefore(int series, double x)
{
    if (series < 0 || series >= series_.size() || !series_[series].sorted) return;
    Series& s = series_[series];
    const int n = std::lower_bound(s.x.begin(), s.x.end(), x) - s.x.begin();
    if (n == 0) return;
    const int old = s.x.size();
    for (QVector<double>* v : {&s.x, &s.y, &s.errLo, &s.errHi, &s.bandLo, &s.bandHi})
        if (v->size() == old) v->remove(0, n);
    update();
}

void PlotWidget::setErrorBars(int series, const QVector<double>& yLow, const QVector<double>& yHigh)
{
    if (series < 0 || series >= series_.size()) return;
    series_[series].errLo = yLow;
    series_[series].errHi = yHigh;
    update();
}

void PlotWidget::setBand(int series, const QVector<double>& yLow, const QVector<double>& yHigh)
{
    if (series < 0 || series >= series_.size()) return;
    series_[series].bandLo = yLow;
    series_[series].bandHi = yHigh;
    update();
}

void PlotWidget::addVLine(double x, const QString& label)
{
    vlines_.push_back({x, label});
    update();
}

void PlotWidget::addHLine(double y, const QString& label)
{
    hlines_.push_back({y, label});
    update();
}

void PlotWidget::setMarkerPoint(const QString& label, double x, double y)
{
    hasMarker_ = std::isfinite(x) && std::isfinite(y);
    markerX_ = x;
    markerY_ = y;
    markerLabel_ = label;
    update();
}

void PlotWidget::setXRange(double lo, double hi)
{
    if (!std::isfinite(lo) || !std::isfinite(hi) || !(hi > lo)) return;
    xAuto_ = false;
    xLo_ = lo;
    xHi_ = hi;
    update();
}

void PlotWidget::setYRange(double lo, double hi)
{
    if (!std::isfinite(lo) || !std::isfinite(hi) || !(hi > lo)) return;
    yAuto_ = false;
    yLo_ = lo;
    yHi_ = hi;
    update();
}

void PlotWidget::setAutoRange()
{
    xAuto_ = yAuto_ = true;
    update();
}

void PlotWidget::setLegendAbove(bool above)
{
    legendAbove_ = above;
    update();
}

void PlotWidget::setXTickLabels(bool visible)
{
    xTickLabels_ = visible;
    update();
}

void PlotWidget::setMinLeftMargin(double px)
{
    minLeftMargin_ = px;
    update();
}

void PlotWidget::clearSeriesData()
{
    for (Series& s : series_) {
        s.x.clear();
        s.y.clear();
        s.errLo.clear();
        s.errHi.clear();
        s.bandLo.clear();
        s.bandHi.clear();
        s.sorted = true;
    }
    update();
}

void PlotWidget::clearAll()
{
    series_.clear();
    vlines_.clear();
    hlines_.clear();
    hasMarker_ = false;
    update();
}

QString PlotWidget::toCsv() const
{
    auto q = [](const QString& t) {
        if (!t.contains(',') && !t.contains('"') && !t.contains('\n')) return t;
        QString r = t;
        r.replace('"', "\"\"");
        return '"' + r + '"';
    };
    auto cell = [](const QVector<double>& v, int i, int n) {
        return v.size() == n && std::isfinite(v[i]) ? num(v[i]) : QString();
    };
    QString out = QString("series,%1,%2,err_low,err_high,band_low,band_high\n")
                      .arg(q(xTitle_.isEmpty() ? "x" : xTitle_), q(yTitle_.isEmpty() ? "y" : yTitle_));
    for (const Series& s : series_)
        for (int i = 0; i < s.x.size(); ++i)
            out += QStringList{q(s.name), cell(s.x, i, s.x.size()), cell(s.y, i, s.x.size()),
                               cell(s.errLo, i, s.x.size()), cell(s.errHi, i, s.x.size()),
                               cell(s.bandLo, i, s.x.size()), cell(s.bandHi, i, s.x.size())}
                       .join(',') + '\n';
    return out;
}

void PlotWidget::mouseMoveEvent(QMouseEvent* e)
{
    hover_ = e->pos();
    hovering_ = true;
    update();
}

void PlotWidget::leaveEvent(QEvent*)
{
    hovering_ = false;
    update();
}

void PlotWidget::contextMenuEvent(QContextMenuEvent* e)
{
    hovering_ = false;
    update();
    QMenu m(this);
    QAction* copy = m.addAction("Copy data as CSV");
    QAction* save = m.addAction("Save image...");
    QAction* a = m.exec(e->globalPos());
    if (a == copy) {
        QGuiApplication::clipboard()->setText(toCsv());
    } else if (a == save) {
        const QString path = QFileDialog::getSaveFileName(this, "Save image", "plot.png", "PNG image (*.png)");
        if (!path.isEmpty()) grab().save(path, "PNG");
    }
}

void PlotWidget::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.fillRect(rect(), Qt::white);
    p.setPen(theme::line);
    p.drawRect(rect().adjusted(0, 0, -1, -1));

    QFont tickF = font(), boldF = font();
    tickF.setPointSizeF(8);
    boldF.setBold(true);
    const QFontMetricsF fb(font()), ft(tickF), fT(boldF);
    constexpr double pad = 8;

    // ---- header: title left, legend right (second row only when both cannot share one)
    double legW = 0, legMaxName = 0;
    int nLeg = 0;
    for (const Series& s : series_) {
        if (s.name.isEmpty()) continue;
        legW += 22 + fb.horizontalAdvance(s.name) + 14;
        legMaxName = std::max(legMaxName, fb.horizontalAdvance(s.name));
        ++nLeg;
    }
    if (nLeg) legW -= 14;
    const double head0 = std::ceil(fT.height()) + 8;
    const bool legendRow2 = nLeg && fT.horizontalAdvance(title_) + legW + 3 * pad > width();
    const double head = head0 + (legendRow2 ? std::ceil(fb.height()) + 2 : 0);
    const double botM = xTickLabels_ ? 9 + ft.height() + (xTitle_.isEmpty() ? 0 : 4 + fb.height()) + 4 : 6.0;
    const double plotH = height() - head - botM;
    if (plotH < 30 || width() < 100) return;

    // ---- ranges. x first (raw), then y over the points that are visible in x.
    auto grow = [](double& lo, double& hi, double v) {
        if (!std::isfinite(v)) return;
        lo = std::min(lo, v);
        hi = std::max(hi, v);
    };
    double xl = 1e300, xh = -1e300;
    if (xAuto_) {
        for (const Series& s : series_)
            for (double v : s.x) grow(xl, xh, v);
        for (const Line& l : vlines_) grow(xl, xh, l.v);
        if (hasMarker_) grow(xl, xh, markerX_);
    } else {
        xl = xLo_;
        xh = xHi_;
    }
    if (xl > xh) xl = 0, xh = 1;
    if (xh - xl < 1e-12 * std::max(1.0, std::abs(xl))) {
        const double d = std::max(1.0, std::abs(xl) * 0.1);
        xl -= d;
        xh += d;
    }
    double yl = 1e300, yh = -1e300;
    if (yAuto_) {
        for (const Series& s : series_) {
            const int n = s.x.size();
            for (int i = 0; i < n; ++i) {
                if (!xAuto_ && !(s.x[i] >= xl && s.x[i] <= xh)) continue;
                grow(yl, yh, s.y[i]);
                if (s.errLo.size() == n) grow(yl, yh, s.errLo[i]);
                if (s.errHi.size() == n) grow(yl, yh, s.errHi[i]);
                if (s.bandLo.size() == n) grow(yl, yh, s.bandLo[i]);
                if (s.bandHi.size() == n) grow(yl, yh, s.bandHi[i]);
            }
        }
        for (const Line& l : hlines_) grow(yl, yh, l.v);
        if (hasMarker_) grow(yl, yh, markerY_);
        if (yl > yh) yl = -1, yh = 1;
        if (yh - yl < 1e-12 * std::max(1.0, std::abs(yl))) {
            const double d = std::max(1.0, std::abs(yl) * 0.1);
            yl -= d;
            yh += d;
        } else {
            const double d = 0.05 * (yh - yl);
            yl -= d;
            yh += d;
        }
    } else {
        yl = yLo_;
        yh = yHi_;
    }

    // ---- axes and plot rectangle
    Frame f;
    f.ya = computeAxis(yl, yh, yAuto_, plotH, false, ft);
    double maxLw = 0;
    for (const QString& s : f.ya.s) maxLw = std::max(maxLw, ft.horizontalAdvance(s));
    const double leftM = std::max(minLeftMargin_, 6 + (yTitle_.isEmpty() ? 0 : std::ceil(fb.height()) + 4) + std::ceil(maxLw) + 9);
    double rightM = 10;
    for (int pass = 0; pass < 2; ++pass) {
        if (width() - leftM - rightM < 40) return;
        f.plot = QRectF(leftM, head, width() - leftM - rightM, plotH);
        f.xa = computeAxis(xl, xh, xAuto_, f.plot.width(), true, ft);
        if (f.xa.v.isEmpty()) break;
        const double tail = (f.xa.hi - f.xa.v.last()) / (f.xa.hi - f.xa.lo) * f.plot.width();
        const double over = std::ceil(ft.horizontalAdvance(f.xa.s.last()) / 2 - tail + 2);
        if (over <= rightM) break;
        rightM = over;
    }
    const QRectF plot = f.plot;

    // ---- grid and tick labels
    p.setFont(tickF);
    for (int i = 0; i < f.xa.v.size(); ++i) {
        const double x = std::round(f.px(f.xa.v[i])) + 0.5;
        p.setPen(kGrid);
        p.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()));
        p.setPen(theme::text);
        if (xTickLabels_) p.drawText(QPointF(x - ft.horizontalAdvance(f.xa.s[i]) / 2, plot.bottom() + 5 + ft.ascent()), f.xa.s[i]);
    }
    for (int i = 0; i < f.ya.v.size(); ++i) {
        const double y = std::round(f.py(f.ya.v[i])) + 0.5;
        p.setPen(kGrid);
        p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
        p.setPen(theme::text);
        p.drawText(QPointF(plot.left() - 6 - ft.horizontalAdvance(f.ya.s[i]), y + (ft.ascent() - ft.descent()) / 2),
                   f.ya.s[i]);
    }
    p.setFont(font());
    p.setPen(theme::text);
    if (!xTitle_.isEmpty())
        p.drawText(QRectF(plot.left(), height() - fb.height() - 4, plot.width(), fb.height()),
                   Qt::AlignHCenter | Qt::AlignVCenter, xTitle_);
    if (!yTitle_.isEmpty()) {
        p.save();
        p.translate(5, plot.center().y());
        p.rotate(-90);
        p.drawText(QRectF(-plot.height() / 2, 0, plot.height(), fb.height()), Qt::AlignCenter, yTitle_);
        p.restore();
    }

    // ---- pixel geometry of the series (also needed to decide the legend place)
    QVector<QVector<QPolygonF>> runs;
    for (const Series& s : series_)
        runs.push_back(pixelRuns(s.x, s.y, s.sorted, s.style != SeriesStyle::Markers, f));

    // Things a legend must not cover.
    QVector<QRectF> obstacles;
    QVector<QRectF> labelBoxes;
    // Does a rectangle touch the drawn data of any series (a segment of a line, a marker)?
    auto hitsData = [&](const QRectF& r) {
        const QRectF q = r.adjusted(-1, -1, 1, 1);
        const QLineF edges[4] = {QLineF(q.topLeft(), q.topRight()), QLineF(q.topRight(), q.bottomRight()),
                                 QLineF(q.bottomRight(), q.bottomLeft()), QLineF(q.bottomLeft(), q.topLeft())};
        for (int k = 0; k < series_.size(); ++k) {
            const bool segs = series_[k].style != SeriesStyle::Markers;
            for (const QPolygonF& run : runs[k])
                for (int i = 0; i < run.size(); ++i) {
                    if (q.contains(run[i])) return true;
                    if (!segs || i == 0) continue;
                    const QLineF seg(run[i - 1], run[i]);
                    for (const QLineF& e : edges)
                        if (seg.intersects(e, nullptr) == QLineF::BoundedIntersection) return true;
                }
        }
        return false;
    };
    // Candidates are tried in order. A marker line label first needs a place that covers no data (avoidData).
    auto placeLabel = [&](const QVector<QRectF>& candidates, bool avoidData = false) {
        const QRectF inner = plot.adjusted(1, 1, -1, -1);
        QRectF pick = candidates.first();
        bool found = false;
        for (int pass = avoidData ? 0 : 1; pass < 2 && !found; ++pass)  // pass 0 also keeps off the data
            for (const QRectF& c : candidates) {
                if (!inner.contains(c)) continue;
                bool clash = pass == 0 && hitsData(c);
                for (const QRectF& b : labelBoxes) clash = clash || b.intersects(c);
                if (!clash) {
                    pick = c;
                    found = true;
                    break;
                }
            }
        if (!found)
            for (const QRectF& c : candidates)
                if (inner.contains(c)) {
                    pick = c;
                    break;
                }
        labelBoxes << pick;
        obstacles << pick;
        return pick;
    };
    auto drawLabel = [&](const QRectF& r, const QString& t, const QColor& c, bool bold) {
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255, 255, 255, 215));
        p.drawRect(r);
        QFont lf = tickF;
        lf.setBold(bold);
        p.setFont(lf);
        p.setPen(c);
        p.drawText(r, Qt::AlignCenter, t);
    };
    auto labelSize = [&](const QString& t, bool bold) {
        QFont lf = tickF;
        lf.setBold(bold);
        return QSizeF(QFontMetricsF(lf).horizontalAdvance(t) + 6, ft.height() + 2);
    };

    // ---- series, marker lines (clipped to the plot)
    p.save();
    p.setClipRect(plot);
    p.setRenderHint(QPainter::Antialiasing);

    for (int k = 0; k < series_.size(); ++k) {  // bands first, under everything
        const Series& s = series_[k];
        const int n = s.x.size();
        if (s.bandLo.size() != n || s.bandHi.size() != n || n == 0) continue;
        QColor fill = s.color;
        fill.setAlpha(45);
        p.setPen(Qt::NoPen);
        p.setBrush(fill);
        QPolygonF up, down;
        auto flush = [&] {
            if (up.size() >= 2) {
                QPolygonF poly = up;
                for (int i = down.size() - 1; i >= 0; --i) poly << down[i];
                p.drawPolygon(poly);
                obstacles << poly.boundingRect();
            }
            up.clear();
            down.clear();
        };
        for (int i = 0; i < n; ++i) {
            if (!std::isfinite(s.x[i]) || !std::isfinite(s.bandLo[i]) || !std::isfinite(s.bandHi[i])) {
                flush();
                continue;
            }
            up << QPointF(f.px(s.x[i]), f.py(s.bandHi[i]));
            down << QPointF(f.px(s.x[i]), f.py(s.bandLo[i]));
        }
        flush();
    }

    QPen markPen(kMarkLine, 1, Qt::DashLine);
    markPen.setCosmetic(true);
    for (const Line& l : vlines_) {
        if (!(l.v >= f.xa.lo && l.v <= f.xa.hi)) continue;
        const double x = std::round(f.px(l.v)) + 0.5;
        p.setPen(markPen);
        p.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()));
        obstacles << QRectF(x - 2, plot.top(), 4, plot.height());
    }
    for (const Line& l : hlines_) {
        if (!(l.v >= f.ya.lo && l.v <= f.ya.hi)) continue;
        const double y = std::round(f.py(l.v)) + 0.5;
        p.setPen(markPen);
        p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
        obstacles << QRectF(plot.left(), y - 2, plot.width(), 4);
    }

    for (int k = 0; k < series_.size(); ++k) {
        const Series& s = series_[k];
        const bool lines = s.style != SeriesStyle::Markers;
        const bool marks = s.style == SeriesStyle::Markers || s.style == SeriesStyle::LineAndMarkers;
        if (lines) {
            QPen pen(s.color, 1.5, s.style == SeriesStyle::Dashed ? Qt::DashLine : Qt::SolidLine, Qt::FlatCap,
                     Qt::BevelJoin);
            p.setPen(pen);
            p.setBrush(Qt::NoBrush);
            for (const QPolygonF& r : runs[k])
                if (r.size() >= 2) p.drawPolyline(r);
        }
        const int n = s.x.size();
        if (s.errLo.size() == n && s.errHi.size() == n) {
            p.setPen(QPen(s.color, 1));
            for (int i = 0; i < n; ++i) {
                if (!std::isfinite(s.x[i]) || !std::isfinite(s.errLo[i]) || !std::isfinite(s.errHi[i])) continue;
                const double x = f.px(s.x[i]), y0 = f.py(s.errLo[i]), y1 = f.py(s.errHi[i]);
                p.drawLine(QPointF(x, y0), QPointF(x, y1));
                p.drawLine(QPointF(x - 4, y0), QPointF(x + 4, y0));
                p.drawLine(QPointF(x - 4, y1), QPointF(x + 4, y1));
                obstacles << QRectF(x - 4, std::min(y0, y1), 8, std::abs(y1 - y0));
            }
        }
        if (marks) {
            p.setPen(QPen(Qt::white, 1));
            p.setBrush(s.color);
            for (const QPolygonF& r : runs[k])
                for (const QPointF& pt : r) p.drawEllipse(pt, kMarkerR, kMarkerR);
        }
    }
    p.restore();

    // ---- marker line labels, then the emphasised point
    p.setRenderHint(QPainter::Antialiasing, false);
    for (const Line& l : vlines_) {
        if (l.label.isEmpty() || !(l.v >= f.xa.lo && l.v <= f.xa.hi)) continue;
        const double x = std::round(f.px(l.v)) + 0.5;
        const QSizeF sz = labelSize(l.label, false);
        // the top end of the line (right of it, then left), the bottom end, then further down from the top
        QVector<QRectF> cand;
        const double yTop = plot.top() + 3, yBottom = plot.bottom() - 3 - sz.height();
        cand << QRectF(QPointF(x + 4, yTop), sz) << QRectF(QPointF(x - 4 - sz.width(), yTop), sz)
             << QRectF(QPointF(x + 4, yBottom), sz) << QRectF(QPointF(x - 4 - sz.width(), yBottom), sz);
        for (int k = 1; k < 8; ++k) {
            const double y = yTop + k * (sz.height() + 2);
            cand << QRectF(QPointF(x + 4, y), sz) << QRectF(QPointF(x - 4 - sz.width(), y), sz);
        }
        drawLabel(placeLabel(cand, true), l.label, theme::text, false);
    }
    for (const Line& l : hlines_) {
        if (l.label.isEmpty() || !(l.v >= f.ya.lo && l.v <= f.ya.hi)) continue;
        const double y = std::round(f.py(l.v)) + 0.5;
        const QSizeF sz = labelSize(l.label, false);
        // the right end of the line (above it, then below), the left end, then further in from the right
        QVector<QRectF> cand;
        const double xl = plot.left() + 4;
        cand << QRectF(QPointF(plot.right() - 4 - sz.width(), y - 2 - sz.height()), sz)
             << QRectF(QPointF(plot.right() - 4 - sz.width(), y + 2), sz) << QRectF(QPointF(xl, y - 2 - sz.height()), sz)
             << QRectF(QPointF(xl, y + 2), sz);
        for (int k = 1; k < 4; ++k) {
            cand << QRectF(QPointF(plot.right() - 4 - sz.width(), y - 2 - sz.height() - k * (sz.height() + 2)), sz);
            cand << QRectF(QPointF(plot.right() - 4 - sz.width(), y + 2 + k * (sz.height() + 2)), sz);
        }
        drawLabel(placeLabel(cand, true), l.label, theme::text, false);
    }
    if (hasMarker_ && markerX_ >= f.xa.lo && markerX_ <= f.xa.hi && markerY_ >= f.ya.lo && markerY_ <= f.ya.hi) {
        const QPointF c(f.px(markerX_), f.py(markerY_));
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(Qt::white, 1.5));
        p.setBrush(theme::accent);
        p.drawEllipse(c, 5.5, 5.5);
        p.setRenderHint(QPainter::Antialiasing, false);
        obstacles << QRectF(c.x() - 6, c.y() - 6, 12, 12);
        if (!markerLabel_.isEmpty()) {
            const QSizeF sz = labelSize(markerLabel_, true);
            drawLabel(placeLabel({QRectF(QPointF(c.x() + 8, c.y() - sz.height() - 4), sz),
                                  QRectF(QPointF(c.x() - 8 - sz.width(), c.y() - sz.height() - 4), sz),
                                  QRectF(QPointF(c.x() + 8, c.y() + 4), sz),
                                  QRectF(QPointF(c.x() - 8 - sz.width(), c.y() + 4), sz)}),
                      markerLabel_, theme::accent, true);
        }
    }

    // ---- axes: black left and bottom, light top and right, small ticks
    p.setPen(QPen(theme::text, 1));
    p.drawLine(QPointF(plot.left() + 0.5, plot.top()), QPointF(plot.left() + 0.5, plot.bottom() + 0.5));
    p.drawLine(QPointF(plot.left(), plot.bottom() + 0.5), QPointF(plot.right(), plot.bottom() + 0.5));
    for (double v : f.xa.v) {
        const double x = std::round(f.px(v)) + 0.5;
        p.drawLine(QPointF(x, plot.bottom()), QPointF(x, plot.bottom() + 3));
    }
    for (double v : f.ya.v) {
        const double y = std::round(f.py(v)) + 0.5;
        p.drawLine(QPointF(plot.left() - 3, y), QPointF(plot.left(), y));
    }
    p.setPen(theme::line);
    p.drawLine(QPointF(plot.left(), plot.top() + 0.5), QPointF(plot.right(), plot.top() + 0.5));
    p.drawLine(QPointF(plot.right() + 0.5, plot.top()), QPointF(plot.right() + 0.5, plot.bottom()));

    // ---- title
    p.setFont(boldF);
    p.setPen(theme::text);
    p.drawText(QPointF(pad, (head0 - fT.height()) / 2 + fT.ascent()), title_);
    p.setFont(font());

    // ---- legend: inside the plot when it covers no data, else above it
    auto swatch = [&](const Series& s, double x, double yc) {
        const bool line = s.style != SeriesStyle::Markers;
        const bool mark = s.style == SeriesStyle::Markers || s.style == SeriesStyle::LineAndMarkers;
        p.setRenderHint(QPainter::Antialiasing);
        if (line) {
            p.setPen(QPen(s.color, 1.5, s.style == SeriesStyle::Dashed ? Qt::DashLine : Qt::SolidLine));
            p.drawLine(QPointF(x, yc), QPointF(x + 18, yc));
        }
        if (mark) {
            p.setPen(QPen(Qt::white, 1));
            p.setBrush(s.color);
            p.drawEllipse(QPointF(x + 9, yc), kMarkerR, kMarkerR);
        }
        p.setRenderHint(QPainter::Antialiasing, false);
    };
    if (nLeg) {
        const double rowH = std::ceil(fb.height()) + 2;
        const QRectF box(plot.right() - 6 - (8 + 22 + legMaxName + 8), plot.top() + 6, 8 + 22 + legMaxName + 8,
                         rowH * nLeg + 6);
        bool inside = !legendAbove_ && !legendRow2 && plot.adjusted(1, 1, -1, -1).contains(box);
        if (inside) {
            const QRectF probe = box.adjusted(-3, -3, 3, 3);
            for (const QRectF& o : obstacles) inside = inside && !o.intersects(probe);
            for (int k = 0; k < series_.size() && inside; ++k) {
                const bool segs = series_[k].style != SeriesStyle::Markers;
                for (const QPolygonF& r : runs[k])
                    for (int i = 0; i < r.size() && inside; ++i) {
                        if (probe.contains(r[i])) inside = false;
                        if (segs && i > 0 && probe.intersects(QRectF(r[i - 1], r[i]).normalized().adjusted(-1, -1, 1, 1)))
                            inside = false;
                    }
            }
        }
        if (inside) {
            p.setPen(theme::line);
            p.setBrush(Qt::white);
            p.drawRect(box);
            double y = box.top() + 3;
            for (const Series& s : series_) {
                if (s.name.isEmpty()) continue;
                swatch(s, box.left() + 8, y + rowH / 2);
                p.setPen(theme::text);
                p.drawText(QPointF(box.left() + 8 + 22, y + 1 + fb.ascent()), s.name);
                y += rowH;
            }
        } else {
            const double yc = legendRow2 ? head0 - 2 + (std::ceil(fb.height()) + 2) / 2.0 : head0 / 2.0;
            double x = width() - pad - legW;
            for (const Series& s : series_) {
                if (s.name.isEmpty()) continue;
                swatch(s, x, yc);
                p.setPen(theme::text);
                p.drawText(QPointF(x + 22, yc + (fb.ascent() - fb.descent()) / 2), s.name);
                x += 22 + fb.horizontalAdvance(s.name) + 14;
            }
        }
    }

    // ---- crosshair and readout for the nearest point
    if (hovering_ && plot.contains(hover_)) {
        p.setPen(QPen(QColor("#808080"), 1, Qt::DashLine));
        p.drawLine(QPointF(hover_.x() + 0.5, plot.top()), QPointF(hover_.x() + 0.5, plot.bottom()));
        p.drawLine(QPointF(plot.left(), hover_.y() + 0.5), QPointF(plot.right(), hover_.y() + 0.5));

        int bs = -1, bi = 0;
        double best = 1e300;
        for (int k = 0; k < series_.size(); ++k) {
            const Series& s = series_[k];
            for (int i = 0; i < s.x.size(); ++i) {
                if (!std::isfinite(s.x[i]) || !std::isfinite(s.y[i])) continue;
                const double dx = f.px(s.x[i]) - hover_.x(), dy = f.py(s.y[i]) - hover_.y();
                if (dx * dx + dy * dy < best) {
                    best = dx * dx + dy * dy;
                    bs = k;
                    bi = i;
                }
            }
        }
        if (bs >= 0) {
            const Series& s = series_[bs];
            const QPointF c(f.px(s.x[bi]), f.py(s.y[bi]));
            p.setRenderHint(QPainter::Antialiasing);
            p.setPen(QPen(theme::text, 1));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(c, 6, 6);
            p.setRenderHint(QPainter::Antialiasing, false);

            auto withUnit = [](const QString& axis, double v, const QString& title) {
                const QString u = unitOf(title);
                return axis + " = " + num(v) + (u.isEmpty() ? QString() : " " + u);
            };
            QStringList lines;
            if (!s.name.isEmpty()) lines << s.name;
            lines << withUnit("x", s.x[bi], xTitle_) << withUnit("y", s.y[bi], yTitle_);
            double w = 0;
            for (const QString& l : lines) w = std::max(w, fb.horizontalAdvance(l));
            const double lh = std::ceil(fb.height()), bw = w + 14 + (s.name.isEmpty() ? 0 : 12), bh = lines.size() * lh + 6;
            double bx = hover_.x() + 12, by = hover_.y() + 12;
            if (bx + bw > plot.right()) bx = hover_.x() - 12 - bw;
            if (by + bh > plot.bottom()) by = hover_.y() - 12 - bh;
            bx = std::max(bx, plot.left() + 2);
            by = std::max(by, plot.top() + 2);
            p.setPen(QColor("#808080"));
            p.setBrush(Qt::white);
            p.drawRect(QRectF(bx, by, bw, bh));
            for (int i = 0; i < lines.size(); ++i) {
                const double ty = by + 3 + i * lh;
                const bool nameRow = i == 0 && !s.name.isEmpty();
                if (nameRow) p.fillRect(QRectF(bx + 5, ty + (lh - 7) / 2, 7, 7), s.color);
                p.setPen(theme::text);
                p.drawText(QPointF(bx + (nameRow ? 17 : 5 + (s.name.isEmpty() ? 0 : 12)), ty + fb.ascent()), lines[i]);
            }
        }
    }
}
