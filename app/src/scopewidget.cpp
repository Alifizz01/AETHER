#include "scopewidget.hpp"

#include "plotwidget.hpp"

#include <QGridLayout>
#include <QVBoxLayout>
#include <algorithm>

ScopeWidget::ScopeWidget(const QString& title, const QString& yUnit, QWidget* parent)
    : QWidget(parent), plot_(new PlotWidget(title, this))
{
    auto* l = new QVBoxLayout(this);
    l->setContentsMargins(0, 0, 0, 0);
    l->addWidget(plot_);
    plot_->setAxisTitles("Time (s)", yUnit);
    plot_->setLegendAbove(true);  // live data: keep the legend where it is
    setMinimumSize(220, 100);
    updateRange();
}

void ScopeWidget::addSeries(const QString& name)
{
    if (tracks_.contains(name)) return;
    tracks_.insert(name, {plot_->addSeries(name), 0, -1e300});
}

void ScopeWidget::append(const QString& name, double t, double y)
{
    addSeries(name);
    Track& k = tracks_[name];
    if (t < k.last) {  // time restarted
        plot_->setData(k.index, {}, {});
        k.last = -1e300;
    }
    if (k.last == -1e300) k.first = t;
    plot_->appendPoint(k.index, t, y);
    k.last = t;
    // Drop data older than 1.5 windows, in batches.
    if (t - k.first > 1.5 * window_) {
        plot_->trimBefore(k.index, t - window_);
        k.first = t - window_;
    }
    updateRange();
}

void ScopeWidget::clearData()
{
    plot_->clearSeriesData();
    for (Track& k : tracks_) k.last = -1e300;
    updateRange();
}

void ScopeWidget::setWindowSeconds(double s)
{
    window_ = std::max(0.1, s);
    updateRange();
}

void ScopeWidget::updateRange()
{
    double tmax = 0;
    for (const Track& k : tracks_) tmax = std::max(tmax, k.last);
    const double x0 = tmax <= window_ ? 0.0 : tmax - window_;
    plot_->setXRange(x0, x0 + window_);
}

ScopePanel::ScopePanel(QWidget* parent) : QWidget(parent)
{
    auto* g = new QGridLayout(this);
    g->setContentsMargins(4, 4, 4, 4);
    g->setSpacing(4);
}

ScopeWidget* ScopePanel::addScope(const QString& title, const QString& yUnit)
{
    auto* s = new ScopeWidget(title, yUnit, this);
    const int n = scopes_.size();
    static_cast<QGridLayout*>(layout())->addWidget(s, n / 2, n % 2);
    scopes_.push_back(s);
    return s;
}

void ScopePanel::removeAll()
{
    for (ScopeWidget* s : scopes_) delete s;
    scopes_.clear();
}

void ScopePanel::clearAll()
{
    for (ScopeWidget* s : scopes_) s->clearData();
}
