#include "studytab.hpp"

#include "theme.hpp"

#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QScrollArea>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

QString num(double v, int decimals, const QString& unit)
{
    const QString n = std::isfinite(v) ? QString::number(v, 'f', decimals) : QString("--");
    return unit.isEmpty() ? n : n + " " + unit;
}

namespace {
constexpr double kLeftMargin = 64;  // px, aligns the plot areas of one stack

QTableWidget* makeTable(const StudyTable& t)
{
    auto* w = new QTableWidget(t.rows.size(), t.header.size());
    w->setHorizontalHeaderLabels(t.header);
    w->verticalHeader()->hide();
    w->verticalHeader()->setDefaultSectionSize(20);
    w->horizontalHeader()->setHighlightSections(false);
    w->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    w->horizontalHeader()->setStretchLastSection(false);
    w->setEditTriggers(QAbstractItemView::NoEditTriggers);
    w->setSelectionMode(QAbstractItemView::NoSelection);
    w->setFocusPolicy(Qt::NoFocus);
    w->setShowGrid(false);
    w->setAlternatingRowColors(true);
    w->setFrameShape(QFrame::StyledPanel);
    w->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    for (int r = 0; r < t.rows.size(); ++r)
        for (int c = 0; c < t.header.size() && c < t.rows[r].size(); ++c) {
            auto* it = new QTableWidgetItem(t.rows[r][c]);
            const bool text = c == 0 || QStringList{"Quantity", "Where", "Remark", "Verdict"}.contains(t.header[c]);
            it->setTextAlignment((text ? Qt::AlignLeft : Qt::AlignRight) | Qt::AlignVCenter);
            w->setItem(r, c, it);
        }
    w->resizeColumnsToContents();
    int width = 2 * w->frameWidth() + 2;
    for (int c = 0; c < t.header.size(); ++c) {
        w->setColumnWidth(c, w->columnWidth(c) + 16);
        width += w->columnWidth(c);
    }
    w->setFixedWidth(width);  // as wide as its text: numbers stay next to their header
    return w;
}

QWidget* titled(const QString& title, QWidget* body)
{
    auto* box = new QWidget;
    auto* v = new QVBoxLayout(box);
    v->setContentsMargins(0, 0, 0, 0);
    v->setSpacing(2);
    if (!title.isEmpty()) {
        auto* l = new QLabel(title);
        QFont f = l->font();
        f.setBold(true);
        l->setFont(f);
        v->addWidget(l);
    }
    v->addWidget(body, 1, body->minimumWidth() == body->maximumWidth() ? Qt::AlignLeft : Qt::Alignment());
    return box;
}

void fitHeight(QTableWidget* w)
{
    const int h = w->horizontalHeader()->height() + w->rowCount() * 20 + 2 * w->frameWidth() + 2;
    w->setFixedHeight(h);
}
}  // namespace

StudyTab::StudyTab(const StudyResult& r, QWidget* parent) : QWidget(parent), result_(r)
{
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    outer->addWidget(scroll);

    auto* body = new QWidget;
    auto* v = new QVBoxLayout(body);
    v->setContentsMargins(8, 6, 8, 8);
    v->setSpacing(4);
    scroll->setWidget(body);

    auto* note = new QLabel(r.note);
    v->addWidget(note);
    if (!r.caution.isEmpty()) {
        auto* c = new QLabel(r.caution);
        QFont f = c->font();
        f.setBold(true);
        c->setFont(f);
        v->addWidget(c);
    }

    for (int i = 0; i < r.plots.size(); ++i) {
        const StudyPlot& sp = r.plots[i];
        const bool last = i + 1 == r.plots.size() || r.plots[i + 1].xTitle != sp.xTitle;
        auto* pw = new PlotWidget(sp.title);
        pw->setMinimumHeight(last ? 104 : 64);
        pw->setAxisTitles(last ? sp.xTitle : QString(), QString());
        pw->setXTickLabels(last);
        pw->setMinLeftMargin(kLeftMargin);
        for (const StudySeries& s : sp.series) {
            const int k = pw->addSeries(s.name, s.style);
            pw->setData(k, s.x, s.y);
            if (!s.bandLo.isEmpty()) pw->setBand(k, s.bandLo, s.bandHi);
        }
        for (const auto& l : sp.vlines) pw->addVLine(l.first, l.second);
        for (const auto& l : sp.hlines) pw->addHLine(l.first, l.second);
        if (sp.xHi > sp.xLo) pw->setXRange(sp.xLo, sp.xHi);
        if (sp.yHi > sp.yLo) {
            pw->setYRange(sp.yLo, sp.yHi);
        } else {  // quantities that start near zero get a zero baseline instead of a rounded negative axis
            double lo = 1e300, hi = -1e300;
            for (const StudySeries& s : sp.series)
                for (double y : s.y)
                    if (std::isfinite(y)) {
                        lo = std::min(lo, y);
                        hi = std::max(hi, y);
                    }
            if (lo >= 0 && hi > 0 && lo < 0.25 * hi) pw->setYRange(0, hi * 1.08);
        }
        plots_.push_back(pw);
        v->addWidget(pw, last ? 7 : 5);
    }

    if (!r.readout.rows.isEmpty() || !r.perSignal.rows.isEmpty()) {  // key numbers and per-signal summary side by side
        auto* row = new QHBoxLayout;
        row->setSpacing(16);
        if (!r.readout.rows.isEmpty()) {
            QTableWidget* t = makeTable(r.readout);
            fitHeight(t);
            row->addWidget(titled(r.readout.title, t), 0, Qt::AlignTop);
        }
        if (!r.perSignal.rows.isEmpty()) {
            QTableWidget* t = makeTable(r.perSignal);
            fitHeight(t);
            row->addWidget(titled(r.perSignal.title, t), 0, Qt::AlignTop);
        }
        row->addStretch(1);
        v->addLayout(row);
    }
    if (!r.report.isEmpty()) {
        auto* text = new QPlainTextEdit(r.report);
        text->setReadOnly(true);
        text->setLineWrapMode(QPlainTextEdit::NoWrap);
        text->setFont(QFont("Consolas", 9));
        text->setFixedHeight(120);
        v->addWidget(titled("Report", text));
    }
    v->addStretch(0);
}
