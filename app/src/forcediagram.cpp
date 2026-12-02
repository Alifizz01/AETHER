#include "forcediagram.hpp"

#include "theme.hpp"

#include <QPainter>
#include <QPolygonF>
#include <algorithm>
#include <cmath>

namespace {
// Same palette as the plots.
const QColor kColors[] = {QColor("#1b6ec2"), QColor("#c8461e"), QColor("#2e8b57"),
                          QColor("#8a4fb0"), QColor("#b8860b"), QColor("#00838f")};

QPen pen(const QColor& c, double w)
{
    QPen p(c, w);
    p.setCosmetic(true);
    p.setJoinStyle(Qt::MiterJoin);
    return p;
}

void drawArrow(QPainter& p, QPointF from, QPointF to, const QColor& c, double width)
{
    const double len = std::hypot(to.x() - from.x(), to.y() - from.y());
    if (len < 1) return;
    const QPointF u((to.x() - from.x()) / len, (to.y() - from.y()) / len), n(-u.y(), u.x());
    const double head = std::min(10.0, len);
    p.setPen(pen(c, width));
    p.drawLine(from, to - u * head * 0.5);
    p.setPen(Qt::NoPen);
    p.setBrush(c);
    p.drawPolygon(QPolygonF({to, to - u * head + n * head * 0.35, to - u * head - n * head * 0.35}));
    p.setBrush(Qt::NoBrush);
}

// The text sits beyond the tip, on the side the arrow points to.
void drawTipLabel(QPainter& p, QPointF tip, QPointF dir, const QString& text)
{
    const QFontMetricsF fm(p.font());
    const QRectF tb = fm.boundingRect(text);
    const double w = tb.width() + 2, h = fm.height();
    QPointF topLeft;
    if (std::abs(dir.x()) > 0.5)  // mostly horizontal
        topLeft = QPointF(dir.x() > 0 ? tip.x() + 5 : tip.x() - 5 - w, tip.y() - h / 2 + (dir.y() < 0 ? -h / 2 : 0));
    else
        topLeft = QPointF(tip.x() - w / 2, dir.y() < 0 ? tip.y() - 3 - h : tip.y() + 3);
    p.setPen(theme::text);
    p.drawText(QRectF(topLeft, QSizeF(w, h)), Qt::AlignCenter, text);
}
}  // namespace

ForceDiagram::ForceDiagram(QWidget* parent) : QWidget(parent)
{
    setAutoFillBackground(true);
    QPalette pal = palette();
    pal.setColor(QPalette::Window, Qt::white);
    setPalette(pal);
    setMinimumSize(320, 200);
}

void ForceDiagram::setSketch(const Sketch& s)
{
    sketch_ = s;
    update();
}

void ForceDiagram::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const Sketch& s = sketch_;
    const QPointF c(width() / 2.0, height() / 2.0 + 6);

    // Body outline, in body coordinates (x forward or right, y up, units px), rotated about the centre of gravity.
    p.save();
    p.translate(c);
    p.rotate(-s.pitchDeg);  // the screen y axis points down
    p.scale(1, -1);
    p.setPen(pen(Qt::black, 1.5));
    p.setBrush(Qt::NoBrush);
    if (s.body == Sketch::Aircraft) {
        p.drawPolygon(QPolygonF({{62, 0}, {42, 8}, {-45, 5}, {-62, 5}, {-62, -5}, {-45, -5}, {42, -8}}));
        p.drawPolygon(QPolygonF({{-62, 5}, {-70, 22}, {-54, 5}}));  // fin
        p.drawEllipse(QPointF(4, 0), 22, 2.5);                       // wing section
    } else {
        p.drawRect(QRectF(-14, -7, 28, 14));                         // body
        p.drawLine(QPointF(-14, 4), QPointF(-72, 4));                // arms
        p.drawLine(QPointF(14, 4), QPointF(72, 4));
        for (double x : {-72.0, 72.0}) {                             // masts and rotor discs
            p.drawLine(QPointF(x, 4), QPointF(x, 14));
            p.drawLine(QPointF(x - 16, 14), QPointF(x + 16, 14));
        }
    }
    p.restore();

    // Force arrows to one common scale: the longest arrow gets the room that is free around the body.
    double maxF = 0;
    for (const SketchArrow& a : s.arrows) maxF = std::max(maxF, std::hypot(a.fx, a.fy));
    const double room = std::max(40.0, std::min(width() / 2.0 - 130, height() / 2.0 - 50));
    pxPerN_ = maxF > 1e-9 ? room / maxF : 0;
    QFont f = p.font();
    f.setPointSizeF(9);
    p.setFont(f);
    const double pitch = s.pitchDeg * 3.14159265358979 / 180.0;
    const QPointF bodyX(std::cos(pitch), -std::sin(pitch));  // the body axis on the screen
    for (const SketchArrow& a : s.arrows) {
        const double n = std::hypot(a.fx, a.fy);
        if (n < 1e-6 || pxPerN_ <= 0) continue;
        const QPointF dir(a.fx / n, -a.fy / n);  // screen coordinates
        const QPointF from = c + bodyX * a.originPx, tip = from + dir * (n * pxPerN_);
        drawArrow(p, from, tip, kColors[a.colour % 6], 2);
        // A short arrow ends inside the outline: its label then sits just outside the outline, on the line of the arrow.
        const double half = s.body == Sketch::Aircraft ? 72.0 : 80.0, high = s.body == Sketch::Aircraft ? 26.0 : 20.0;
        const double clear = 1.0 / std::sqrt((dir.x() * dir.x()) / (half * half) + (dir.y() * dir.y()) / (high * high)) + 8;
        const double reach = std::hypot(tip.x() - c.x(), tip.y() - c.y());
        const QPointF at = reach >= clear ? tip : c + dir * clear;
        drawTipLabel(p, at, dir, QString("%1 %2 N").arg(a.name).arg(n, 0, 'f', n < 10 ? 2 : 1));
    }
    p.setBrush(Qt::black);
    p.setPen(Qt::NoPen);
    p.drawEllipse(c, 2.5, 2.5);  // centre of gravity

    if (s.hasWind) {  // not a force: a fixed-length marker with the speed
        drawArrow(p, QPointF(s.windToRight ? 24 : 84, 40), QPointF(s.windToRight ? 84 : 24, 40), kColors[4], 2);
        p.setPen(theme::text);
        p.drawText(QRectF(24, 46, 160, 16), Qt::AlignLeft | Qt::AlignVCenter,
                   QString("%1 %2 m/s").arg(s.windName).arg(s.windMs, 0, 'f', 1));
    }
    p.setPen(theme::text);
    p.drawText(QRectF(12, 8, width() - 24, 18), Qt::AlignLeft | Qt::AlignVCenter, s.caption);
    const QString scale = pxPerN_ > 0 ? QString("1 N = %1 px").arg(pxPerN_, 0, 'f', pxPerN_ < 10 ? 2 : 1)
                                      : QString("no force");
    p.drawText(QRectF(12, height() - 26, 200, 18), Qt::AlignLeft | Qt::AlignVCenter, scale);
}
