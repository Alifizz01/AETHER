#pragma once
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QHash>
#include <QPointF>
#include <QSizeF>
#include <QStringList>
#include <QVector>

enum class BlockKind { Battery, Bms, Inverter, Motor, Propeller, Airframe, Environment, Scope };

class BlockItem;
class WireItem;

// Fixed block diagram, built through this API only (no editing by the user).
class BlockCanvas : public QGraphicsView {
    Q_OBJECT
public:
    explicit BlockCanvas(QWidget* parent = nullptr);

    void addBlock(const QString& id, const QString& name, BlockKind kind, QPointF pos, QSizeF size = {110, 70});
    // Output on the right side of `fromBlock`, input on the left side of `toBlock`, routed orthogonally.
    // A target left of the source on a lower row is reached through the gap between the rows,
    // any other target left of the source is routed around below.
    // Wire labels may use two lines ("\n").
    void addWire(const QString& wireId, const QString& fromBlock, const QString& toBlock);
    void setWireLabel(const QString& wireId, const QString& text);
    void setBlockBadge(const QString& id, const QString& text);  // empty hides it
    void setBlockFault(const QString& id, bool fault);
    // "id: text" of every block whose badge is not narrower than the block minus 8 px (the self-test wants none)
    QStringList badgeOverflows() const;
    void selectBlock(const QString& id);  // unknown id clears the selection; does not emit blockSelected
    void fitAll();  // scale 0.6 to 1.25, diagram centred
    void clear();
    void zoomIn() { zoomBy(1.25); }
    void zoomOut() { zoomBy(1.0 / 1.25); }
    void setSignalValuesVisible(bool visible);  // wire labels and block badges

signals:
    void blockSelected(const QString& id);
    void blockActivated(const QString& id);

protected:
    void wheelEvent(QWheelEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void mouseDoubleClickEvent(QMouseEvent*) override;

private:
    struct Wire {
        WireItem* item;
        QString from, to;
    };
    void zoomBy(double factor);
    void routeWires();
    void updateSceneRect();

    QGraphicsScene scene_;
    QHash<QString, BlockItem*> blocks_;
    QVector<Wire> wires_;
    QHash<QString, int> wireIndex_;
    bool quiet_ = false;
    bool panning_ = false;
    bool showValues_ = true;
    QPoint lastPos_;
};
