#pragma once
#include <QString>
#include <QVector>
#include <QWidget>

// One force of the free-body sketch. fx to the right and fy up, in N.
// colour indexes the plot palette: 0 blue, 1 orange, 2 green, 3 purple, 4 gold, 5 teal.
struct SketchArrow {
    QString name;
    double fx = 0, fy = 0;
    int colour = 0;
    // simplification: where the arrow starts, in px along the body axis from the centre of gravity. Parallel forces
    // (rotor thrust and wing lift) are drawn from different points so that they do not lie on top of each other.
    double originPx = 0;
};

struct Sketch {
    enum Body { Multirotor, Aircraft } body = Multirotor;
    double pitchDeg = 0;  // body rotation, counter-clockwise on the screen is positive
    QVector<SketchArrow> arrows;
    bool hasWind = false;
    double windMs = 0;         // m/s
    bool windToRight = true;   // the direction the air moves on the screen
    QString windName = "Wind";
    QString caption;
};

// Engineering sketch of the forces on the vehicle, side view: a plain outline at its real attitude
// and force arrows to scale. No shading, no perspective.
class ForceDiagram : public QWidget {
    Q_OBJECT
public:
    explicit ForceDiagram(QWidget* parent = nullptr);
    void setSketch(const Sketch& s);
    const Sketch& sketch() const { return sketch_; }
    double pxPerNewton() const { return pxPerN_; }  // of the last paint, 0 before the first

protected:
    void paintEvent(QPaintEvent*) override;

private:
    Sketch sketch_;
    double pxPerN_ = 0;
};
