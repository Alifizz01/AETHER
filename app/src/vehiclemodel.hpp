#pragma once
#include "blockcanvas.hpp"
#include "forcediagram.hpp"
#include "propertyinspector.hpp"

#include <QMap>
#include <QPair>
#include <QPointF>
#include <QString>
#include <QStringList>
#include <QVector>
#include <algorithm>
#include <functional>
#include <limits>
#include <memory>
#include <nlohmann/json.hpp>

enum class VehicleType { Multirotor, Plane, Vtol };

// ---------------------------------------------------------------- what a model tells the views
struct NodeDef {  // Model Browser node
    QString id, label, parent;
};
struct BlockDef {
    QString id, name;
    BlockKind kind;
    QPointF pos;
};
struct WireDef {
    QString id, from, to;
};
struct ScopeDef {
    QString title, unit;
    QStringList series;  // record field names
};
struct Layout {
    QVector<NodeDef> nodes;
    QVector<BlockDef> blocks;
    QVector<WireDef> wires;  // order matters: ports are assigned in this order
    QVector<ScopeDef> scopes;
};
struct Warning {
    QString text, block;  // the sim's own warning text, the block id it concerns
};
struct Sample {
    int scope;
    QString series;
    double value;
};
enum class EndState { Flying, Finished, Failed };  // Finished: the mission is complete, Failed: an Error line

struct CurveData {  // fixed wing: pack power and drag power against airspeed
    QVector<double> v, pPack, pDrag;
    double vStall = 0;
    bool hasOp = false;
    double opV = 0, opP = 0;  // present operating point
    bool hasBest = false;     // the two marked speeds below exist (see bestspeeds.hpp)
    double vBestEndurance = 0, pBestEndurance = 0, vBestRange = 0, pBestRange = 0;  // m/s, W (pack power)
};
struct PathData {  // VTOL: altitude against distance flown in cruise
    QVector<double> x, y;  // m, m
    bool hasNow = false;
    double nowX = 0, nowY = 0;
};

// One live vehicle: owns the simulation object of the sim layer and describes it for the views.
// Interface with three implementations (multirotor, fixed wing, VTOL).
class VehicleModel {
public:
    virtual ~VehicleModel() = default;
    virtual VehicleType type() const = 0;
    virtual const Layout& layout() const = 0;

    // ---- simulation
    virtual void reset() = 0;  // full pack, clock to zero, controls kept
    virtual bool canLaunch() const { return false; }
    virtual bool onGround() const { return false; }
    virtual void launch() {}
    virtual void step(double dt) = 0;  // may throw (std::domain_error and others, see the sim headers)
    virtual bool hasRecord() const = 0;
    virtual double time() const = 0;          // s, the sim clock
    virtual double recordTime() const = 0;    // s, time stamp of the last record
    virtual double soc() const = 0;           // 0..1, from the pack
    virtual double enduranceS() const = 0;    // s, NaN when the record has none
    virtual QString status() const = 0;       // the sim's status text
    virtual QString reason() const = 0;       // the sim's reason, "" if none
    virtual EndState endState() const = 0;

    // ---- views (all from the last record)
    virtual QMap<QString, QString> wireLabels() const = 0;
    virtual QMap<QString, QString> badges() const = 0;
    virtual QVector<Warning> warnings() const = 0;
    virtual QVector<Sample> samples() const = 0;
    virtual Sketch sketch() const = 0;
    virtual bool curve(CurveData&) { return false; }  // fixed wing: true when the curve was recomputed
    virtual bool path(PathData&) { return false; }    // VTOL

    // ---- property inspector
    virtual QString nodeTitle(const QString& node) const = 0;
    // spec blocks that belong to a node: (block name in the spec, inspector group title)
    virtual QVector<QPair<QString, QString>> specBlocks(const QString& node) const = 0;
    // spec keys ("block|key") that the controls struct overrides: they are edited as controls, not as spec
    virtual QStringList controlledSpecKeys() const { return {}; }
    virtual QVector<Param> controls(const QString& node) const = 0;  // keys "ctl|<field>"
    virtual QVector<Param> live(const QString& node) const = 0;      // read-only, keys "live|<field>"
    virtual bool setControl(const QString& key, double value) = 0;   // key with or without "ctl|"
    virtual QMap<QString, double> controlValues() const = 0;
    virtual void setSpeedControl(double factor) = 0;                 // the controls struct has a speed field
    virtual QString title() const = 0;                               // spec title, "" if none
};

// The three factories throw (nlohmann::json exceptions, std::invalid_argument, std::runtime_error)
// when the spec cannot build that vehicle.
std::unique_ptr<VehicleModel> makeMultirotor(const nlohmann::json& spec, int rotors);
std::unique_ptr<VehicleModel> makePlane(const nlohmann::json& spec);
std::unique_ptr<VehicleModel> makeVtol(const nlohmann::json& spec);
std::unique_ptr<VehicleModel> makeModel(VehicleType t, const nlohmann::json& spec, int rotors);

// ---------------------------------------------------------------- helpers shared by the models
namespace vm {
constexpr double kPitch = 210, kBlockW = 80, kBlockH = 70;  // diagram grid, px at scale 1

inline BlockDef block(const QString& id, const QString& name, BlockKind k, int col, double y)
{
    return {id, name, k, QPointF(col * kPitch, y)};
}
inline QSizeF blockSize() { return QSizeF(kBlockW, kBlockH); }

// "12.3 V", "-- V" for NaN or infinity
QString fmt(double v, int decimals, const QString& unit = {});
// "u_dc 22.4 V"
QString named(const QString& name, double v, int decimals, const QString& unit = {});
Param liveParam(const QString& key, const QString& label, const QString& unit, double v, int decimals);
// seconds as "12.3 min" or "-- min"
QString minutes(double s);
inline double nan() { return std::numeric_limits<double>::quiet_NaN(); }
}  // namespace vm

// Table of the controls of one controls struct: label, unit, limits, and where they show.
template <class C>
class ControlTable {
public:
    void add(const QString& key, const QString& node, const QString& group, const QString& label, const QString& unit,
             double min, double max, int decimals, double C::*member)
    {
        add(key, node, group, label, unit, min, max, decimals, [member](const C& c) { return c.*member; },
            [member](C& c, double v) { c.*member = v; });
    }
    void add(const QString& key, const QString& node, const QString& group, const QString& label, const QString& unit,
             double min, double max, int decimals, std::function<double(const C&)> get,
             std::function<void(C&, double)> set)
    {
        defs_.push_back({key, node, group, label, unit, min, max, decimals, std::move(get), std::move(set)});
    }
    QVector<Param> params(const C& c, const QString& node) const
    {
        QVector<Param> out;
        for (const Def& d : defs_)
            if (d.node == node)
                out.push_back(Param{"ctl|" + d.key, d.label, d.unit, d.group, d.get(c), d.min, d.max, d.decimals, false});
        return out;
    }
    bool set(C& c, QString key, double v) const
    {
        if (key.startsWith("ctl|")) key = key.mid(4);
        for (const Def& d : defs_)
            if (d.key == key) {
                d.set(c, std::min(std::max(v, d.min), d.max));
                return true;
            }
        return false;
    }
    QMap<QString, double> values(const C& c) const
    {
        QMap<QString, double> m;
        for (const Def& d : defs_) m.insert(d.key, d.get(c));
        return m;
    }

private:
    struct Def {
        QString key, node, group, label, unit;
        double min, max;
        int decimals;
        std::function<double(const C&)> get;
        std::function<void(C&, double)> set;
    };
    QVector<Def> defs_;
};
