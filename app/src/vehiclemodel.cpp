#include "vehiclemodel.hpp"

#include <cmath>

namespace vm {
QString fmt(double v, int decimals, const QString& unit)
{
    const QString num = std::isfinite(v) ? QString::number(v, 'f', decimals) : QString("--");
    return unit.isEmpty() ? num : num + " " + unit;
}

QString named(const QString& name, double v, int decimals, const QString& unit)
{
    return name + " " + fmt(v, decimals, unit);
}

Param liveParam(const QString& key, const QString& label, const QString& unit, double v, int decimals)
{
    Param p;
    p.key = "live|" + key;
    p.label = label;
    p.unit = unit;
    p.group = "Live values";
    p.hasValue = std::isfinite(v);  // no record yet, or no finite value: the inspector shows "--"
    p.value = p.hasValue ? v : 0;
    p.min = -1e9;
    p.max = 1e9;
    p.decimals = decimals;
    p.readOnly = true;
    return p;
}

QString minutes(double s) { return std::isfinite(s) ? QString::number(s / 60.0, 'f', 1) + " min" : QString("-- min"); }
}  // namespace vm

std::unique_ptr<VehicleModel> makeModel(VehicleType t, const nlohmann::json& spec, int rotors)
{
    switch (t) {
    case VehicleType::Multirotor: return makeMultirotor(spec, rotors);
    case VehicleType::Plane: return makePlane(spec);
    case VehicleType::Vtol: return makeVtol(spec);
    }
    return nullptr;
}
