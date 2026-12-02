#include "paths.hpp"

#include <QCoreApplication>
#include <QDir>

#ifndef AETHER_MISSIONS_DIR
#error "AETHER_MISSIONS_DIR must be defined by app/CMakeLists.txt"
#endif

namespace paths {
void init()
{
    const QDir data(QCoreApplication::applicationDirPath() + "/data");
    if (data.exists()) qputenv("AETHER_DATA_DIR", QDir::toNativeSeparators(data.absolutePath()).toLocal8Bit());
}

QString missionsDir()
{
    const QDir next(QCoreApplication::applicationDirPath() + "/missions");
    return next.exists() ? next.absolutePath() : QString(AETHER_MISSIONS_DIR);
}

QString demoSpecName(VehicleType t)
{
    switch (t) {
    case VehicleType::Multirotor: return "mission_demo.json";
    case VehicleType::Plane: return "fixedwing_demo.json";
    case VehicleType::Vtol: return "vtol_demo.json";
    }
    return {};
}

QString demoSpecPath(VehicleType t) { return missionsDir() + "/" + demoSpecName(t); }
}  // namespace paths
