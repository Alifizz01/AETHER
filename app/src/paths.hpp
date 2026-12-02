#pragma once
#include <QString>

#include "vehiclemodel.hpp"

namespace paths {
// Call once at start, before anything is loaded: if a folder `data` lies next to the exe, the model
// layer is pointed to it through AETHER_DATA_DIR. Otherwise the model layer uses its compiled-in default.
void init();
// `missions` next to the exe if it exists, otherwise the repo's missions folder (compile definition).
QString missionsDir();
// File name and full path of the demo spec of a vehicle type.
QString demoSpecName(VehicleType t);
QString demoSpecPath(VehicleType t);
}  // namespace paths
