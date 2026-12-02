// Where the data files live (OCV tables, UIUC propeller tables).
#pragma once

#include <filesystem>

namespace aether {

// Environment variable AETHER_DATA_DIR if it is set and not empty, otherwise the repo's data
// folder baked in at build time (compile definition AETHER_DEFAULT_DATA_DIR).
std::filesystem::path data_dir();

}  // namespace aether
