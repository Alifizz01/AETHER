#include "aether/data.hpp"

#include <cstdlib>

#ifndef AETHER_DEFAULT_DATA_DIR
#define AETHER_DEFAULT_DATA_DIR "data"
#endif

namespace aether {

std::filesystem::path data_dir() {
    const char* env = std::getenv("AETHER_DATA_DIR");
    if (env != nullptr && env[0] != '\0') return std::filesystem::path(env);
    return std::filesystem::path(AETHER_DEFAULT_DATA_DIR);
}

}  // namespace aether
