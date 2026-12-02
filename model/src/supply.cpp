#include "aether/supply.hpp"

#include <stdexcept>

namespace aether {

double Supply::mass_kg(double /*packaging_factor*/) const {
    throw std::logic_error("Supply.mass_kg is a float attribute in the Python model, not a method");
}

}  // namespace aether
