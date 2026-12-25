#pragma once

#include <limits>

#include <hardware_interface/loaned_state_interface.hpp>

namespace sura_sensors
{

/// Value of a state interface, or NaN if it could not be read in this cycle.
inline double state_value(const hardware_interface::LoanedStateInterface & interface)
{
  return interface.get_optional().value_or(std::numeric_limits<double>::quiet_NaN());
}

}  // namespace sura_sensors
