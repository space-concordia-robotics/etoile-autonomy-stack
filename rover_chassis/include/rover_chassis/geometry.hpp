#ifndef ROVER_CHASSIS_GEOMETRY_HPP_
#define ROVER_CHASSIS_GEOMETRY_HPP_

#include "rover_chassis/types.hpp"

namespace rover_chassis {

// Tyre contact patches in the rover_origin frame, measured from the URDF.
// These are mechanical facts. Change them only when the model changes.
constexpr double kWheelRadius = 0.155161888768;
constexpr double kWheelbase = 0.8898;
constexpr double kTrackWidth = 1.0076;
constexpr double kRearAxleX = -0.4449;

constexpr Geometry kRoverGeometry{kWheelbase, kTrackWidth, kRearAxleX, kWheelRadius};

}  // namespace rover_chassis

#endif
