#ifndef ROVER_CHASSIS_SIGNS_HPP_
#define ROVER_CHASSIS_SIGNS_HPP_

#include "rover_chassis/types.hpp"

namespace rover_chassis {

struct JointSigns {
  Wheels wheel;
  Wheels steering;
};

// Body-frame and joint-frame values differ only by a ±1 sign. The same
// multiply converts in either direction.
bool apply_signs(const Wheels& input, const Wheels& signs, Wheels* output);
bool signs_ok(const Wheels& signs);

}  // namespace rover_chassis

#endif
