#include "rover_chassis/signs.hpp"

#include "helpers/helpers.hpp"

#include <cmath>

namespace rover_chassis {
namespace {

constexpr double kSignTolerance = 1.0e-6;

}  // namespace

bool signs_ok(const Wheels& signs) {
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (!helpers::finite(signs[i]) || std::abs(std::abs(signs[i]) - 1.0) > kSignTolerance) {
      return false;
    }
  }
  return true;
}

bool apply_signs(const Wheels& input, const Wheels& signs, Wheels* output) {
  if (output == nullptr || !signs_ok(signs)) {
    return false;
  }
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (!helpers::finite(input[i])) {
      return false;
    }
    (*output)[i] = signs[i] * input[i];
  }
  return true;
}

}  // namespace rover_chassis
