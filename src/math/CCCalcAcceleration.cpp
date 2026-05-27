#include "math/CCCalcAcceleration.hpp"

namespace control {

void CCCalcAcceleration::run(const Input &input, Output &output) {
  output.acceleration = (input.dt <= 1e-6) ? 0.0 : ((input.currentSpeed - state_.lastSpeed) / input.dt);
  state_.lastSpeed = input.currentSpeed;
}

} // namespace control
