#include "control/CCCalcSpeedError.hpp"

namespace control {

void CCCalcSpeedError::run(const Input &input, Output &output) {
  output.speedError = input.virtualTarget - input.currentSpeed;
}

} // namespace control
