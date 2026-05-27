#include "control/CCCalcTargetDeviation.hpp"

namespace control {

void CCCalcTargetDeviation::run(const Input &input, Output &output) {
  output.deviation = input.targetSpeed - input.currentSpeed;
}

} // namespace control
