#include "control/CCCheckTargetChange.hpp"
#include "math/math_utils.hpp"

namespace control {

void CCCheckTargetChange::run(const Input &input, Output &output) {
    const bool cooldownActive = (input.cooldownTimer > 0.0);
    const bool isFlat = (control::math::absVal(input.currentAcceleration) < param_.delta);
    output.result = cooldownActive ? false : isFlat;
}

} // namespace control
