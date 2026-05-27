#include "control/CCCalcControlTorque.hpp"
#include "math/math_utils.hpp"

namespace control {

void CCCalcControlTorque::run(const Input &input, Output &output) {
    const double rawTorque = param_.Kp * input.speedError;
    output.torque = control::math::clampVal(rawTorque, param_.minTorque, param_.maxTorque);
}

} // namespace control
