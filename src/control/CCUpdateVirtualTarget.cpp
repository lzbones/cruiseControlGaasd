#include "control/CCUpdateVirtualTarget.hpp"

namespace control {

void CCUpdateVirtualTarget::run(const Input &input, Output &output) {
    output.result = input.virtualTargetSpeed + param_.rho * input.targetDeviation;
}

} // namespace control
