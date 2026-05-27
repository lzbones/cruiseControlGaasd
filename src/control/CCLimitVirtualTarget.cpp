#include "control/CCLimitVirtualTarget.hpp"

namespace control {

void CCLimitVirtualTarget::run(const Input &input, Output &output) {
    const double limitUpper = input.targetSpeed + param_.maxOffset;
    output.result = (input.virtualTarget > limitUpper) ? limitUpper : input.virtualTarget;
}

} // namespace control
