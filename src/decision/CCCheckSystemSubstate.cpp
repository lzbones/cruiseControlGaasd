#include "decision/CCCheckSystemSubstate.hpp"

namespace control {

void CCCheckSystemSubstate::run(const Input &input, Output &output) {
    const int b2 = input.controlActive ? 1 : 0;
    const int b1 = input.isThrottlePressed ? 1 : 0;
    const int b0 = input.hasHistoryTarget ? 1 : 0;
    
    const int j = (b2 << 2) | (b1 << 1) | b0;
    output.result = static_cast<SystemSubstate>(j);
}

} // namespace control
