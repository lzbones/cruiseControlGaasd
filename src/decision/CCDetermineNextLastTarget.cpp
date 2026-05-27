#include "decision/CCDetermineNextLastTarget.hpp"

namespace control {

void CCDetermineNextLastTarget::run(const Input &input, Output &output) {
    const bool isCurrentlyActive = (input.determinedState == SYS_STATE_S0 || input.determinedState == SYS_STATE_S1 || input.determinedState == SYS_STATE_S6);
    const bool isExit = (input.result == RESULT_R6 || input.result == RESULT_R7 || input.result == RESULT_R8);
    output.nextLastTarget = (isExit && isCurrentlyActive) ? input.targetSpeed : input.lastTargetSpeed;
}

} // namespace control
