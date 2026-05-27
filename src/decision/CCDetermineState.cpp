#include "decision/CCDetermineState.hpp"

namespace control {

void CCDetermineState::run(const Input &input, Output &output) {
    const bool isStandby = (static_cast<int>(input.systemSubstate) <= 3);
    
    output.result = 
        (input.speedSubstate == SPEED_SUBSTATE_SUITABLE) ? (
            (input.systemSubstate == SYS_SUBSTATE_S0) ? SYS_STATE_S3 : (
            (input.systemSubstate == SYS_SUBSTATE_S1) ? SYS_STATE_S2 : (
            (input.systemSubstate == SYS_SUBSTATE_S2 || input.systemSubstate == SYS_SUBSTATE_S3) ? SYS_STATE_S4 :
            SYS_STATE_S0
            ))
        ) : (
        (input.speedSubstate == SPEED_SUBSTATE_LOW) ? (
            isStandby ? SYS_STATE_S5 : SYS_STATE_S6
        ) : ( // SPEED_SUBSTATE_HIGH
            isStandby ? SYS_STATE_S5 : SYS_STATE_S1
        ));
}

} // namespace control
