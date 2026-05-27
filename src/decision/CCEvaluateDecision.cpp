#include "decision/CCEvaluateDecision.hpp"

namespace control {

void CCEvaluateDecision::run(const Input &input, Output &output) {
    output.result = 
        (input.determinedState == SYS_STATE_S6 && input.lowSpeedTimer >= param_.lowSpeedTimeout) ? RESULT_R7 :
        (input.driverCommand == COMMAND_INC) ? (
            (input.determinedState == SYS_STATE_S0) ? RESULT_R1 :
            (input.determinedState == SYS_STATE_S1) ? RESULT_R3 :
            (input.determinedState == SYS_STATE_S2) ? RESULT_R4 :
            (input.determinedState == SYS_STATE_S3 || input.determinedState == SYS_STATE_S4) ? RESULT_R5 :
            (input.determinedState == SYS_STATE_S5) ? RESULT_R6 :
            (input.determinedState == SYS_STATE_S6) ? RESULT_R7 : RESULT_NONE
        ) :
        (input.driverCommand == COMMAND_DEC) ? (
            (input.determinedState == SYS_STATE_S0) ? RESULT_R2 :
            (input.determinedState == SYS_STATE_S1) ? RESULT_R3 :
            (input.determinedState == SYS_STATE_S2) ? RESULT_R6 :
            (input.determinedState == SYS_STATE_S3 || input.determinedState == SYS_STATE_S4) ? RESULT_R5 :
            (input.determinedState == SYS_STATE_S5) ? RESULT_R6 :
            (input.determinedState == SYS_STATE_S6) ? RESULT_R7 : RESULT_NONE
        ) :
        (input.driverCommand == COMMAND_CANCEL) ? RESULT_R6 :
        (input.driverCommand == COMMAND_BRAKE) ? RESULT_R6 :
        (input.driverCommand == COMMAND_EXIT) ? RESULT_R8 : RESULT_NONE;
}

} // namespace control
