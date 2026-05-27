#include "decision/CCDetermineNextTarget.hpp"

namespace control {

void CCDetermineNextTarget::run(const Input &input, Output &output) {
    const double targetIncRaw = input.targetSpeed + param_.deltaSpeedStep;
    const double targetInc = (targetIncRaw > param_.maxSpeed) ? param_.maxSpeed : targetIncRaw;

    const double targetDecRaw = input.targetSpeed - param_.deltaSpeedStep;
    const double targetDec = (targetDecRaw < param_.minSpeed) ? param_.minSpeed : targetDecRaw;

    const double targetSetRaw = input.currentSpeed;
    const double targetSet = (targetSetRaw < param_.minSpeed) ? param_.minSpeed :
                             ((targetSetRaw > param_.maxSpeed) ? param_.maxSpeed : targetSetRaw);

    output.nextTarget = 
        (input.result == RESULT_R1) ? targetInc :
        (input.result == RESULT_R2) ? targetDec :
        (input.result == RESULT_R4) ? input.lastTargetSpeed :
        (input.result == RESULT_R5) ? targetSet : input.targetSpeed;
}

} // namespace control
