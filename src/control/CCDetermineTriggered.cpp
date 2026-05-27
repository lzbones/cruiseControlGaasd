#include "control/CCDetermineTriggered.hpp"

namespace control {

void CCDetermineTriggered::run(const Input &input, Output &output) {
    // === MBD_AUTO_GEN_BEGIN [CCDetermineTriggered] ===
    const double tempTimer = (input.cooldownTimer > 0.0) ? 
        ((input.cooldownTimer - input.dt < 0.0) ? 0.0 : input.cooldownTimer - input.dt) : 0.0;
    const double currentTimerForCheck = input.isNewControlSession ? 0.0 : tempTimer;

    typename CCCheckTargetChange::Input chgInput{
      .currentAcceleration = input.currentAcceleration,
      .cooldownTimer = currentTimerForCheck
    };
    typename CCCheckTargetChange::Output chgOutput;
    sub_.checkTargetChange.run(chgInput, chgOutput);

    const bool isTargetChangeInstant = !input.isNewControlSession && chgOutput.result;
    const bool speedConditionMet = (input.currentSpeed < input.targetSpeed);
    
    output.isTriggered = !input.pauseControl && isTargetChangeInstant && speedConditionMet;
    // === MBD_AUTO_GEN_END [CCDetermineTriggered] ===
}

void CCDetermineTriggered::setParam(const Param &param) {
    param_ = param;
    sub_.checkTargetChange.setParam(CCCheckTargetChange::Param{.delta = param.delta});
}

} // namespace control
