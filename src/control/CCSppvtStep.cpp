#include "control/CCSppvtStep.hpp"

namespace control {

void CCSppvtStep::run(const Input &input, Output &output) {
  // === MBD_AUTO_GEN_BEGIN [CCSppvtStep] ===
  // 1. Determine triggered
  typename CCDetermineTriggered::Input trigInput{
    .isNewControlSession = input.isNewControlSession,
    .cooldownTimer = state_.cooldownTimer,
    .dt = input.dt,
    .currentAcceleration = input.currentAcceleration,
    .currentSpeed = input.currentSpeed,
    .targetSpeed = input.targetSpeed,
    .pauseControl = input.pauseControl
  };
  typename CCDetermineTriggered::Output trigOutput;
  sub_.determineTriggered.run(trigInput, trigOutput);

  // 2. Determine next values
  typename CCDetermineNextCooldownTimer::Input cdInput{
    .isNewControlSession = input.isNewControlSession,
    .cooldownTimer = state_.cooldownTimer,
    .dt = input.dt,
    .isTriggered = trigOutput.isTriggered
  };
  typename CCDetermineNextCooldownTimer::Output cdOutput;
  sub_.determineNextCooldownTimer.run(cdInput, cdOutput);

  typename CCDetermineNextVirtualTarget::Input vtInput{
    .isNewControlSession = input.isNewControlSession,
    .targetSpeed = input.targetSpeed,
    .currentSpeed = input.currentSpeed,
    .virtualTargetSpeed = state_.virtualTargetSpeed,
    .isTriggered = trigOutput.isTriggered
  };
  typename CCDetermineNextVirtualTarget::Output vtOutput;
  sub_.determineNextVirtualTarget.run(vtInput, vtOutput);

  typename CCDetermineNextStepIndex::Input stepInput{
    .isNewControlSession = input.isNewControlSession,
    .stepIndex = state_.stepIndex,
    .isTriggered = trigOutput.isTriggered
  };
  typename CCDetermineNextStepIndex::Output stepOutput;
  sub_.determineNextStepIndex.run(stepInput, stepOutput);

  // 3. Update states
  state_.cooldownTimer = input.pauseControl ? state_.cooldownTimer : cdOutput.nextTimer;
  state_.virtualTargetSpeed = input.pauseControl ? state_.virtualTargetSpeed : vtOutput.nextTarget;
  state_.stepIndex = input.pauseControl ? state_.stepIndex : stepOutput.nextIndex;
  state_.controlActive = input.pauseControl ? false : (input.isNewControlSession ? true : state_.controlActive);

  // 4. Determine torque
  typename CCDetermineTorqueCommand::Input torqueInput{
    .virtualTargetSpeed = state_.virtualTargetSpeed,
    .currentSpeed = input.currentSpeed,
    .pauseControl = input.pauseControl
  };
  typename CCDetermineTorqueCommand::Output torqueOutput;
  sub_.determineTorqueCommand.run(torqueInput, torqueOutput);

  output.torqueCommand = torqueOutput.torqueCommand;
  output.activeVirtualTarget = input.pauseControl ? 0.0 : state_.virtualTargetSpeed;
  // === MBD_AUTO_GEN_END [CCSppvtStep] ===
}

void CCSppvtStep::setParam(const Param &param) {
  param_ = param;
  sub_.determineTriggered.setParam(CCDetermineTriggered::Param{.delta = param.delta});
  sub_.determineNextCooldownTimer.setParam(CCDetermineNextCooldownTimer::Param{.cooldownTime = param.cooldownTime});
  sub_.determineNextVirtualTarget.setParam(CCDetermineNextVirtualTarget::Param{
    .rho = param.rho,
    .maxOffset = param.maxOffset
  });
  sub_.determineTorqueCommand.setParam(CCDetermineTorqueCommand::Param{
    .Kp = param.Kp,
    .minTorque = param.minTorque,
    .maxTorque = param.maxTorque
  });
}

} // namespace control
