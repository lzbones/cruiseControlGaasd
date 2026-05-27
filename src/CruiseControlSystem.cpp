#include "CruiseControlSystem.hpp"

namespace control {

void CruiseControlSystem::run(const Input &input, Output &output) {
  // === MBD_AUTO_GEN_BEGIN [CruiseControlSystem] ===
  // 1. Process command
  typename CCProcessCommand::Input decInput{
    .currentSpeed = input.currentSpeed,
    .isBrakePressed = input.isBrakePressed,
    .isThrottlePressed = input.isThrottlePressed,
    .hasHistoryTarget = (sub_.processCommand.getState().lastTargetSpeed > 0.0),
    .controlActive = state_.controlActive,
    .driverCommand = input.driverCommand,
    .dt = input.dt
  };
  typename CCProcessCommand::Output decOutput;
  sub_.processCommand.run(decInput, decOutput);

  // Synchronize active states
  if (decOutput.decision == RESULT_R4 || decOutput.decision == RESULT_R5) {
    state_.controlActive = true;
    state_.isNewControlSession = true;
  } else if (decOutput.decision == RESULT_R6 || decOutput.decision == RESULT_R7) {
    state_.controlActive = false;
  }

  // 2. Calc acceleration
  typename CCCalcAcceleration::Input accInput{
    .currentSpeed = input.currentSpeed,
    .dt = input.dt
  };
  typename CCCalcAcceleration::Output accOutput;
  sub_.calcAcceleration.run(accInput, accOutput);

  // 3. SPPVT Step
  typename CCSppvtStep::Input ctrlInput{
    .currentSpeed = input.currentSpeed,
    .targetSpeed = decOutput.updatedTargetSpeed,
    .currentAcceleration = accOutput.acceleration,
    .dt = input.dt,
    .pauseControl = !state_.controlActive,
    .isNewControlSession = state_.isNewControlSession
  };
  typename CCSppvtStep::Output ctrlOutput;
  sub_.sppvtStep.run(ctrlInput, ctrlOutput);

  // Consume new session flag
  state_.isNewControlSession = false;

  // Set Outputs
  output.torqueCommand = ctrlOutput.torqueCommand;
  output.activeVirtualTarget = ctrlOutput.activeVirtualTarget;
  output.decision = decOutput.decision;
  output.nextState = decOutput.nextState;
  output.targetSpeed = decOutput.updatedTargetSpeed;
  // === MBD_AUTO_GEN_END [CruiseControlSystem] ===
}

void CruiseControlSystem::setParam(const Param &param) {
  param_ = param;
  sub_.processCommand.setParam(CCProcessCommand::Param{
    .minSpeed = param.decConfig.minSpeed,
    .maxSpeed = param.decConfig.maxSpeed,
    .lowSpeedTimeout = param.decConfig.lowSpeedTimeout,
    .deltaSpeedStep = param.decConfig.deltaSpeedStep
  });
  sub_.sppvtStep.setParam(CCSppvtStep::Param{
    .Kp = param.ctrlConfig.Kp,
    .rho = param.ctrlConfig.rho,
    .delta = param.ctrlConfig.delta,
    .maxOffset = param.ctrlConfig.maxOffset,
    .cooldownTime = param.ctrlConfig.cooldownTime,
    .maxTorque = param.ctrlConfig.maxTorque,
    .minTorque = param.ctrlConfig.minTorque
  });
}

} // namespace control


