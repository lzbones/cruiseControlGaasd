#include "decision/CCProcessCommand.hpp"

namespace control {

void CCProcessCommand::run(const Input &input, Output &output) {
  // === MBD_AUTO_GEN_BEGIN [CCProcessCommand] ===
  // 1. check speed substate
  typename CCCheckSpeedSubstate::Input speedInput{.currentSpeed = input.currentSpeed};
  typename CCCheckSpeedSubstate::Output speedOutput;
  sub_.checkSpeedSubstate.run(speedInput, speedOutput);

  // 2. check system substate
  typename CCCheckSystemSubstate::Input sysInput{
    .controlActive = input.controlActive,
    .isThrottlePressed = input.isThrottlePressed,
    .hasHistoryTarget = input.hasHistoryTarget
  };
  typename CCCheckSystemSubstate::Output sysOutput;
  sub_.checkSystemSubstate.run(sysInput, sysOutput);

  // 3. determine state
  typename CCDetermineState::Input detStateInput{
    .speedSubstate = speedOutput.result,
    .systemSubstate = sysOutput.result
  };
  typename CCDetermineState::Output detStateOutput;
  sub_.determineState.run(detStateInput, detStateOutput);

  state_.currentState = detStateOutput.result;

  // 4. Update timer
  state_.lowSpeedTimer = (state_.currentState == SYS_STATE_S6) ? (state_.lowSpeedTimer + input.dt) : 0.0;

  // 5. Evaluate decision
  typename CCEvaluateDecision::Input evalInput{
    .determinedState = state_.currentState,
    .lowSpeedTimer = state_.lowSpeedTimer,
    .driverCommand = input.driverCommand
  };
  typename CCEvaluateDecision::Output evalOutput;
  sub_.evaluateDecision.run(evalInput, evalOutput);

  // 6. Determine target, active, last target
  typename CCDetermineNextTarget::Input targetInput{
    .result = evalOutput.result,
    .currentSpeed = input.currentSpeed,
    .targetSpeed = state_.targetSpeed,
    .lastTargetSpeed = state_.lastTargetSpeed
  };
  typename CCDetermineNextTarget::Output targetOutput;
  sub_.determineNextTarget.run(targetInput, targetOutput);

  typename CCDetermineNextActive::Input activeInput{
    .result = evalOutput.result,
    .currentActive = input.controlActive
  };
  typename CCDetermineNextActive::Output activeOutput;
  sub_.determineNextActive.run(activeInput, activeOutput);

  typename CCDetermineNextLastTarget::Input lastTargetInput{
    .result = evalOutput.result,
    .determinedState = state_.currentState,
    .targetSpeed = state_.targetSpeed,
    .lastTargetSpeed = state_.lastTargetSpeed
  };
  typename CCDetermineNextLastTarget::Output lastTargetOutput;
  sub_.determineNextLastTarget.run(lastTargetInput, lastTargetOutput);

  state_.targetSpeed = targetOutput.nextTarget;
  state_.lastTargetSpeed = lastTargetOutput.nextLastTarget;

  // 7. Predict next state
  bool nextHasHistory = (state_.lastTargetSpeed > 0.0);
  typename CCCheckSystemSubstate::Input nextSysInput{
    .controlActive = activeOutput.nextActive,
    .isThrottlePressed = input.isThrottlePressed,
    .hasHistoryTarget = nextHasHistory
  };
  typename CCCheckSystemSubstate::Output nextSysOutput;
  sub_.checkSystemSubstate.run(nextSysInput, nextSysOutput);

  typename CCDetermineState::Input nextDetStateInput{
    .speedSubstate = speedOutput.result,
    .systemSubstate = nextSysOutput.result
  };
  typename CCDetermineState::Output nextDetStateOutput;
  sub_.determineState.run(nextDetStateInput, nextDetStateOutput);

  output.decision = evalOutput.result;
  output.nextState = nextDetStateOutput.result;
  output.updatedTargetSpeed = state_.targetSpeed;
  // === MBD_AUTO_GEN_END [CCProcessCommand] ===
}

void CCProcessCommand::setParam(const Param &param) {
  param_ = param;
  sub_.checkSpeedSubstate.setParam(CCCheckSpeedSubstate::Param{
    .minSpeed = param.minSpeed,
    .maxSpeed = param.maxSpeed
  });
  sub_.evaluateDecision.setParam(CCEvaluateDecision::Param{
    .lowSpeedTimeout = param.lowSpeedTimeout
  });
  sub_.determineNextTarget.setParam(CCDetermineNextTarget::Param{
    .minSpeed = param.minSpeed,
    .maxSpeed = param.maxSpeed,
    .deltaSpeedStep = param.deltaSpeedStep
  });
}

} // namespace control
