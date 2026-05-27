#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"
#include "decision/CCCheckSpeedSubstate.hpp"
#include "decision/CCCheckSystemSubstate.hpp"
#include "decision/CCDetermineState.hpp"
#include "decision/CCEvaluateDecision.hpp"
#include "decision/CCDetermineNextTarget.hpp"
#include "decision/CCDetermineNextActive.hpp"
#include "decision/CCDetermineNextLastTarget.hpp"

namespace control {

struct CCProcessCommandTraits {
  struct Input {
    double currentSpeed = 0.0;
    bool isBrakePressed = false;
    bool isThrottlePressed = false;
    bool hasHistoryTarget = false;
    bool controlActive = false;
    DriverCommand driverCommand = COMMAND_NONE;
    double dt = 0.0;
  };
  struct Output {
    DecisionResult decision = RESULT_NONE;
    SystemState nextState = SYS_STATE_S3;
    double updatedTargetSpeed = 0.0;
  };
  struct Param {
    double minSpeed = 0.0;
    double maxSpeed = 0.0;
    double lowSpeedTimeout = 0.0;
    double deltaSpeedStep = 0.0;
  };
  struct State {
    SystemState currentState = SYS_STATE_S3;
    double targetSpeed = 0.0;
    double lastTargetSpeed = 0.0;
    double lowSpeedTimer = 0.0;
  };
  struct Sub {
    CCCheckSpeedSubstate checkSpeedSubstate;
    CCCheckSystemSubstate checkSystemSubstate;
    CCDetermineState determineState;
    CCEvaluateDecision evaluateDecision;
    CCDetermineNextTarget determineNextTarget;
    CCDetermineNextActive determineNextActive;
    CCDetermineNextLastTarget determineNextLastTarget;
  };
};

class CCProcessCommand : public FuncModule<CCProcessCommandTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
  void setParam(const Param &param) override;
};

} // namespace control
