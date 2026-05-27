#pragma once
#include "CCControlDef.hpp"
#include "CCDecisionDef.hpp"
#include "FuncModule.hpp"
#include "control/CCSppvtStep.hpp"
#include "decision/CCProcessCommand.hpp"
#include "math/CCCalcAcceleration.hpp"

namespace control {

struct CruiseControlSystemTraits {
  struct Input {
    double currentSpeed = 0.0;
    bool isBrakePressed = false;
    bool isThrottlePressed = false;
    DriverCommand driverCommand = COMMAND_NONE;
    double dt = 0.0;
  };
  struct Output {
    double torqueCommand = 0.0;
    double activeVirtualTarget = 0.0;
    DecisionResult decision = RESULT_NONE;
    SystemState nextState = SYS_STATE_S3;
    double targetSpeed = 0.0;
  };
  struct Param {
    DecisionConfig decConfig;
    SppvtConfig ctrlConfig;
  };
  struct State {
    bool controlActive = false;
    bool isNewControlSession = false;
  };
  struct Sub {
    CCProcessCommand processCommand;
    CCCalcAcceleration calcAcceleration;
    CCSppvtStep sppvtStep;
  };
};

class CruiseControlSystem : public FuncModule<CruiseControlSystemTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
  void setParam(const Param &param) override;
};

} // namespace control
