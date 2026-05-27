#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"

namespace control {

struct CCEvaluateDecisionTraits {
  struct Input {
    SystemState determinedState = SYS_STATE_S3;
    double lowSpeedTimer = 0.0;
    DriverCommand driverCommand = COMMAND_NONE;
  };
  struct Output {
    DecisionResult result = RESULT_NONE;
  };
  struct Param {
    double lowSpeedTimeout = 0.0;
  };
  struct State {};
  struct Sub {};
};

class CCEvaluateDecision : public FuncModule<CCEvaluateDecisionTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
