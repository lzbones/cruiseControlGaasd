#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"

namespace control {

struct CCCheckSystemSubstateTraits {
  struct Input {
    bool controlActive = false;
    bool isThrottlePressed = false;
    bool hasHistoryTarget = false;
  };
  struct Output {
    SystemSubstate result = SYS_SUBSTATE_S0;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCCheckSystemSubstate : public FuncModule<CCCheckSystemSubstateTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
