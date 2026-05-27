#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"

namespace control {

struct CCDetermineStateTraits {
  struct Input {
    SpeedSubstate speedSubstate = SPEED_SUBSTATE_SUITABLE;
    SystemSubstate systemSubstate = SYS_SUBSTATE_S0;
  };
  struct Output {
    SystemState result = SYS_STATE_S3;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCDetermineState : public FuncModule<CCDetermineStateTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
