#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"

namespace control {

struct CCCheckSpeedSubstateTraits {
  struct Input {
    double currentSpeed = 0.0;
  };
  struct Output {
    SpeedSubstate result = SPEED_SUBSTATE_SUITABLE;
  };
  struct Param {
    double minSpeed = 0.0;
    double maxSpeed = 0.0;
  };
  struct State {};
  struct Sub {};
};

class CCCheckSpeedSubstate : public FuncModule<CCCheckSpeedSubstateTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
