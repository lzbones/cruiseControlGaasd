#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"

namespace control {

struct CCDetermineNextTargetTraits {
  struct Input {
    DecisionResult result = RESULT_NONE;
    double currentSpeed = 0.0;
    double targetSpeed = 0.0;
    double lastTargetSpeed = 0.0;
  };
  struct Output {
    double nextTarget = 0.0;
  };
  struct Param {
    double minSpeed = 0.0;
    double maxSpeed = 0.0;
    double deltaSpeedStep = 0.0;
  };
  struct State {};
  struct Sub {};
};

class CCDetermineNextTarget : public FuncModule<CCDetermineNextTargetTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
