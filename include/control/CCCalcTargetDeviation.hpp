#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCCalcTargetDeviationTraits {
  struct Input {
    double targetSpeed = 0.0;
    double currentSpeed = 0.0;
  };
  struct Output {
    double deviation = 0.0;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCCalcTargetDeviation : public FuncModule<CCCalcTargetDeviationTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
