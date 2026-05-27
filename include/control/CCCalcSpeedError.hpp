#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCCalcSpeedErrorTraits {
  struct Input {
    double virtualTarget = 0.0;
    double currentSpeed = 0.0;
  };
  struct Output {
    double speedError = 0.0;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCCalcSpeedError : public FuncModule<CCCalcSpeedErrorTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
