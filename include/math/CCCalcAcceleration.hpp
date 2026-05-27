#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCCalcAccelerationTraits {
  struct Input {
    double currentSpeed = 0.0;
    double dt = 0.0;
  };
  struct Output {
    double acceleration = 0.0;
  };
  struct Param {};
  struct State {
    double lastSpeed = 0.0;
  };
  struct Sub {};
};

class CCCalcAcceleration : public FuncModule<CCCalcAccelerationTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
