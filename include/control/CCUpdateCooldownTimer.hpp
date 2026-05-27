#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCUpdateCooldownTimerTraits {
  struct Input {
    double currentTimer = 0.0;
    double dt = 0.0;
  };
  struct Output {
    double result = 0.0;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCUpdateCooldownTimer : public FuncModule<CCUpdateCooldownTimerTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
