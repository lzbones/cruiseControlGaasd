#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCCheckTargetChangeTraits {
  struct Input {
    double currentAcceleration = 0.0;
    double cooldownTimer = 0.0;
  };
  struct Output {
    bool result = false;
  };
  struct Param {
    double delta = 0.0;
  };
  struct State {};
  struct Sub {};
};

class CCCheckTargetChange : public FuncModule<CCCheckTargetChangeTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
