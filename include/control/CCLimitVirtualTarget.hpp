#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCLimitVirtualTargetTraits {
  struct Input {
    double virtualTarget = 0.0;
    double targetSpeed = 0.0;
  };
  struct Output {
    double result = 0.0;
  };
  struct Param {
    double maxOffset = 0.0;
  };
  struct State {};
  struct Sub {};
};

class CCLimitVirtualTarget : public FuncModule<CCLimitVirtualTargetTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
