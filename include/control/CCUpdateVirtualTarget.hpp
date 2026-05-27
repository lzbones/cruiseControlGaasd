#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCUpdateVirtualTargetTraits {
  struct Input {
    double virtualTargetSpeed = 0.0;
    double targetDeviation = 0.0;
  };
  struct Output {
    double result = 0.0;
  };
  struct Param {
    double rho = 0.0;
  };
  struct State {};
  struct Sub {};
};

class CCUpdateVirtualTarget : public FuncModule<CCUpdateVirtualTargetTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
