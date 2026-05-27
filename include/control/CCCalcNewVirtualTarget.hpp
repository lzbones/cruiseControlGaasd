#pragma once
#include "FuncModule.hpp"
#include "control/CCCalcTargetDeviation.hpp"
#include "control/CCUpdateVirtualTarget.hpp"
#include "control/CCLimitVirtualTarget.hpp"

namespace control {

struct CCCalcNewVirtualTargetTraits {
  struct Input {
    double targetSpeed = 0.0;
    double currentSpeed = 0.0;
    double virtualTargetSpeed = 0.0;
  };
  struct Output {
    double result = 0.0;
  };
  struct Param {
    double rho = 0.0;
    double maxOffset = 0.0;
  };
  struct State {};
  struct Sub {
    CCCalcTargetDeviation devCalc;
    CCUpdateVirtualTarget targetUpd;
    CCLimitVirtualTarget targetLim;
  };
};

class CCCalcNewVirtualTarget : public FuncModule<CCCalcNewVirtualTargetTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
  void setParam(const Param &param) override;
};

} // namespace control
