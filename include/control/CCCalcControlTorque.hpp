#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCCalcControlTorqueTraits {
  struct Input {
    double speedError = 0.0;
  };
  struct Output {
    double torque = 0.0;
  };
  struct Param {
    double Kp = 0.0;
    double minTorque = 0.0;
    double maxTorque = 0.0;
  };
  struct State {};
  struct Sub {};
};

class CCCalcControlTorque : public FuncModule<CCCalcControlTorqueTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
