#pragma once
#include "FuncModule.hpp"
#include "control/CCCalcSpeedError.hpp"
#include "control/CCCalcControlTorque.hpp"

namespace control {

struct CCDetermineTorqueCommandTraits {
  struct Input {
    double virtualTargetSpeed = 0.0;
    double currentSpeed = 0.0;
    bool pauseControl = false;
  };
  struct Output {
    double torqueCommand = 0.0;
  };
  struct Param {
    double Kp = 0.0;
    double minTorque = 0.0;
    double maxTorque = 0.0;
  };
  struct State {};
  struct Sub {
    CCCalcSpeedError speedError;
    CCCalcControlTorque controlTorque;
  };
};

class CCDetermineTorqueCommand : public FuncModule<CCDetermineTorqueCommandTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
  void setParam(const Param &param) override;
};

} // namespace control
