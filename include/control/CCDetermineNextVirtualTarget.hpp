#pragma once
#include "FuncModule.hpp"
#include "control/CCCalcNewVirtualTarget.hpp"

namespace control {

struct CCDetermineNextVirtualTargetTraits {
  struct Input {
    bool isNewControlSession = false;
    double targetSpeed = 0.0;
    double currentSpeed = 0.0;
    double virtualTargetSpeed = 0.0;
    bool isTriggered = false;
  };
  struct Output {
    double nextTarget = 0.0;
  };
  struct Param {
    double rho = 0.0;
    double maxOffset = 0.0;
  };
  struct State {};
  struct Sub {
    CCCalcNewVirtualTarget calcNewVirtual;
  };
};

class CCDetermineNextVirtualTarget : public FuncModule<CCDetermineNextVirtualTargetTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
  void setParam(const Param &param) override;
};

} // namespace control
