#pragma once
#include "FuncModule.hpp"
#include "control/CCCheckTargetChange.hpp"

namespace control {

struct CCDetermineTriggeredTraits {
  struct Input {
    bool isNewControlSession = false;
    double cooldownTimer = 0.0;
    double dt = 0.0;
    double currentAcceleration = 0.0;
    double currentSpeed = 0.0;
    double targetSpeed = 0.0;
    bool pauseControl = false;
  };
  struct Output {
    bool isTriggered = false;
  };
  struct Param {
    double delta = 0.0;
  };
  struct State {};
  struct Sub {
    CCCheckTargetChange checkTargetChange;
  };
};

class CCDetermineTriggered : public FuncModule<CCDetermineTriggeredTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
  void setParam(const Param &param) override;
};

} // namespace control
