#pragma once
#include "FuncModule.hpp"
#include "control/CCUpdateCooldownTimer.hpp"

namespace control {

struct CCDetermineNextCooldownTimerTraits {
  struct Input {
    bool isNewControlSession = false;
    double cooldownTimer = 0.0;
    double dt = 0.0;
    bool isTriggered = false;
  };
  struct Output {
    double nextTimer = 0.0;
  };
  struct Param {
    double cooldownTime = 0.0;
  };
  struct State {};
  struct Sub {
    CCUpdateCooldownTimer updateCooldown;
  };
};

class CCDetermineNextCooldownTimer : public FuncModule<CCDetermineNextCooldownTimerTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
