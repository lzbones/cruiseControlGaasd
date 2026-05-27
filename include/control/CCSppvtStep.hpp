#pragma once
#include "FuncModule.hpp"
#include "control/CCDetermineTriggered.hpp"
#include "control/CCDetermineNextCooldownTimer.hpp"
#include "control/CCDetermineNextVirtualTarget.hpp"
#include "control/CCDetermineNextStepIndex.hpp"
#include "control/CCDetermineTorqueCommand.hpp"

namespace control {

struct CCSppvtStepTraits {
  struct Input {
    double currentSpeed = 0.0;
    double targetSpeed = 0.0;
    double currentAcceleration = 0.0;
    double dt = 0.0;
    bool pauseControl = false;
    bool isNewControlSession = false;
  };
  struct Output {
    double torqueCommand = 0.0;
    double activeVirtualTarget = 0.0;
  };
  struct Param {
    double Kp = 0.0;
    double rho = 0.0;
    double delta = 0.0;
    double maxOffset = 0.0;
    double cooldownTime = 0.0;
    double maxTorque = 0.0;
    double minTorque = 0.0;
  };
  struct State {
    double virtualTargetSpeed = 0.0;
    int stepIndex = 0;
    double cooldownTimer = 0.0;
    bool controlActive = false;
  };
  struct Sub {
    CCDetermineTriggered determineTriggered;
    CCDetermineNextCooldownTimer determineNextCooldownTimer;
    CCDetermineNextVirtualTarget determineNextVirtualTarget;
    CCDetermineNextStepIndex determineNextStepIndex;
    CCDetermineTorqueCommand determineTorqueCommand;
  };
};

class CCSppvtStep : public FuncModule<CCSppvtStepTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
  void setParam(const Param &param) override;
};

} // namespace control
