#pragma once
#include "FuncModule.hpp"

namespace control {

struct CCDetermineNextStepIndexTraits {
  struct Input {
    bool isNewControlSession = false;
    int stepIndex = 0;
    bool isTriggered = false;
  };
  struct Output {
    int nextIndex = 0;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCDetermineNextStepIndex : public FuncModule<CCDetermineNextStepIndexTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
