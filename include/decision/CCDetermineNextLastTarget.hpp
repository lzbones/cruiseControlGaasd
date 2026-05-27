#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"

namespace control {

struct CCDetermineNextLastTargetTraits {
  struct Input {
    DecisionResult result = RESULT_NONE;
    SystemState determinedState = SYS_STATE_S3;
    double targetSpeed = 0.0;
    double lastTargetSpeed = 0.0;
  };
  struct Output {
    double nextLastTarget = 0.0;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCDetermineNextLastTarget : public FuncModule<CCDetermineNextLastTargetTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
