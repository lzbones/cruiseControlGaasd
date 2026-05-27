#pragma once
#include "FuncModule.hpp"
#include "CCDecisionDef.hpp"

namespace control {

struct CCDetermineNextActiveTraits {
  struct Input {
    DecisionResult result = RESULT_NONE;
    bool currentActive = false;
  };
  struct Output {
    bool nextActive = false;
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class CCDetermineNextActive : public FuncModule<CCDetermineNextActiveTraits> {
public:
  using FuncModule::FuncModule;
  void run(const Input &input, Output &output) override;
};

} // namespace control
