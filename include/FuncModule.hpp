#pragma once
#include <concepts>
#include <utility>

namespace control {

// Concept to enforce traits format
template <typename T>
concept ModuleTraits = requires {
    typename T::Input;
    typename T::Output;
    typename T::Param;
    typename T::State;
    typename T::Sub;
};

template <ModuleTraits Traits>
class FuncModule {
protected:
  typename Traits::Param param_;
  typename Traits::Sub sub_;
  typename Traits::State state_;

public:
  using Input = typename Traits::Input;
  using Output = typename Traits::Output;
  using Param = typename Traits::Param;
  using State = typename Traits::State;
  using Sub = typename Traits::Sub;

  explicit FuncModule(Param param = Param{}, Sub sub = Sub{})
      : param_(std::move(param)), sub_(std::move(sub)) {}
  virtual ~FuncModule() = default;
  virtual void run(const Input &input, Output &output) = 0;
  virtual void setParam(const Param &param) { param_ = param; }
  virtual void setState(const State &state) { state_ = state; }

  // Accessors for parameter and state
  const Param& getParam() const { return param_; }
  const State& getState() const { return state_; }
  const Sub& getSub() const { return sub_; }
};

} // namespace control
