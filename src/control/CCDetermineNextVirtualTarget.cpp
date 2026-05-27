#include "control/CCDetermineNextVirtualTarget.hpp"

namespace control {

void CCDetermineNextVirtualTarget::run(const Input &input, Output &output) {
    // === MBD_AUTO_GEN_BEGIN [CCDetermineNextVirtualTarget] ===
    typename CCCalcNewVirtualTarget::Input calcInput{
      .targetSpeed = input.targetSpeed,
      .currentSpeed = input.currentSpeed,
      .virtualTargetSpeed = input.virtualTargetSpeed
    };
    typename CCCalcNewVirtualTarget::Output calcOutput;
    sub_.calcNewVirtual.run(calcInput, calcOutput);

    const double targetSession = input.isNewControlSession ? input.targetSpeed : input.virtualTargetSpeed;
    output.nextTarget = input.isTriggered ? calcOutput.result : targetSession;
    // === MBD_AUTO_GEN_END [CCDetermineNextVirtualTarget] ===
}

void CCDetermineNextVirtualTarget::setParam(const Param &param) {
    param_ = param;
    sub_.calcNewVirtual.setParam(CCCalcNewVirtualTarget::Param{
      .rho = param.rho,
      .maxOffset = param.maxOffset
    });
}

} // namespace control
