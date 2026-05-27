#include "control/CCCalcNewVirtualTarget.hpp"

namespace control {

void CCCalcNewVirtualTarget::run(const Input &input, Output &output) {
    // === MBD_AUTO_GEN_BEGIN [CCCalcNewVirtualTarget] ===
    typename CCCalcTargetDeviation::Input devInput{
      .targetSpeed = input.targetSpeed,
      .currentSpeed = input.currentSpeed
    };
    typename CCCalcTargetDeviation::Output devOutput;
    sub_.devCalc.run(devInput, devOutput);

    typename CCUpdateVirtualTarget::Input updInput{
      .virtualTargetSpeed = input.virtualTargetSpeed,
      .targetDeviation = devOutput.deviation
    };
    typename CCUpdateVirtualTarget::Output updOutput;
    sub_.targetUpd.run(updInput, updOutput);

    typename CCLimitVirtualTarget::Input limInput{
      .virtualTarget = updOutput.result,
      .targetSpeed = input.targetSpeed
    };
    typename CCLimitVirtualTarget::Output limOutput;
    sub_.targetLim.run(limInput, limOutput);

    output.result = limOutput.result;
    // === MBD_AUTO_GEN_END [CCCalcNewVirtualTarget] ===
}

void CCCalcNewVirtualTarget::setParam(const Param &param) {
    param_ = param;
    sub_.targetUpd.setParam(CCUpdateVirtualTarget::Param{.rho = param.rho});
    sub_.targetLim.setParam(CCLimitVirtualTarget::Param{.maxOffset = param.maxOffset});
}

} // namespace control
