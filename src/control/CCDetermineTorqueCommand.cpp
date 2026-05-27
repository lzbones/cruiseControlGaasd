#include "control/CCDetermineTorqueCommand.hpp"

namespace control {

void CCDetermineTorqueCommand::run(const Input &input, Output &output) {
    // === MBD_AUTO_GEN_BEGIN [CCDetermineTorqueCommand] ===
    typename CCCalcSpeedError::Input errInput{
      .virtualTarget = input.virtualTargetSpeed,
      .currentSpeed = input.currentSpeed
    };
    typename CCCalcSpeedError::Output errOutput;
    sub_.speedError.run(errInput, errOutput);

    typename CCCalcControlTorque::Input tInput{
      .speedError = errOutput.speedError
    };
    typename CCCalcControlTorque::Output tOutput;
    sub_.controlTorque.run(tInput, tOutput);

    output.torqueCommand = input.pauseControl ? 0.0 : tOutput.torque;
    // === MBD_AUTO_GEN_END [CCDetermineTorqueCommand] ===
}

void CCDetermineTorqueCommand::setParam(const Param &param) {
    param_ = param;
    sub_.controlTorque.setParam(CCCalcControlTorque::Param{
      .Kp = param.Kp,
      .minTorque = param.minTorque,
      .maxTorque = param.maxTorque
    });
}

} // namespace control
