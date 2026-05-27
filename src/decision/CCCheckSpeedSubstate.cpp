#include "decision/CCCheckSpeedSubstate.hpp"

namespace control {

void CCCheckSpeedSubstate::run(const Input &input, Output &output) {
    output.result = (input.currentSpeed < param_.minSpeed) ? SPEED_SUBSTATE_LOW :
                    ((input.currentSpeed > param_.maxSpeed) ? SPEED_SUBSTATE_HIGH : SPEED_SUBSTATE_SUITABLE);
}

} // namespace control


