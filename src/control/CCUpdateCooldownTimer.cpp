#include "control/CCUpdateCooldownTimer.hpp"

namespace control {

void CCUpdateCooldownTimer::run(const Input &input, Output &output) {
    const double decTimer = input.currentTimer - input.dt;
    output.result = (input.currentTimer > 0.0) ? ((decTimer < 0.0) ? 0.0 : decTimer) : input.currentTimer;
}

} // namespace control
