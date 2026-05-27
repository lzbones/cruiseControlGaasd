#include "control/CCDetermineNextCooldownTimer.hpp"

namespace control {

void CCDetermineNextCooldownTimer::run(const Input &input, Output &output) {
    // === MBD_AUTO_GEN_BEGIN [CCDetermineNextCooldownTimer] ===
    typename CCUpdateCooldownTimer::Input updInput{
      .currentTimer = input.cooldownTimer,
      .dt = input.dt
    };
    typename CCUpdateCooldownTimer::Output updOutput;
    sub_.updateCooldown.run(updInput, updOutput);

    const double timerSession = input.isNewControlSession ? 0.0 : updOutput.result;
    output.nextTimer = input.isTriggered ? param_.cooldownTime : timerSession;
    // === MBD_AUTO_GEN_END [CCDetermineNextCooldownTimer] ===
}

} // namespace control
