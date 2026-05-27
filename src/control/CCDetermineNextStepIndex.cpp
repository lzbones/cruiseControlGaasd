#include "control/CCDetermineNextStepIndex.hpp"

namespace control {

void CCDetermineNextStepIndex::run(const Input &input, Output &output) {
    const int indexSession = input.isNewControlSession ? 1 : input.stepIndex;
    output.nextIndex = input.isTriggered ? (indexSession + 1) : indexSession;
}

} // namespace control
