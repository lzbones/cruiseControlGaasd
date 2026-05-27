#include "decision/CCDetermineNextActive.hpp"

namespace control {

void CCDetermineNextActive::run(const Input &input, Output &output) {
    const bool isExit = (input.result == RESULT_R6 || input.result == RESULT_R7 || input.result == RESULT_R8);
    const bool isEnter = (input.result == RESULT_R1 || input.result == RESULT_R2 || input.result == RESULT_R3 || input.result == RESULT_R4 || input.result == RESULT_R5);
    output.nextActive = isExit ? false : (isEnter ? true : input.currentActive);
}

} // namespace control
