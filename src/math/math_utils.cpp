#include "math/math_utils.hpp"

namespace control {
namespace math {

double absVal(double val) {
    return (val >= 0.0) ? val : -val;
}

double clampVal(double val, double minVal, double maxVal) {
    const double temp = (val < minVal) ? minVal : val;
    const double result = (temp > maxVal) ? maxVal : temp;
    return result;
}

} // namespace math
} // namespace control
