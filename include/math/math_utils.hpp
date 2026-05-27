#pragma once

namespace control {
namespace math {

/**
 * @brief 计算绝对值
 * @param val 输入值
 * @return 绝对值
 */
double absVal(double val);

/**
 * @brief 数值限幅
 * @param val 输入值
 * @param minVal 最小值限制
 * @param maxVal 最大值限制
 * @return 限幅后的值
 */
double clampVal(double val, double minVal, double maxVal);

} // namespace math
} // namespace control
