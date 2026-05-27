#pragma once

namespace control {

/**
 * @brief SPPVT 控制配置参数
 */
struct SppvtConfig {
    double Kp = 0.0;           // 比例控制系数 (Nm * s / m)
    double rho = 0.0;          // 惩罚系数 (0 < rho < 0.5)
    double delta = 0.0;        // 变目标时刻加速度阈值 (m/s^2)
    double maxOffset = 0.0;    // 虚拟目标允许的最大偏置量 (m/s)，即 V_max_offset
    double cooldownTime = 0.0; // 变目标后的冷却锁存时长 (s)
    double maxTorque = 0.0;    // 最大扭矩限幅 (Nm)
    double minTorque = 0.0;    // 最小扭矩限幅 (Nm)，一般为 0.0，定速巡航不主动刹车
};

} // namespace control
