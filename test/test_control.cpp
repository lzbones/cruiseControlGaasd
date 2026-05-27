#include <iostream>
#include <cassert>
#include "CCControlDef.hpp"
#include "control/CCCalcSpeedError.hpp"
#include "control/CCCalcControlTorque.hpp"
#include "control/CCCheckTargetChange.hpp"
#include "control/CCCalcTargetDeviation.hpp"
#include "control/CCUpdateVirtualTarget.hpp"
#include "control/CCLimitVirtualTarget.hpp"
#include "control/CCSppvtStep.hpp"

using namespace control;

void testControlMath() {
    SppvtConfig config;
    config.Kp = 50.0;
    config.rho = 0.5;
    config.delta = 0.05;
    config.maxOffset = 3.0; // max virtual target Vt + 3.0
    config.cooldownTime = 2.0;
    config.minTorque = 0.0;
    config.maxTorque = 300.0;

    // 1. 测试基础误差计算: e_i = V_i - v_i
    {
        CCCalcSpeedError module;
        CCCalcSpeedError::Input in{.virtualTarget = 20.0, .currentSpeed = 18.0};
        CCCalcSpeedError::Output out;
        module.run(in, out);
        assert(out.speedError == 2.0);
    }
    {
        CCCalcSpeedError module;
        CCCalcSpeedError::Input in{.virtualTarget = 15.0, .currentSpeed = 16.0};
        CCCalcSpeedError::Output out;
        module.run(in, out);
        assert(out.speedError == -1.0);
    }

    // 2. 测试扭矩比例计算与限幅
    {
        CCCalcControlTorque module;
        module.setParam(CCCalcControlTorque::Param{
            .Kp = config.Kp,
            .minTorque = config.minTorque,
            .maxTorque = config.maxTorque
        });
        CCCalcControlTorque::Input in;
        CCCalcControlTorque::Output out;

        in.speedError = 2.0;
        module.run(in, out);
        assert(out.torque == 100.0);   // 50 * 2 = 100

        in.speedError = 10.0;
        module.run(in, out);
        assert(out.torque == 300.0);  // 50 * 10 = 500 -> 限幅到 300

        in.speedError = -1.0;
        module.run(in, out);
        assert(out.torque == 0.0);    // 50 * -1 = -50 -> 下限幅到 0 (定速巡航不倒车/制动)
    }

    // 3. 测试变目标判定条件 |v_dot| < delta 且冷却时间为 0
    {
        CCCheckTargetChange module;
        module.setParam(CCCheckTargetChange::Param{.delta = config.delta});
        CCCheckTargetChange::Input in;
        CCCheckTargetChange::Output out;

        in.currentAcceleration = 0.04;
        in.cooldownTimer = 0.0;
        module.run(in, out);
        assert(out.result == true);

        in.currentAcceleration = -0.04;
        in.cooldownTimer = 0.0;
        module.run(in, out);
        assert(out.result == true); // 双边绝对值限幅！

        in.currentAcceleration = 0.06;
        in.cooldownTimer = 0.0;
        module.run(in, out);
        assert(out.result == false);

        in.currentAcceleration = 0.01;
        in.cooldownTimer = 1.0;
        module.run(in, out);
        assert(out.result == false); // 冷却未结束，不触发
    }

    // 4. 目标车速偏差计算 ΔV_ti = V_t - v_i
    {
        CCCalcTargetDeviation module;
        CCCalcTargetDeviation::Input in{.targetSpeed = 20.0, .currentSpeed = 18.0};
        CCCalcTargetDeviation::Output out;
        module.run(in, out);
        assert(out.deviation == 2.0);
    }

    // 5. 虚拟目标速度更新 V_next = V_i + rho * ΔV_ti
    {
        CCUpdateVirtualTarget module;
        module.setParam(CCUpdateVirtualTarget::Param{.rho = config.rho});
        CCUpdateVirtualTarget::Input in{.virtualTargetSpeed = 20.0, .targetDeviation = 2.0};
        CCUpdateVirtualTarget::Output out;
        module.run(in, out);
        assert(out.result == 21.0);
    }

    // 6. 虚拟目标限幅 V_next <= V_t + V_max_offset
    {
        CCLimitVirtualTarget module;
        module.setParam(CCLimitVirtualTarget::Param{.maxOffset = config.maxOffset});
        CCLimitVirtualTarget::Input in;
        CCLimitVirtualTarget::Output out;

        in.virtualTarget = 21.0;
        in.targetSpeed = 20.0;
        module.run(in, out);
        assert(out.result == 21.0);

        in.virtualTarget = 25.0;
        in.targetSpeed = 20.0;
        module.run(in, out);
        assert(out.result == 23.0); // 被限制在 20 + 3 = 23.0
    }

    std::cout << "[PASS] 基础控制公式单元测试成功！" << std::endl;
}

void testSppvtPipeline() {
    SppvtConfig config;
    config.Kp = 50.0;
    config.rho = 0.5;
    config.delta = 0.05;
    config.maxOffset = 3.0; // 最大超设定 3.0m/s
    config.cooldownTime = 2.0;
    config.minTorque = 0.0;
    config.maxTorque = 300.0;

    // 1. 先实例化底层的子模块并配置参数/状态 (此时生命周期独立)
    CCDetermineTriggered determineTriggered;
    determineTriggered.setParam(CCDetermineTriggered::Param{.delta = config.delta});

    CCDetermineNextCooldownTimer determineNextCooldownTimer;
    determineNextCooldownTimer.setParam(CCDetermineNextCooldownTimer::Param{.cooldownTime = config.cooldownTime});

    CCDetermineNextVirtualTarget determineNextVirtualTarget;
    determineNextVirtualTarget.setParam(CCDetermineNextVirtualTarget::Param{
        .rho = config.rho,
        .maxOffset = config.maxOffset
    });

    CCDetermineNextStepIndex determineNextStepIndex;

    CCDetermineTorqueCommand determineTorqueCommand;
    determineTorqueCommand.setParam(CCDetermineTorqueCommand::Param{
        .Kp = config.Kp,
        .minTorque = config.minTorque,
        .maxTorque = config.maxTorque
    });

    // 2. 最后将配置好的实体通过 std::move 移动注入并构造父模块
    CCSppvtStep sppvtStep(
        CCSppvtStep::Param{
            .Kp = config.Kp,
            .rho = config.rho,
            .delta = config.delta,
            .maxOffset = config.maxOffset,
            .cooldownTime = config.cooldownTime,
            .maxTorque = config.maxTorque,
            .minTorque = config.minTorque
        },
        CCSppvtStep::Sub{
            .determineTriggered = std::move(determineTriggered),
            .determineNextCooldownTimer = std::move(determineNextCooldownTimer),
            .determineNextVirtualTarget = std::move(determineNextVirtualTarget),
            .determineNextStepIndex = std::move(determineNextStepIndex),
            .determineTorqueCommand = std::move(determineTorqueCommand)
        }
    );
    // 显式在复合模块层面同步参数
    sppvtStep.setParam(sppvtStep.getParam());

    sppvtStep.setState(CCSppvtStep::State{
        .virtualTargetSpeed = 0.0,
        .stepIndex = 0,
        .cooldownTimer = 0.0,
        .controlActive = false
    });

    // 1. 新的控制会话初始化
    CCSppvtStep::Input input1;
    input1.currentSpeed = 15.0;
    input1.targetSpeed = 20.0;
    input1.currentAcceleration = 0.0;
    input1.dt = 0.1;
    input1.pauseControl = false;
    input1.isNewControlSession = true;

    CCSppvtStep::Output out1;
    sppvtStep.run(input1, out1);
    assert(sppvtStep.getState().controlActive == true);
    assert(sppvtStep.getState().stepIndex == 1);
    assert(sppvtStep.getState().virtualTargetSpeed == 20.0); // 初始 V1 = V_t = 20.0
    assert(out1.activeVirtualTarget == 20.0);
    assert(out1.torqueCommand == 250.0); // 50 * (20 - 15) = 250

    // 2. 正常控制运行，未达到稳定点，加速度为 0.2 (大于 delta 0.05) -> 不更新目标
    input1.isNewControlSession = false;
    input1.currentAcceleration = 0.2;
    sppvtStep.run(input1, out1);
    assert(sppvtStep.getState().stepIndex == 1);
    assert(sppvtStep.getState().virtualTargetSpeed == 20.0);

    // 3. 达到平稳点 (加速度变为 0.01)，且当前车速 18.0 < 最终设定目标 20.0 -> 触发目标更新
    input1.currentSpeed = 18.0;
    input1.currentAcceleration = 0.01;
    sppvtStep.run(input1, out1);
    assert(sppvtStep.getState().stepIndex == 2);
    assert(sppvtStep.getState().virtualTargetSpeed == 21.0);
    assert(sppvtStep.getState().cooldownTimer == 2.0); // 触发冷却
    assert(out1.torqueCommand == 150.0); // 50 * (21 - 18) = 150

    // 4. 处于冷却期内，即使加速度再次降低，也不更新目标
    input1.currentSpeed = 19.0;
    input1.currentAcceleration = 0.01;
    input1.dt = 0.5; // 冷却定时器变为 2.0 - 0.5 = 1.5
    sppvtStep.run(input1, out1);
    assert(sppvtStep.getState().stepIndex == 2);
    assert(sppvtStep.getState().virtualTargetSpeed == 21.0);
    assert(sppvtStep.getState().cooldownTimer == 1.5);

    // 5. 跨越冷却期后，车速 19.0 仍小于 20.0，加速度 0.01 -> 再次触发更新并触发上限保护限制
    input1.dt = 1.6; // 冷却计时器自减到 0
    sppvtStep.run(input1, out1);
    assert(sppvtStep.getState().stepIndex == 3);
    assert(sppvtStep.getState().virtualTargetSpeed == 21.5);
    assert(sppvtStep.getState().cooldownTimer == 2.0);

    // 6. 控制暂停处理
    input1.pauseControl = true;
    input1.dt = 0.1;
    sppvtStep.run(input1, out1);
    assert(sppvtStep.getState().controlActive == false);
    assert(out1.torqueCommand == 0.0);

    std::cout << "[PASS] SPPVT 变目标控制流流水线测试成功！" << std::endl;
}

int main() {
    std::cout << "========= 开始控制业务库测试 =========" << std::endl;
    testControlMath();
    testSppvtPipeline();
    std::cout << "======================================" << std::endl;
    std::cout << "所有控制库测试通过！" << std::endl;
    return 0;
}
