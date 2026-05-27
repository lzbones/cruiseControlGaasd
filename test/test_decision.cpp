#include <iostream>
#include <cassert>
#include "CCDecisionDef.hpp"
#include "decision/CCCheckSpeedSubstate.hpp"
#include "decision/CCCheckSystemSubstate.hpp"
#include "decision/CCDetermineState.hpp"
#include "decision/CCEvaluateDecision.hpp"
#include "decision/CCDetermineNextTarget.hpp"
#include "decision/CCDetermineNextActive.hpp"
#include "decision/CCDetermineNextLastTarget.hpp"
#include "decision/CCProcessCommand.hpp"

using namespace control;

void testSpeedSubstate() {
    CCCheckSpeedSubstate checkSpeed;
    checkSpeed.setParam(CCCheckSpeedSubstate::Param{
        .minSpeed = 10.0,
        .maxSpeed = 30.0
    });

    CCCheckSpeedSubstate::Input in;
    CCCheckSpeedSubstate::Output out;

    // 适速 Sv0
    in.currentSpeed = 15.0;
    checkSpeed.run(in, out);
    assert(out.result == SPEED_SUBSTATE_SUITABLE);

    in.currentSpeed = 10.0;
    checkSpeed.run(in, out);
    assert(out.result == SPEED_SUBSTATE_SUITABLE);

    in.currentSpeed = 30.0;
    checkSpeed.run(in, out);
    assert(out.result == SPEED_SUBSTATE_SUITABLE);

    // 低速 Sv1
    in.currentSpeed = 9.9;
    checkSpeed.run(in, out);
    assert(out.result == SPEED_SUBSTATE_LOW);

    in.currentSpeed = 0.0;
    checkSpeed.run(in, out);
    assert(out.result == SPEED_SUBSTATE_LOW);

    // 高速 Sv2
    in.currentSpeed = 30.1;
    checkSpeed.run(in, out);
    assert(out.result == SPEED_SUBSTATE_HIGH);

    std::cout << "[PASS] 车速子态判定测试成功！" << std::endl;
}

void testSystemSubstate() {
    CCCheckSystemSubstate module;
    CCCheckSystemSubstate::Input in;
    CCCheckSystemSubstate::Output out;

    auto test = [&](bool ca, bool tp, bool ht) {
        in.controlActive = ca;
        in.isThrottlePressed = tp;
        in.hasHistoryTarget = ht;
        module.run(in, out);
        return out.result;
    };

    assert(test(false, false, false) == SYS_SUBSTATE_S0);
    assert(test(false, false, true) == SYS_SUBSTATE_S1);
    assert(test(false, true, false) == SYS_SUBSTATE_S2);
    assert(test(false, true, true) == SYS_SUBSTATE_S3);
    assert(test(true, false, false) == SYS_SUBSTATE_S4);
    assert(test(true, false, true) == SYS_SUBSTATE_S5);
    assert(test(true, true, false) == SYS_SUBSTATE_S6);
    assert(test(true, true, true) == SYS_SUBSTATE_S7);

    std::cout << "[PASS] 系统子态编码测试成功！" << std::endl;
}

void testStateDetermination() {
    CCDetermineState module;
    CCDetermineState::Input in;
    CCDetermineState::Output out;

    auto test = [&](SpeedSubstate ss, SystemSubstate sysS) {
        in.speedSubstate = ss;
        in.systemSubstate = sysS;
        module.run(in, out);
        return out.result;
    };

    // 适速车速下的映射 S0, S2, S3, S4
    assert(test(SPEED_SUBSTATE_SUITABLE, SYS_SUBSTATE_S0) == SYS_STATE_S3); // 适速无油无史待命
    assert(test(SPEED_SUBSTATE_SUITABLE, SYS_SUBSTATE_S1) == SYS_STATE_S2); // 适速无油有史待命
    assert(test(SPEED_SUBSTATE_SUITABLE, SYS_SUBSTATE_S2) == SYS_STATE_S4); // 有油待命
    assert(test(SPEED_SUBSTATE_SUITABLE, SYS_SUBSTATE_S3) == SYS_STATE_S4); // 有油待命
    assert(test(SPEED_SUBSTATE_SUITABLE, SYS_SUBSTATE_S4) == SYS_STATE_S0); // 适速在控
    assert(test(SPEED_SUBSTATE_SUITABLE, SYS_SUBSTATE_S7) == SYS_STATE_S0); // 适速在控

    // 低速车速下的映射 S5, S6
    assert(test(SPEED_SUBSTATE_LOW, SYS_SUBSTATE_S0) == SYS_STATE_S5); // 非适速待命
    assert(test(SPEED_SUBSTATE_LOW, SYS_SUBSTATE_S4) == SYS_STATE_S6); // 低速在控

    // 高速车速下的映射 S5, S1
    assert(test(SPEED_SUBSTATE_HIGH, SYS_SUBSTATE_S1) == SYS_STATE_S5); // 非适速待命
    assert(test(SPEED_SUBSTATE_HIGH, SYS_SUBSTATE_S5) == SYS_STATE_S1); // 高速在控

    std::cout << "[PASS] 系统状态流转表映射测试成功！" << std::endl;
}

void testDecisionProcess() {
    // 1. 先实例化底层的子模块并配置参数/状态 (此时生命周期独立)
    CCCheckSpeedSubstate checkSpeed;
    checkSpeed.setParam(CCCheckSpeedSubstate::Param{.minSpeed = 10.0, .maxSpeed = 30.0});
    
    CCCheckSystemSubstate checkSystem;
    CCDetermineState determineState;
    
    CCEvaluateDecision evaluateDecision;
    evaluateDecision.setParam(CCEvaluateDecision::Param{.lowSpeedTimeout = 3.0});
    
    CCDetermineNextTarget determineNextTarget;
    determineNextTarget.setParam(CCDetermineNextTarget::Param{
        .minSpeed = 10.0,
        .maxSpeed = 30.0,
        .deltaSpeedStep = 1.0
    });
    
    CCDetermineNextActive determineNextActive;
    CCDetermineNextLastTarget determineNextLastTarget;

    // 2. 最后将配置好的实体通过 std::move 移动注入到 Sub 并构造父模块
    CCProcessCommand processCommand(
        CCProcessCommand::Param{
            .minSpeed = 10.0,
            .maxSpeed = 30.0,
            .lowSpeedTimeout = 3.0,
            .deltaSpeedStep = 1.0
        },
        CCProcessCommand::Sub{
            .checkSpeedSubstate = std::move(checkSpeed),
            .checkSystemSubstate = std::move(checkSystem),
            .determineState = std::move(determineState),
            .evaluateDecision = std::move(evaluateDecision),
            .determineNextTarget = std::move(determineNextTarget),
            .determineNextActive = std::move(determineNextActive),
            .determineNextLastTarget = std::move(determineNextLastTarget)
        }
    );
    // 显式调用 setParam 以在 composite 层面完全初始化所有的子模块参数
    processCommand.setParam(processCommand.getParam());

    // 设置父模块初始状态
    processCommand.setState(CCProcessCommand::State{
        .currentState = SYS_STATE_S3, // 适速无油无史待命
        .targetSpeed = 0.0,
        .lastTargetSpeed = 0.0,
        .lowSpeedTimer = 0.0
    });

    CCProcessCommand::Input in;
    CCProcessCommand::Output out;

    // 1. 在待命状态且无历史记录下，按增速键 I0 -> 触发 Set (R5) 并进入控制
    in.currentSpeed = 15.0;
    in.isBrakePressed = false;
    in.isThrottlePressed = false;
    in.hasHistoryTarget = false;
    in.controlActive = false;
    in.driverCommand = COMMAND_INC;
    in.dt = 0.1;

    processCommand.run(in, out);
    assert(out.decision == RESULT_R5);
    assert(out.updatedTargetSpeed == 15.0);
    assert(processCommand.getState().targetSpeed == 15.0);
    assert(out.nextState == SYS_STATE_S0); // 预测下一状态为适速在控

    // 2. 正常适速在控状态 S0，无指令 -> 保持，目标车速不变
    in.controlActive = true;
    in.driverCommand = COMMAND_NONE;
    processCommand.setState(CCProcessCommand::State{
        .currentState = out.nextState,
        .targetSpeed = processCommand.getState().targetSpeed,
        .lastTargetSpeed = processCommand.getState().lastTargetSpeed,
        .lowSpeedTimer = processCommand.getState().lowSpeedTimer
    });

    processCommand.run(in, out);
    assert(out.decision == RESULT_NONE);
    assert(out.updatedTargetSpeed == 15.0);

    // 3. 正常适速在控状态 S0，按增速键 I0 -> 目标增量 (R1) 变 16.0
    in.driverCommand = COMMAND_INC;
    processCommand.run(in, out);
    assert(out.decision == RESULT_R1);
    assert(out.updatedTargetSpeed == 16.0);
    assert(processCommand.getState().targetSpeed == 16.0);

    // 4. 刹车踩下 -> 退出控制进入待命 (R6)，且当前在控所以保存历史车速 16.0
    in.driverCommand = COMMAND_BRAKE;
    processCommand.run(in, out);
    assert(out.decision == RESULT_R6);
    assert(processCommand.getState().lastTargetSpeed == 16.0); // 保存了历史值

    // 5. 处于适速无油有史待命，按下增速键 -> 恢复控制 (R4)，车速设为 16.0
    in.controlActive = false;
    in.hasHistoryTarget = true;
    in.driverCommand = COMMAND_INC;
    processCommand.setState(CCProcessCommand::State{
        .currentState = out.nextState,
        .targetSpeed = processCommand.getState().targetSpeed,
        .lastTargetSpeed = processCommand.getState().lastTargetSpeed,
        .lowSpeedTimer = processCommand.getState().lowSpeedTimer
    });
    processCommand.run(in, out);
    assert(out.decision == RESULT_R4);
    assert(out.updatedTargetSpeed == 16.0);
    assert(processCommand.getState().targetSpeed == 16.0);

    // 6. 低速在控 S6 超时保护逻辑
    processCommand.setState(CCProcessCommand::State{
        .currentState = SYS_STATE_S6,
        .targetSpeed = 16.0,
        .lastTargetSpeed = 16.0,
        .lowSpeedTimer = 0.0
    });
    in.controlActive = true;
    in.currentSpeed = 8.0; // 低于最小限速 10.0
    in.driverCommand = COMMAND_NONE;
    
    // 运行 2.9 秒，仍不超时
    in.dt = 2.9;
    processCommand.run(in, out);
    assert(out.decision == RESULT_NONE);
    assert(processCommand.getState().lowSpeedTimer == 2.9);

    // 再运行 0.2 秒（累计 3.1 秒），触发主动退出报错 (R7)
    in.dt = 0.2;
    processCommand.run(in, out);
    assert(out.decision == RESULT_R7); // 安全保护退出！
    assert(out.nextState == SYS_STATE_S5); // 预测下一状态为非适速待命

    std::cout << "[PASS] 系统决策流程与安全超时逻辑测试成功！" << std::endl;
}

int main() {
    std::cout << "========= 开始决策业务库测试 =========" << std::endl;
    testSpeedSubstate();
    testSystemSubstate();
    testStateDetermination();
    testDecisionProcess();
    std::cout << "======================================" << std::endl;
    std::cout << "所有决策库测试通过！" << std::endl;
    return 0;
}
