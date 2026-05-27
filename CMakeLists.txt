cmake_minimum_required(VERSION 3.12)
project(CruiseControlGaasd CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 设置可执行文件输出到 bin 文件夹
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)

# 包含路径
include_directories(include)

# 业务源文件列表
set(CC_SOURCES
    src/math/math_utils.cpp
    src/math/CCCalcAcceleration.cpp
    src/decision/CCCheckSpeedSubstate.cpp
    src/decision/CCCheckSystemSubstate.cpp
    src/decision/CCDetermineState.cpp
    src/decision/CCEvaluateDecision.cpp
    src/decision/CCDetermineNextTarget.cpp
    src/decision/CCDetermineNextActive.cpp
    src/decision/CCDetermineNextLastTarget.cpp
    src/decision/CCProcessCommand.cpp
    src/control/CCCalcSpeedError.cpp
    src/control/CCCalcControlTorque.cpp
    src/control/CCCheckTargetChange.cpp
    src/control/CCCalcTargetDeviation.cpp
    src/control/CCUpdateVirtualTarget.cpp
    src/control/CCLimitVirtualTarget.cpp
    src/control/CCUpdateCooldownTimer.cpp
    src/control/CCDetermineNextStepIndex.cpp
    src/control/CCCalcNewVirtualTarget.cpp
    src/control/CCDetermineNextVirtualTarget.cpp
    src/control/CCDetermineNextCooldownTimer.cpp
    src/control/CCDetermineTorqueCommand.cpp
    src/control/CCDetermineTriggered.cpp
    src/control/CCSppvtStep.cpp
    src/CruiseControlSystem.cpp
)

# 生成静态链接库
add_library(cruise_control STATIC ${CC_SOURCES})

# 添加测试可执行文件
add_executable(test_decision test/test_decision.cpp)
target_link_libraries(test_decision cruise_control)

add_executable(test_control test/test_control.cpp)
target_link_libraries(test_control cruise_control)

add_executable(test_integration test/test_integration.cpp)
target_link_libraries(test_integration cruise_control)
