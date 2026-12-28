// 夹爪流程：机械臂零力（GravityCalculator），第 7 个夹爪关节用 GripperImpedanceCalculator。
// 用法：gripper [--can interface]
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <thread>
#include <vector>

#include <span_sdk/arm_controller.h>
#include "common.h"

namespace {

// 信号处理只修改该标志，主循环读取后执行正常的停止和关闭流程。
bool g_stop_requested = false;

void OnStopSignal(int) { g_stop_requested = true; }

}  // namespace

int main(int argc, char** argv)
{
    // 本示例单独注册退出信号，使夹爪演示可以通过 Ctrl-C 或 SIGTERM 正常结束。
    std::signal(SIGINT, OnStopSignal);
    std::signal(SIGTERM, OnStopSignal);

    // 解析命名参数。
    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 1;
    if (arguments.find("help") != arguments.end())
    {
        std::printf("usage: %s [--can interface]\n", argv[0]);
        return 0;
    }
    const auto can = arguments.find("can");
    const std::string can_interface = can == arguments.end() ? "can1" : can->second;

    // 先加载 SDK 默认配置，再组合内置 URDF XML 并配置机械臂、夹爪和 CAN。
    xr::Config config;
    CHECK(config.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    CHECK(config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                             arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath()));
    CHECK(config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200));
    config.log_dir = "log";
    config.arm.log_path = "log";
    config.arm.interface_name = can_interface;

    // 启动控制线程，机械臂进入零力模式，夹爪仍由独立阻抗控制器驱动。
    xr::ArmController arm(config);
    CHECK(arm.Start());
    CHECK(arm.Homing().get());

    // 依次发送多个夹爪开合目标，每次等待执行完成。
    for (auto target = 0.0; target < 2.0; target += 0.2)
    {
        CHECK(arm.SetGripperTarget(target).get());
        std::printf("gripper target: %.3f\n", target);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    CHECK(arm.SetMode(xr::Mode::MOVE_JOINT).get());

    // 使用无策略 move_joint() 和 Config 默认运动学限值移动到目标。
    CHECK(arm.MoveJoint({-0.04, 0.30, -0.6, 0.1, -0.06, 0.002}).get());
    CHECK(arm.SwitchToZeroForceMode().get());

    // 持续打印关节状态，确认夹爪动作和机械臂反馈；收到退出信号后结束。
    std::vector<arm_controller_driver::JointState> state;
    while (!g_stop_requested && arm.IsRunning())
    {
        if (arm.GetJointStates(state).is_success) example::PrintState(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    CHECK(arm.Homing().get());
    // 正常退出时停止控制线程、失能电机并关闭总线。
    arm.Stop();
    arm.Close();
    return 0;
}
