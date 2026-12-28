// 零力（重力补偿）：切到 ZeroForce 后可以用手拖动机械臂，Ctrl-C 或 SIGTERM 退出。
// 用法：zero_force [--can interface]
#include <chrono>
#include <csignal>
#include <cstdio>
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
    // 本示例单独注册退出信号，使零力拖动演示可以通过 Ctrl-C 或 SIGTERM 正常结束。
    std::signal(SIGINT, OnStopSignal);
    std::signal(SIGTERM, OnStopSignal);

    // 解析命名参数并确定模型、夹爪和 CAN 配置。
    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 1;
    if (arguments.find("help") != arguments.end())
    {
        std::printf("usage: %s [--can interface]\n", argv[0]);
        return 0;
    }
    const auto can = arguments.find("can");
    const std::string can_interface = can == arguments.end() ? "can1" : can->second;

    // 先加载 SDK 默认配置，再组合内置 URDF XML 并填写运行期参数。
    xr::Config config;
    CHECK(config.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    CHECK(config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                             arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath()));
    CHECK(config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200));
    config.log_dir = "log";
    config.arm.log_path = "log";
    config.arm.interface_name = can_interface;

    // 启动控制线程，并切换到重力补偿零力模式。
    xr::ArmController arm(config);
    CHECK(arm.Start());
    CHECK(arm.SwitchToZeroForceMode().get());

    // 持续读取并打印关节状态，便于拖动机械臂时观察反馈；收到退出信号后结束。
    std::vector<arm_controller_driver::JointState> state;
    while (!g_stop_requested && arm.IsRunning())
    {
        if (arm.GetJointStates(state).is_success) example::PrintState(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    // 正常退出时失能电机并关闭总线。
    arm.Stop();
    arm.Close();
    return 0;
}
