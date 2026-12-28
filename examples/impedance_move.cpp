// 关节阻抗：演示默认运动学、时间约束和显式策略接口，Ctrl-C 退出。
// 用法：impedance_move [--can interface]
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include <span_sdk/arm_controller.h>
#include "common.h"

int main(int argc, char** argv)
{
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

    // 先加载 SDK 默认配置，再配置内置 URDF XML、CAN、夹爪型号和机械臂阻抗参数。
    xr::Config config;
    CHECK(config.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    CHECK(config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                             arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath()));
    CHECK(config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200));
    config.log_dir = "log";
    config.arm.log_path = "log";
    config.arm.interface_name = can_interface;

    // 启动控制线程并切换到关节阻抗模式。
    xr::ArmController arm(config);
    CHECK(arm.Start());
    CHECK(arm.SetMode(xr::Mode::MOVE_JOINT).get());

    std::vector<arm_controller_driver::JointState> state;

    // 准备只包含 6 个机械臂关节的目标，夹爪保持当前角度。
    std::vector<double> target(6);
    const double arm_pose[] = {-0.04, 0.30, -0.6, 0.1, -0.06, 0.002};

    for (std::size_t i = 0; i < 6 && i < target.size(); ++i) target[i] = arm_pose[i];

    // 使用无策略 move_joint() 和 Config 默认运动学限值移动到目标。
    CHECK(arm.MoveJoint(target).get());
    CHECK(arm.Homing().get());

    // 使用 TimeLimitedStrategy 重载按固定时间移动到另一个关节目标。
    const std::vector<double> timed_target = {-0.035, 0.25, -0.55, 0.05, -0.03, 0.001};
    CHECK(arm.MoveJoint(timed_target, xr::trajectory::TimeLimitedStrategy(2.0)).get());
    CHECK(arm.Homing().get());

    // 使用原生的多点位时间约束接口执行两段插值。
    CHECK(arm.MoveJoint(
                 {
                     {-0.02, 0.15, -0.3, 0.05, -0.03, 0.001},
                     {-0.04, 0.30, -0.6, 0.1, -0.06, 0.002},
                 },
                 xr::trajectory::TimeLimitedStrategy(2.0))
              .get());
    CHECK(arm.Homing(xr::trajectory::TimeLimitedStrategy(2.0)).get());

    // 使用 CollisionAvoidanceStrategy() 的默认时长（0.0），按配置中的速度和加速度避障移动。
    CHECK(arm.MoveJoint(target, xr::trajectory::CollisionAvoidanceStrategy()).get());

    // 使用 CollisionAvoidanceStrategy(5.0) 将指定总时长均分给两个 waypoint，优先满足该时长。
    CHECK(arm.MoveJoint(
                 {
                     {-0.02, 0.15, -0.3, 0.05, -0.03, 0.001},
                     {-0.04, 0.30, -0.6, 0.1, -0.06, 0.002},
                 },
                 xr::trajectory::CollisionAvoidanceStrategy(5.0))
              .get());
    CHECK(arm.Homing(xr::trajectory::CollisionAvoidanceStrategy()).get());

    // 空闲期间持续打印关节状态 5 秒，观察阻抗控制的保持效果。
    example::LoopFor(std::chrono::seconds(5), [&]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (!arm.IsRunning()) return;
        if (arm.GetJointStates(state).is_success) example::PrintState(state);
    });

    // 正常退出时停止控制线程、失能电机并关闭总线。
    arm.Stop();
    arm.Close();
    return 0;
}
