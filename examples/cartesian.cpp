// 笛卡尔点位示例：演示当前位姿查询、点到点移动和自碰撞避障入口。
// 用法：cartesian [--can interface]
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include <span_sdk/arm_controller.h>
#include "common.h"

int main(int argc, char** argv)
{
    // 解析命名参数；未显式传入的 CAN 使用示例默认值。
    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 1;
    if (arguments.find("help") != arguments.end())
    {
        std::printf("usage: %s [--can interface]\n", argv[0]);
        return 0;
    }
    const auto can = arguments.find("can");
    const std::string can_interface = can == arguments.end() ? "can1" : can->second;

    // 先加载 SDK 默认配置，再组合内置 arm/gripper URDF，并填写 CAN 和笛卡尔参数。
    xr::Config config;
    CHECK(config.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    CHECK(config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                             arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath()));
    CHECK(config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200));
    config.log_dir = "log";
    config.arm.log_path = "log";
    config.arm.interface_name = can_interface;
    config.cartesian_params.max_solve_time = 0.5;

    // 启动控制线程并切换到笛卡尔模式。
    xr::ArmController arm(config);
    CHECK(arm.Start());
    CHECK(arm.SetMode(xr::Mode::MOVE_CARTESIAN).get());
    const xr::Mode current_mode = arm.GetMode();
    std::printf("current mode: %d / %d \n", (int)current_mode, (int)xr::Mode::MOVE_CARTESIAN);

    // 先回零。
    CHECK(arm.Homing().get());

    // 读取当前反馈并查询末端位姿，作为后续相对移动的起点。
    arm_controller_driver::Pose pose;

    // 显式策略入口：先求目标关节解，再按指定关节轨迹时长执行。
    CHECK(arm.GetEndPose(pose));
    pose.z += 0.2;
    CHECK(arm.MoveCartesianPtp(pose, xr::trajectory::TimeLimitedStrategy(1.0)).get());

    // 使用无策略的 move_cartesian_ptp() 和 Config 默认运动学限值执行短距离点到点移动。
    CHECK(arm.GetEndPose(pose));
    pose.y += 0.2;
    CHECK(arm.MoveCartesianPtp(pose).get());

    // 使用 CollisionAvoidanceStrategy() 的默认时长（0.0），按配置中的速度和加速度避障规划。
    CHECK(arm.GetEndPose(pose));
    pose.z -= 0.2;
    CHECK(arm.MoveCartesianPtp(pose, xr::trajectory::CollisionAvoidanceStrategy()).get());

    // 使用避障策略回零，再执行固定目标位姿的默认重载演示。
    CHECK(arm.Homing(xr::trajectory::CollisionAvoidanceStrategy()).get());
    CHECK(arm.SetMode(xr::Mode::MOVE_CARTESIAN).get());
    CHECK(arm.MoveCartesianPtp({0.368500, 0.000000, 0.431000, 0.250000, -0.066987, -0.250000, 0.933013}).get());

    // 空闲期间持续打印末端位姿 5 秒，随后正常退出。
    CHECK(arm.Homing().get());
    arm_controller_driver::Pose current_pose;
    example::LoopFor(std::chrono::seconds(5), [&]() -> int {
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        if (!arm.IsRunning()) return 1;
        CHECK(arm.GetEndPose(current_pose));
        std::printf("x:%lf, y:%lf, z:%lf, qx:%lf, qy:%lf, qz:%lf, qw:%lf\n", current_pose.x,
                    current_pose.y, current_pose.z, current_pose.qx, current_pose.qy, current_pose.qz,
                    current_pose.qw);
        return 0;
    });

    // 正常退出时先停线程和电机，再关闭总线。
    arm.Stop();
    arm.Close();
    return 0;
}
