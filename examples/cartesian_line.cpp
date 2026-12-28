// 笛卡尔直线示例：从当前末端位姿执行抬升、矩形和下降多段直线轨迹。
// 用法：cartesian_line [--can interface]
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include <span_sdk/arm_controller.h>
#include "common.h"

int main(int argc, char** argv)
{
    // 解析命名参数；默认使用当前 arm_control 安装树中的 SpanV2/ArtiXonGGripperV1 模型。
    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 1;
    if (arguments.find("help") != arguments.end())
    {
        std::printf("usage: %s [--can interface]\n", argv[0]);
        return 0;
    }
    const auto can = arguments.find("can");
    const std::string can_interface = can == arguments.end() ? "can1" : can->second;

    // 先加载 SDK 默认配置，再配置模型、总线、夹爪型号和直线轨迹求解预算。
    xr::Config config;
    CHECK(config.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    CHECK(config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                             arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath()));
    CHECK(config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200));
    config.log_dir = "log";
    config.arm.log_path = "log";
    config.arm.interface_name = can_interface;
    config.cartesian_line_params.max_solve_time = 1;
    config.cartesian_line_params.max_total_solve_time = 3.0;

    // 启动控制线程，先使用自碰撞避障策略回零，再切换到笛卡尔模式。
    xr::ArmController arm(config);
    CHECK(arm.Start());
    CHECK(arm.Homing(xr::trajectory::CollisionAvoidanceStrategy()).get());
    CHECK(arm.SetMode(xr::Mode::MOVE_CARTESIAN).get());

    // 读取当前末端位姿，并将它作为直线轨迹的起点。
    arm_controller_driver::Pose start_pose;
    CHECK(arm.GetEndPose(start_pose));
    arm_controller_driver::CartesianLineTrajectoryCalculatorTarget target{start_pose};

    // 按抬升、右移、前移、左移、后移、下降构造多段直线目标。
    // 提交多段直线任务；计算器输出带时间戳的关节轨迹并负责运动学约束。
    std::vector<arm_controller_driver::CartesianLineTrajectoryCalculatorTarget> targets{target};
    target.z += 0.2; targets.push_back(target);
    target.y += 0.2; targets.push_back(target);
    target.x += 0.2; targets.push_back(target);
    CHECK(arm.MoveCartesianLine(targets).get());

    // 返回起点
    arm_controller_driver::CartesianLineTrajectoryCalculatorTarget start_target{start_pose};
    CHECK(arm.MoveCartesianLine(start_target).get());

    // 任务完成后持续打印末端位姿 5 秒，随后正常退出。
    example::LoopFor(std::chrono::seconds(5), [&]() -> int {
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        if (!arm.IsRunning()) return 1;
        arm_controller_driver::Pose pose;
        CHECK(arm.GetEndPose(pose));
        std::printf("x:%lf, y:%lf, z:%lf, qx:%lf, qy:%lf, qz:%lf, qw:%lf\n", pose.x, pose.y, pose.z, pose.qx, pose.qy,
                    pose.qz, pose.qw);
        return 0;
    });

    // 正常退出时停止 worker、失能电机并关闭总线。
    arm.Stop();
    arm.Close();
    return 0;
}
