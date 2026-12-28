// 双臂控制示例
// 用法：double_arm [--can interface1] [--can2 interface2]
//                  [--camera DEVICE_ID] [--camera2 DEVICE_ID] [--camera-interval-ms ms]
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include <span_sdk/arm_controller.h>
#include <span_sdk/camera.h>
#include "common.h"

namespace {

// 每个相机循环覆盖 50 个文件；默认每 500ms 采集一次。
constexpr std::uint32_t kMaxCameraPhotos = 50;
constexpr int kDefaultCameraIntervalMs = 500;

/**
 * @brief 打开相机；失败时打印原因并允许双臂示例继续运行。
 * @param camera 已配置的相机对象。
 * @param camera_name 日志中使用的相机名称。
 * @return 打开成功返回 true。
 */
bool OpenCamera(xr::Camera& camera, const char* camera_name)
{
    const xr::SDKResult<void> result = camera.Open();
    if (!result.is_success)
    {
        std::fprintf(stderr, "%s open failed: %s; continuing without it\n", camera_name, xr::ErrorInfo(result));
        return false;
    }
    std::printf("%s opened\n", camera_name);
    return true;
}

}  // namespace

int main(int argc, char** argv)
{
    // 解析双臂示例的模型、CAN 接口和双相机设备参数。
    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 1;
    if (arguments.find("help") != arguments.end())
    {
        std::printf(
            "usage: %s [--can interface1] [--can2 interface2] "
            "[--camera DEVICE_ID] [--camera2 DEVICE_ID] "
            "[--camera-interval-ms ms]\n",
            argv[0]);
        return 0;
    }
    const auto can = arguments.find("can");
    const auto second_can = arguments.find("can2");
    const auto camera = arguments.find("camera");
    const auto second_camera = arguments.find("camera2");
    const auto camera_interval = arguments.find("camera-interval-ms");
    const std::string can_interface = can == arguments.end() ? "can1" : can->second;
    const std::string second_can_interface = second_can == arguments.end() ? "can2" : second_can->second;
    const std::string camera_device = camera == arguments.end() ? "/dev/video0" : camera->second;
    const std::string second_camera_device = second_camera == arguments.end() ? "/dev/video2" : second_camera->second;
    const int camera_interval_ms =
        camera_interval == arguments.end() ? kDefaultCameraIntervalMs : std::stoi(camera_interval->second);
    if (camera_interval_ms <= 0)
    {
        std::fprintf(stderr, "camera-interval-ms must be greater than 0\n");
        return 1;
    }

    // 先加载 SDK 默认配置，再构造第一台控制器配置；第二台复制配置后只替换 CAN 接口。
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

    xr::ArmController arm1(config);
    xr::Config config2 = config;
    config2.arm.interface_name = second_can_interface;
    xr::ArmController arm2(config2);

    // 双相机与机械臂互相独立；打开失败的相机会被跳过，机械臂示例仍继续运行。
    xr::CameraParam camera_config;
    CHECK(camera_config.LoadFromYaml(example::DefaultCameraConfigPath()));
    camera_config.device = camera_device;
    camera_config.log_dir = config.log_dir;
    xr::Camera camera1(camera_config);
    camera_config.device = second_camera_device;
    xr::Camera camera2(camera_config);
    const bool camera1_opened = OpenCamera(camera1, "camera1");
    const bool camera2_opened = OpenCamera(camera2, "camera2");

    // 启动相机，每1s会自动拍照，最多存储50张照片
    std::atomic<bool> stop{false};
    std::thread capture_photo([&]() {
        std::uint32_t photo_index = 1;
        auto timeout = std::chrono::seconds(1);
        while (!stop.load())
        {
            if (camera1_opened)
                CHECK(camera1.TakePhoto("log/camera1_" + std::to_string(photo_index) + ".jpg", timeout));
            if (camera2_opened)
                CHECK(camera2.TakePhoto("log/camera2_" + std::to_string(photo_index) + ".jpg", timeout));
            photo_index = photo_index % kMaxCameraPhotos + 1;
            std::this_thread::sleep_for(std::chrono::milliseconds(camera_interval_ms));
        }
        return 0;
    });

    // 依次启动两台控制器并执行默认运动学限值回零。
    CHECK(arm1.Start());
    CHECK(arm2.Start());
    CHECK(arm1.Homing().get());
    CHECK(arm2.Homing().get());

    // 两台机械臂进入关节阻抗模式并执行默认运动学限值移动。
    CHECK(arm1.SetMode(xr::Mode::MOVE_JOINT).get());
    CHECK(arm2.SetMode(xr::Mode::MOVE_JOINT).get());
    std::vector<double> target = {-0.04, 0.30, -0.6, 0.1, -0.06, 0.002};
    // 使用运动学限制
    auto move1 = arm1.MoveJoint(target);
    auto move2 = arm2.MoveJoint(target);
    CHECK(move1.get());
    CHECK(move2.get());
    CHECK(arm1.Homing().get());
    CHECK(arm2.Homing().get());

    // 两台机械臂改用时间约束插值移动到同一组关节目标。
    auto timed_move1 = arm1.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(3.0));
    auto timed_move2 = arm2.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(3.0));
    CHECK(timed_move1.get());
    CHECK(timed_move2.get());
    CHECK(arm1.Homing().get());
    CHECK(arm2.Homing().get());

    // 读取各自当前末端位姿，执行带时间约束的笛卡尔点到点移动。
    CHECK(arm1.SetMode(xr::Mode::MOVE_CARTESIAN).get());
    CHECK(arm2.SetMode(xr::Mode::MOVE_CARTESIAN).get());
    arm_controller_driver::Pose current_pose1;
    arm_controller_driver::Pose current_pose2;
    CHECK(arm1.GetEndPose(current_pose1));
    CHECK(arm2.GetEndPose(current_pose2));
    current_pose1.z += 0.1;
    current_pose2.z += 0.1;
    auto cartesian_move1 = arm1.MoveCartesianPtp(current_pose1, xr::trajectory::TimeLimitedStrategy(2.0));
    auto cartesian_move2 = arm2.MoveCartesianPtp(current_pose2, xr::trajectory::TimeLimitedStrategy(2.0));
    CHECK(cartesian_move1.get());
    CHECK(cartesian_move2.get());

    // 在两台机械臂上分别演示夹爪目标下发。
    auto gripper1 = arm1.SetGripperTarget(0.5);
    auto gripper2 = arm2.SetGripperTarget(0.5);
    CHECK(gripper1.get());
    CHECK(gripper2.get());
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 两台机械臂回零并切换到零力模式，准备人工拖动。
    CHECK(arm1.Homing().get());
    CHECK(arm2.Homing().get());
    CHECK(arm1.SwitchToZeroForceMode().get());
    CHECK(arm2.SwitchToZeroForceMode().get());

    stop = true;
    capture_photo.join();

    // 持续打印两台机械臂的末端位姿 5 秒，随后正常退出。
    example::LoopFor(std::chrono::seconds(5), [&]() -> int {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (!arm1.IsRunning() || !arm2.IsRunning()) return 1;
        arm_controller_driver::Pose pose;
        CHECK(arm1.GetEndPose(pose));
        std::printf("arm1: x:%lf, y:%lf, z:%lf, qx:%lf, qy:%lf, qz:%lf, qw:%lf\n", pose.x, pose.y, pose.z, pose.qx,
                    pose.qy, pose.qz, pose.qw);
        CHECK(arm2.GetEndPose(pose));
        std::printf("arm2: x:%lf, y:%lf, z:%lf, qx:%lf, qy:%lf, qz:%lf, qw:%lf\n", pose.x, pose.y, pose.z, pose.qx,
                    pose.qy, pose.qz, pose.qw);
        return 0;
    });

    // 退出作用域后由两个 ArmController 析构函数停止线程并释放资源。
    return 0;
}
