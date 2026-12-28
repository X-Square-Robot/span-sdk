// 单臂仿真体验：从回零依次走过关节、笛卡尔点位、直线、夹爪和零力模式。
#include "common.h"
#include "sim_feedback.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

namespace {
using Result = xr::SDKResult<void>;

// 按顺序演示 SDK 的单臂运动接口；arm 为已启动的仿真控制器，返回首个错误或结束状态。
Result Demonstrate(xr::ArmController& arm) {
  std::puts("1. Home");
  auto result = arm.SetMode(xr::Mode::MOVE_CARTESIAN).get();
  if (!result.is_success) return result;
  result = arm.Homing().get();
  if (!result.is_success) return result;
  result = example::FinishCartesianHome(arm);
  if (!result.is_success) return result;

  std::puts("2. Move six joints");
  result = arm.SetMode(xr::Mode::MOVE_JOINT).get();
  if (!result.is_success) return result;
  const std::vector<double> joints{0.2, 0.35, -0.65, 0.65, 0.2, 0.0};
  result = arm.MoveJoint(joints).get();
  if (!result.is_success) return result;
  result = example::WaitForState(arm, [&](const example::ArmState& state) {
    for (std::size_t i = 0; i < joints.size(); ++i) {
      if (std::abs(state[i].position - joints[i]) > 0.02 || std::abs(state[i].velocity) > 0.05) return false;
    }
    return true;
  });
  if (!result.is_success) return result;

  std::puts("3. Lift the tool, then move in a straight line");
  result = arm.SetMode(xr::Mode::MOVE_CARTESIAN).get();
  if (!result.is_success) return result;
  arm_controller_driver::Pose pose;
  result = arm.GetEndPose(pose);
  if (!result.is_success) return result;
  pose.z += 0.035;
  result = arm.MoveCartesianPtp(pose, xr::trajectory::TimeLimitedStrategy(1.0)).get();
  if (!result.is_success) return result;
  result = example::WaitForPose(arm, pose);
  if (!result.is_success) return result;
  arm_controller_driver::CartesianLineTrajectoryCalculatorTarget line{pose};
  line.y += 0.035;
  result = arm.MoveCartesianLine(line).get();
  if (!result.is_success) return result;
  result = example::WaitForPose(arm, line);
  if (!result.is_success) return result;

  std::puts("4. Open and close the gripper");
  for (double opening : {0.4, 0.0}) {
    result = arm.SetGripperTarget(opening).get();
    if (!result.is_success) return result;
    result = example::WaitForState(arm, [opening](const auto& state) {
      return std::abs(state.back().position - opening) < 0.06;
    });
    if (!result.is_success) return result;
  }

  std::puts("5. Return home and enter zero-force mode");
  result = arm.Homing().get();
  if (!result.is_success) return result;
  result = example::FinishCartesianHome(arm);
  if (!result.is_success) return result;
  result = arm.SwitchToZeroForceMode().get();
  if (!result.is_success) return result;
  result = example::WaitForState(arm, [&](const auto&) { return arm.GetMode() == xr::Mode::GRAVITY_COMPENSATION; });
  if (!result.is_success) return result;
  std::puts("Demo complete. Close the window to exit.");
  example::ArmState feedback;
  while (arm.IsRunning() && (result = arm.GetJointStates(feedback)).is_success) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return result;
}
}  // namespace

/** @brief 启动专用仿真示例。 @param argc 参数数量。 @param argv 可选 --help 或 --sim。
 * @return 正常关窗为 0，运行失败为 1，参数错误为 2。
 */
int main(int argc, char** argv) {
  if (argc > 1 && (argc != 2 || std::strcmp(argv[1], "--sim") != 0)) {
    std::fprintf(stderr, "Usage: %s [--sim] (simulation only)\n", argv[0]);
    return argc == 2 && std::strcmp(argv[1], "--help") == 0 ? 0 : 2;
  }
  // 默认配置先于仿真开关加载，使后续仿真运行期覆盖拥有最终优先级。
  xr::Config config;
  auto result = config.LoadSdkFromYaml(example::DefaultSdkConfigPath());
  if (!result.is_success)
  {
    std::fprintf(stderr, "Simulation demo: %s\n", xr::ErrorInfo(result));
    return 1;
  }
  config.simulation = true;
  result = config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                              arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath());
  if (!result.is_success) {
    std::fprintf(stderr, "Simulation demo: %s\n", xr::ErrorInfo(result));
    return 1;
  }
  result = config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200);
  if (!result.is_success) {
    std::fprintf(stderr, "Simulation demo: %s\n", xr::ErrorInfo(result));
    return 1;
  }
  config.log_dir = "log";
  config.arm.log_path = "log";
  xr::ArmController arm(config);
  result = arm.Start();
  if (result.is_success) {
    result = Demonstrate(arm);
    // 关窗时正在执行的运动会被取消，窗口进程故障仍由 Close 返回。
    if (!arm.IsRunning() && (result.error == xr::SDKError::NOT_STARTED ||
                             result.error == xr::SDKError::READ_FAILED ||
                             result.error == xr::SDKError::TASK_CANCELLED)) {
      result = Result::Ok();
    }
    const auto closed = arm.Close();
    if (result.is_success) result = closed;
  }
  if (result.is_success) return 0;
  std::fprintf(stderr, "Simulation demo: %s\n", xr::ErrorInfo(result));
  return 1;
}
