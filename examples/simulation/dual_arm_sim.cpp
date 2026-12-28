// 双臂循环演示：左右控制器共用一个 SpanV2 + G 场景，关窗退出。
#include "common.h"
#include "sim_feedback.h"
#include "dual_simulation.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
using Result = xr::SDKResult<void>;

/** @brief 等待六轴接近目标且速度降低。 @param arm 对应侧控制器。 @param target 六轴目标。 @return 等待结果。 */
Result WaitJoints(xr::ArmController& arm, const std::vector<double>& target) {
  return example::WaitForState(arm, [&](const example::ArmState& state) {
    for (std::size_t i = 0; i < target.size(); ++i) {
      if (std::abs(state[i].position - target[i]) > 0.02 || std::abs(state[i].velocity) > 0.06) return false;
    }
    return true;
  });
}

/** @brief 同时向两侧提交不同关节目标，再各自等待实际反馈。
 * @param left 左控制器。 @param right 右控制器。 @param l 左目标。 @param r 右目标。 @return 首个错误或成功结果。 */
Result MovePair(xr::ArmController& left, xr::ArmController& right,
                const std::vector<double>& l, const std::vector<double>& r) {
  auto left_future = left.MoveJoint(l, xr::trajectory::TimeLimitedStrategy(2.0));
  auto right_future = right.MoveJoint(r, xr::trajectory::TimeLimitedStrategy(2.0));
  auto result = left_future.get();
  if (result.is_success) result = right_future.get();
  if (result.is_success) result = WaitJoints(left, l);
  if (result.is_success) result = WaitJoints(right, r);
  return result;
}

/** @brief 演示双臂关节、末端和夹爪运动。 @param left 左臂。 @param right 右臂。 @return SDK 结果。 */
Result RunMotionCycle(xr::ArmController& left, xr::ArmController& right) {
  std::puts("1. Move both arms to different joint targets");
  auto result = left.SetMode(xr::Mode::MOVE_JOINT).get();
  if (result.is_success) result = right.SetMode(xr::Mode::MOVE_JOINT).get();
  if (result.is_success) result = MovePair(left, right, {0.32,0.5,-0.85,0.75,0.15,0.12},
                                           {-0.25,0.40,-0.70,0.6,0.25,-0.15});
  if (!result.is_success) return result;

  std::puts("2. Lift the left tool and shift the right tool in its base frame");
  arm_controller_driver::Pose l{}, r{};
  result = left.GetEndPose(l);
  if (result.is_success) result = right.GetEndPose(r);
  if (!result.is_success) return result;
  l.z += 0.03;
  r.y -= 0.025;
  if (result.is_success) result = left.SetMode(xr::Mode::MOVE_CARTESIAN).get();
  if (result.is_success) result = right.SetMode(xr::Mode::MOVE_CARTESIAN).get();
  if (!result.is_success) return result;
  auto left_future = left.MoveCartesianPtp(l, xr::trajectory::TimeLimitedStrategy(1.0));
  auto right_future = right.MoveCartesianPtp(r, xr::trajectory::TimeLimitedStrategy(1.0));
  result = left_future.get();
  if (result.is_success) result = right_future.get();
  if (result.is_success) result = example::WaitForPose(left, l);
  if (result.is_success) result = example::WaitForPose(right, r);
  if (!result.is_success) return result;

  std::puts("3. Alternate grippers");
  for (double opening : {0.4, 0.0}) {
    auto left_gripper = left.SetGripperTarget(opening);
    auto right_gripper = right.SetGripperTarget(0.4 - opening);
    result = left_gripper.get();
    if (result.is_success) result = right_gripper.get();
    if (result.is_success) result = example::WaitForState(left, [&](const auto& s) {
      return std::abs(s.back().position - opening) < 0.06;
    });
    if (result.is_success) result = example::WaitForState(right, [&](const auto& s) {
      return std::abs(s.back().position - (0.4 - opening)) < 0.06;
    });
    if (!result.is_success) return result;
  }

  std::puts("4. Both arms return home");
  auto home_left_future = left.Homing();
  auto home_right_future = right.Homing();
  result = home_left_future.get();
  if (result.is_success) result = home_right_future.get();
  if (result.is_success) result = example::FinishCartesianHome(left);
  if (result.is_success) result = example::FinishCartesianHome(right);
  return result;
}
}  // namespace

/** @brief 用包内模型创建一对仅仿真的控制器。 @param argc 参数数量。 @param argv 可选 --sim 或 --help。
 * @return 正常关窗为 0，运行失败为 1，参数错误为 2。
 */
int main(int argc, char** argv) {
  if (argc > 1 && (argc != 2 || std::strcmp(argv[1], "--sim") != 0)) {
    std::fprintf(stderr, "Usage: %s [--sim] (simulation only)\n", argv[0]);
    return argc == 2 && std::strcmp(argv[1], "--help") == 0 ? 0 : 2;
  }
  // 默认配置先于双臂会话和日志设置加载，右臂通过左配置副本共享同一份默认值。
  xr::Config left_config;
  auto result = left_config.LoadSdkFromYaml(example::DefaultSdkConfigPath());
  if (!result.is_success) return 1;
  result = left_config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                                   arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath());
  if (!result.is_success) return 1;
  result =
      left_config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200);
  if (!result.is_success) return 1;
  left_config.log_dir = "log";
  left_config.arm.log_path = "log";
  auto right_config = left_config;
  result = xr::ConfigureDualArmSimulation(left_config, right_config);
  if (!result.is_success) return 1;
  xr::ArmController left(left_config), right(right_config);
  result = left.Start();
  if (result.is_success) result = right.Start();
  if (result.is_success) {
    std::puts("Repeating the dual-arm motion. Close the window to exit.");
    do {
      result = RunMotionCycle(left, right);
    } while (result.is_success);
  }
  // 包括左臂开窗后、右臂启动前的主动关窗。场景仍在运行的运动错误继续上报。
  if ((result.error == xr::SDKError::NOT_STARTED || result.error == xr::SDKError::READ_FAILED ||
       result.error == xr::SDKError::START_FAILED || result.error == xr::SDKError::TASK_CANCELLED) &&
      left_config.simulation_arm->scene->ViewerClosed()) {
    result = Result::Ok();
  }
  const auto r = right.Close();
  const auto l = left.Close();
  if (result.is_success) result = r.is_success ? l : r;
  if (result.is_success) return 0;
  std::fprintf(stderr, "Dual-arm simulation: %s\n", xr::ErrorInfo(result));
  return 1;
}
