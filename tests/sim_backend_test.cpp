// 在无窗口 MuJoCo 步进中检查命令、反馈和驱动恢复入口。显式指定仿真并使用不存在的 CAN 口。
#include <span_sdk/arm_controller.h>
#include <armcontrol/urdf_combiner.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <future>
#include <limits>
#include <thread>

/** @brief 用现有运控接口驱动仿真，检查关节名、位置和笛卡尔响应。
 * @param argc 参数数量。 @param argv 臂 URDF 和夹爪 URDF。
 * @return 成功为 0，验证失败为 1。
 */
int main(int argc, char** argv) {
  if (argc != 3) return 1;
  xr::Config cfg;
  cfg.simulation = true;
  cfg.simulation_viewer = false;
  cfg.arm.interface_name = "no_can";
  cfg.arm.gripper = arm_controller_driver::GripperType::kArtiXonGGripperV1;
  cfg.cartesian_params.max_solve_time = 0.5;
  if (arm_controller_driver::combine_urdf(argv[1], argv[2], {}, {"gripper_connector", "arm_link6", "gripper_base_link"},
                                     {}, cfg.arm.urdf_xml) != arm_controller_driver::Error::kOk) return 1;
  xr::ArmController arm(cfg);
  if (!arm.Start().is_success) return 1;
  // 仿真没有电机驱动恢复语义，但调用必须安全返回且保持控制线程可继续工作。
  if (arm.ResetDriver().error != xr::SDKError::UNSUPPORTED_ENDPOINT || !arm.IsRunning()) return 1;
  if (!arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success) return 1;
  std::vector<arm_controller_driver::JointState> state;
  if (!arm.GetJointStates(state).is_success || state.size() != 7 ||
      state.front().joint_name != "arm_joint1" || state.back().joint_name != "gripper") return 1;
  std::vector<double> target;
  for (std::size_t i = 0; i < 6; ++i) target.push_back(state[i].position);
  target[0] += 0.20;
  if (!arm.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(0.5)).get().is_success) return 1;
  // 留出稳定时间，同时保持对错误或超时的可诊断性。
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  do {
    std::this_thread::sleep_for(20ms);
    if (!arm.GetJointStates(state).is_success) return 1;
  } while (std::abs(state[0].position - target[0]) > 0.01 && std::chrono::steady_clock::now() < deadline);
  std::printf("joint 1: target %.3f, feedback %.3f rad\n", target[0], state[0].position);
  if (!(std::abs(state[0].position - target[0]) <= 0.01)) return 1;

  // 单目标默认运动学接口在任务结束后通过 Future 返回实际执行结果。
  target[0] -= 0.05;
  auto tracked_move = arm.MoveJoint(target);
  if (tracked_move.wait_for(10s) != std::future_status::ready || !tracked_move.get().is_success) return 1;

  arm_controller_driver::Pose pose;
  if (!arm.GetEndPose(pose).is_success || !arm.SetMode(xr::Mode::MOVE_CARTESIAN).get().is_success) return 1;
  pose.y += 0.015;
  if (!arm.MoveCartesianPtp(pose, xr::trajectory::TimeLimitedStrategy(0.5)).get().is_success) return 1;
  const auto pose_deadline = std::chrono::steady_clock::now() + 3s;
  arm_controller_driver::Pose measured;
  do {
    std::this_thread::sleep_for(20ms);
    if (!arm.GetEndPose(measured).is_success) return 1;
  } while (std::abs(measured.y - pose.y) > 0.002 && std::chrono::steady_clock::now() < pose_deadline);
  std::printf("Cartesian Y: target %.4f, feedback %.4f m\n", pose.y, measured.y);
  if (std::abs(measured.y - pose.y) > 0.002) return 1;

  // 实时笛卡尔模式只更新最新目标，由控制线程按周期调用 QP 并直接写 MIT 指令，并返回本拍执行结果。
  if (!arm.SetMode(xr::Mode::SERVO_CARTESIAN).get().is_success) return 1;
  const auto servo_mode_deadline = std::chrono::steady_clock::now() + 3s;
  while (arm.GetMode() != xr::Mode::SERVO_CARTESIAN &&
         std::chrono::steady_clock::now() < servo_mode_deadline)
    std::this_thread::sleep_for(10ms);
  if (arm.GetMode() != xr::Mode::SERVO_CARTESIAN || !arm.GetEndPose(measured).is_success) return 1;
  if (arm.SetJointPosition(target).get().error != xr::SDKError::MODE_SWITCH_FAILED) return 1;
  const double servo_y = measured.y + 0.01;
  pose = measured;
  pose.y = servo_y;
  if (!arm.SetCartesianPose(pose).get().is_success) return 1;
  const auto servo_deadline = std::chrono::steady_clock::now() + 3s;
  do {
    std::this_thread::sleep_for(20ms);
    if (!arm.GetEndPose(measured).is_success) return 1;
  } while (std::abs(measured.y - servo_y) > 0.003 && std::chrono::steady_clock::now() < servo_deadline);
  std::printf("servo Cartesian Y: target %.4f, feedback %.4f m\n", servo_y, measured.y);
  if (arm.GetMode() != xr::Mode::SERVO_CARTESIAN || std::abs(measured.y - servo_y) > 0.003) return 1;

  // 透传模式直接写执行器命令；异步 Future 返回实际写入结果。
  if (!arm.SetMode(xr::Mode::PASS_THROUGH).get().is_success) return 1;
  const auto pass_mode_deadline = std::chrono::steady_clock::now() + 3s;
  while (arm.GetMode() != xr::Mode::PASS_THROUGH &&
         std::chrono::steady_clock::now() < pass_mode_deadline)
    std::this_thread::sleep_for(10ms);
  if (arm.GetMode() != xr::Mode::PASS_THROUGH || !arm.GetJointStates(state).is_success) return 1;
  if (arm.SetCartesianPose(pose).get().error != xr::SDKError::MODE_SWITCH_FAILED) return 1;
  std::vector<std::future<xr::SDKResult<void>>> driver_cmd_futures;
  driver_cmd_futures.reserve(state.size());
  for (const auto& joint : state) {
    arm_controller_driver::ActuatorCommand command;
    command.joint_name = joint.joint_name;
    command.position = joint.position;
    command.kp = joint.joint_name == "gripper" ? 6.0 : 100.0;
    command.kd = joint.joint_name == "gripper" ? 0.1 : 1.0;
    driver_cmd_futures.push_back(arm.SetDriverCmd(command));
  }
  for (auto& future : driver_cmd_futures) {
    if (!future.get().is_success) return 1;
  }
  arm_controller_driver::ActuatorCommand bad_command;
  bad_command.joint_name = "unknown_joint";
  if (arm.SetDriverCmd(bad_command).get().error != xr::SDKError::WRITE_FAILED) return 1;
  std::this_thread::sleep_for(50ms);
  if (arm.GetMode() != xr::Mode::PASS_THROUGH || !arm.IsRunning()) return 1;

  // 切回关节模式，检查伺服接口及一段正常运动。
  if (!arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success || !arm.GetJointStates(state).is_success) return 1;
  for (std::size_t i = 0; i < target.size(); ++i) target[i] = state[i].position;
  if (arm.SetDriverCmd(arm_controller_driver::ActuatorCommand{"arm_joint1"}).get().error !=
      xr::SDKError::MODE_SWITCH_FAILED)
    return 1;
  if (!arm.SetMode(xr::Mode::SERVO_JOINT).get().is_success ||
      !arm.SetJointPosition(target).get().is_success ||
      !arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success)
    return 1;
  target[0] += 0.15;
  if (!arm.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(0.5)).get().is_success) return 1;
  // 上一段完成后速度可能为零。使用有限但采样点数无法表示的时长，稳定触发规划失败。
  // 失败后仍须能切换模式、读取反馈和执行后续命令。
  const auto rejected_move =
      arm.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(std::numeric_limits<double>::max())).get();
  if (!rejected_move.error || *rejected_move.error != xr::SDKError::TRAJECTORY_FAILED) return 1;
  if (!arm.SetMode(xr::Mode::IDLE).get().is_success) return 1;
  const auto idle_deadline = std::chrono::steady_clock::now() + 3s;
  while (arm.GetMode() != xr::Mode::IDLE && std::chrono::steady_clock::now() < idle_deadline)
    std::this_thread::sleep_for(10ms);
  if (!arm.IsRunning() || arm.GetMode() != xr::Mode::IDLE || !arm.GetEndPose(measured).is_success)
    return 1;

  // 先在非零力模式保持当前夹爪目标，进入零力模式后应只更新机械臂并保留该目标。
  const double gripper_target = state[6].position;
  if (!arm.SetGripperTarget(gripper_target).get().is_success) return 1;
  std::this_thread::sleep_for(100ms);

  // 首次进入零力模式会初始化 GravityCalculator 的虚拟墙状态，再持续输出重力补偿。
  if (!arm.SwitchToZeroForceMode().get().is_success) return 1;
  const auto zero_force_deadline = std::chrono::steady_clock::now() + 3s;
  while (arm.GetMode() != xr::Mode::GRAVITY_COMPENSATION &&
         std::chrono::steady_clock::now() < zero_force_deadline)
    std::this_thread::sleep_for(10ms);
  std::this_thread::sleep_for(20ms);
  if (arm.GetMode() != xr::Mode::GRAVITY_COMPENSATION || !arm.GetJointStates(state).is_success) return 1;
  if (std::abs(state[6].position - gripper_target) > 0.02) return 1;

  // 停止控制线程时，未完成的异步运动和控制任务必须通过 Future 明确返回取消结果。
  if (!arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success || !arm.GetJointStates(state).is_success) return 1;
  for (std::size_t i = 0; i < 6; ++i) target[i] = state[i].position;
  target[0] += 0.10;
  auto cancelled_move = arm.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(5.0));
  auto cancelled_joint = arm.SetJointPosition(target);
  auto cancelled_pose = arm.SetCartesianPose(pose);
  auto cancelled_cmd = arm.SetDriverCmd(arm_controller_driver::ActuatorCommand{"arm_joint1"});
  auto cancelled_gripper = arm.SetGripperTarget(gripper_target);
  auto cancelled_mode = arm.SetMode(xr::Mode::IDLE);
  auto cancelled_zero_force = arm.SwitchToZeroForceMode();
  if (!arm.Stop().is_success) return 1;
  const auto cancelled_result = cancelled_move.get();
  if (!cancelled_result.error || *cancelled_result.error != xr::SDKError::TASK_CANCELLED) return 1;
  if (cancelled_joint.get().error != xr::SDKError::TASK_CANCELLED) return 1;
  if (cancelled_pose.get().error != xr::SDKError::TASK_CANCELLED) return 1;
  if (cancelled_cmd.get().error != xr::SDKError::TASK_CANCELLED) return 1;
  if (cancelled_gripper.get().error != xr::SDKError::TASK_CANCELLED) return 1;
  if (cancelled_mode.get().error != xr::SDKError::TASK_CANCELLED) return 1;
  if (cancelled_zero_force.get().error != xr::SDKError::TASK_CANCELLED) return 1;

  return arm.Close().is_success && arm.GetJointStates(state).error == xr::SDKError::NOT_STARTED ? 0 : 1;
}
