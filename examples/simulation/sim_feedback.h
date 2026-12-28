// 单臂演示的反馈等待：SDK 的运动接口入队后立即返回，下一步依赖实际到位。
#pragma once
#include <span_sdk/arm_controller.h>
#include <functional>

namespace example {
using ArmState = std::vector<arm_controller_driver::JointState>;

/** @brief 等待反馈满足条件或窗口关闭。 @param arm 已启动的控制器。 @param reached 到位条件。
 * @return 到位为成功，超时或读取失败为对应错误。
 */
xr::SDKResult<void> WaitForState(xr::ArmController& arm, const std::function<bool(const ArmState&)>& reached);
// 等待到达目标位姿且六轴减速；arm 为控制器，target 为目标，返回等待结果。
xr::SDKResult<void> WaitForPose(xr::ArmController& arm, const arm_controller_driver::Pose& target);
/** @brief 确认已入队的回零任务完成，恢复笛卡尔模式后可读取相对运动的起点。
 * @param arm 已依次提交 Cartesian 模式和 Homing 的控制器。 @return 等待或切换结果。
 */
xr::SDKResult<void> FinishCartesianHome(xr::ArmController& arm);
}  // namespace example
