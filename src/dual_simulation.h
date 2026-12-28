// SDK 内部双臂会话与显式相机绑定。两侧共享一个物理实例，各自保留独立的占用和启动状态。
#pragma once
#include <functional>
#include <span_sdk/config.h>
#include "span_mujoco/sim_robot.h"

namespace xr::detail {
using SimError = arm_controller_driver::Error;
using SimCommands = std::vector<span_mujoco::MitCommand>;

// 双臂能力由配套的仿真库提供；单臂适配器通过这一接口访问共享世界。
class DualSimScene {
 public:
  virtual ~DualSimScene() = default;
  /** @brief 申请一侧。 @param side 左右索引。 @param out 返回共享实例。 @return 设备结果。 */
  virtual SimError Attach(std::size_t side, std::shared_ptr<span_mujoco::SimRobot>& out) = 0;
  /** @brief 启动一侧。 @param side 左右索引。 @return 启动结果。 */
  virtual SimError Start(std::size_t side) = 0;
  /** @brief 停止并保持一侧。 @param side 左右索引。 @return 停止结果。 */
  virtual SimError Stop(std::size_t side) = 0;
  /** @brief 在控制器主动 stop 前区分正常关窗和运动故障。 @return 正常关窗为 true。 */
  virtual bool ViewerClosed() const = 0;
  /** @brief 判断该侧能否继续使用本次启动的物理场景。 @param side 左右索引。 @return 正在运行时为 true。 */
  virtual bool IsRunning(std::size_t side) const = 0;
  /** @brief 释放一侧。 @param side 左右索引。 */
  virtual void Detach(std::size_t side) = 0;
  /** @brief 更新一侧命令。 @param side 左右索引。 @param batch SDK 设备顺序的一侧命令。 @param started 是否已经执行过设备 start。 @return 批次是否合法。 */
  virtual bool Submit(std::size_t side, const SimCommands& batch, bool started) = 0;
  /** @brief 返回当前活跃的共享仿真实例（供仿真相机离屏渲染使用），未启动时为空。 */
  virtual std::shared_ptr<span_mujoco::SimRobot> Robot() const = 0;
};

struct SimArmBinding {
  std::shared_ptr<DualSimScene> scene;
  std::size_t side;  // 左为 0，右为 1。
};

/** @brief 解析单臂模型内部关节名。 @param axis 六个臂关节及最后的夹爪。 @return 模型内名称。 */
inline std::string ModelJointName(std::size_t axis) {
  return axis == 6 ? "left_arm_gripper" : "left_arm_joint" + std::to_string(axis + 1);
}

/** @brief 给中性臂组件关节加左右命名空间。 @param side 左右索引。 @param axis 关节序号。 @return 双臂模型中的名称。 */
inline std::string DualJointName(std::size_t side, std::size_t axis) {
  const std::string joint = axis == 6 ? "arm_gripper" : "arm_joint" + std::to_string(axis + 1);
  return (side == 0 ? "left/" : "right/") + joint;
}

// 配置绑定解析对应的共享场景，控制器绑定仅弱引用其已启动的物理实例。
struct SimCameraSource {
  std::function<std::shared_ptr<span_mujoco::SimRobot>()> acquire;
};
/** @brief 按相同的模型路径和窗口规则加载单臂或双臂仿真。
 * @param model_path 用户指定的 MJCF 路径，空时加载默认模型。
 * @param default_model_name 默认场景文件名，按 SDK 动态库的位置查找。
 * @param enable_viewer 是否启用窗口，环境变量可覆盖为关闭。
 * @return 仿真实例；加载失败时记录错误并返回空指针。
 */
std::shared_ptr<span_mujoco::SimRobot> CreateSimRobot(const std::string& model_path,
                                                      const char* default_model_name,
                                                      bool enable_viewer);
}  // namespace xr::detail
