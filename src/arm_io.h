// SDK 控制线程的设备接口：CAN 和仿真提供同样的关节反馈与电机命令。
#pragma once

#include <span_sdk/arm_controller.h>
#include <memory>

#ifdef SPAN_WITH_MUJOCO
#include "dual_simulation.h"
#else
namespace span_mujoco { class SimRobot; }
#endif

namespace xr::detail {
class ArmIo {
 public:
  using Error = arm_controller_driver::Error;
  using State = std::vector<arm_controller_driver::JointState>;
  using Commands = std::vector<arm_controller_driver::ActuatorCommand>;
  virtual ~ArmIo() = default;
  /** @brief 获取此设备的仿真实例。 @return 真机为空，仿真实例的寿命由控制器管理。 */
  virtual std::weak_ptr<span_mujoco::SimRobot> SimulationRobot() const { return {}; }
  // 开启 MIT 执行；返回设备启动结果。
  virtual Error Start() = 0;
  // 恢复驱动保护或重新连接设备；仿真后端不支持电机驱动恢复。
  virtual Error Reset() = 0;
  // 暂停设备；返回停止结果。
  virtual Error Stop() = 0;
  // 释放设备；返回关闭结果。
  virtual Error Close() = 0;
  // 读取同一帧状态；out 按 SDK 顺序接收状态，返回读取结果。
  virtual Error Read(State& out) = 0;
  // 下发电机命令；commands 可只包含需要更新的关节，返回写入结果。
  virtual Error Write(const Commands& commands) = 0;
  // 查询执行器名称；返回 SDK 顺序的关节名。
  virtual const std::vector<std::string>& JointNames() const = 0;
};

/** @brief 打开选定设备。 @param cfg 运控配置。
 * @param out 成功时接收设备。 @return 打开结果，仿真失败不会回退 CAN。
 */
ArmIo::Error OpenArmIo(const Config& cfg, std::unique_ptr<ArmIo>& out);
}  // namespace xr::detail
