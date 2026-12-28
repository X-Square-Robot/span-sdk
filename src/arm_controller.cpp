/**
 * @file arm_controller.cpp
 * @brief ArmController 公共 API 到内部 Impl 的转发实现。
 */

#include <span_sdk/arm_controller.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "arm_controller_impl.h"
#include <span_sdk/camera.h>
#ifdef SPAN_HAS_SIM_CAMERA
#include "dual_simulation.h"
#endif

namespace xr {

// 绑定当前控制器的实例；Close 后失效，重新 Start 产生的新场景需重新绑定。
SDKResult<void> ConfigureSimulationCamera(CameraParam& param, const ArmController& arm, const std::string& camera_name)
{
    if (camera_name.empty()) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
#ifdef SPAN_HAS_SIM_CAMERA
    if (!arm.impl_->cfg_.simulation) return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
    if (!arm.IsRunning()) return SDKResult<void>::Err(SDKError::NOT_STARTED);
    const auto instance = arm.impl_->driver_->SimulationRobot();
    if (instance.expired()) return SDKResult<void>::Err(SDKError::NOT_STARTED);
    param.simulation_source = std::make_shared<detail::SimCameraSource>(
        detail::SimCameraSource{[instance] { return instance.lock(); }});
    param.device = "sim://" + camera_name;
    return SDKResult<void>::Ok();
#else
    (void)param;
    (void)arm;
    return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
#endif
}

// PIMPL 接管配置副本，构造阶段不打开驱动。
ArmController::ArmController(Config config) : impl_(std::make_unique<Impl>(std::move(config))) {}

// Impl 析构负责释放控制线程和驱动。
ArmController::~ArmController() = default;

// 启动接口直接转发给 Impl。
SDKResult<void> ArmController::Start() { return impl_->Start(); }

// 驱动恢复接口直接转发给 Impl；等待 SDK 内部线程暂停后调用底层 reset。
SDKResult<void> ArmController::ResetDriver() { return impl_->ResetDriver(); }

// 停止接口直接转发给 Impl。
SDKResult<void> ArmController::Stop() { return impl_->Stop(); }

// 关闭接口直接转发给 Impl。
SDKResult<void> ArmController::Close() { return impl_->Close(); }

// 运行状态读取跨线程原子变量。
bool ArmController::IsRunning() const { return impl_->running_.load(); }

// 当前模式由机械臂计算器状态提供。
Mode ArmController::GetMode() const { return static_cast<Mode>(impl_->mode_.load()); }

// 模式切换提交任务并返回实际执行结果 Future。
std::future<SDKResult<void>> ArmController::SetMode(Mode mode) { return impl_->SetMode(mode); }

// 机械臂目标提交任务并返回实际执行结果 Future。
std::future<SDKResult<void>> ArmController::SetJointPosition(const std::vector<double>& target)
{
    return impl_->SetJointPosition(target);
}

// 笛卡尔目标提交任务并返回本拍实时伺服执行结果 Future。
std::future<SDKResult<void>> ArmController::SetCartesianPose(const arm_controller_driver::Pose& target)
{
    return impl_->SetCartesianPose(target);
}

// 驱动透传命令提交任务并返回实际执行结果 Future。
std::future<SDKResult<void>> ArmController::SetDriverCmd(const arm_controller_driver::ActuatorCommand& command)
{
    return impl_->SetDriverCmd(command);
}

// 夹爪目标提交任务并返回实际执行结果 Future。
std::future<SDKResult<void>> ArmController::SetGripperTarget(double target) { return impl_->SetGripperTarget(target); }

// 零力切换等价于把机械臂模式设置为 Mode::GRAVITY_COMPENSATION。
std::future<SDKResult<void>> ArmController::SwitchToZeroForceMode() { return impl_->SetMode(Mode::GRAVITY_COMPENSATION); }

// 默认运动学限值单目标移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(const std::vector<double>& target)
{
    return impl_->MoveJoint(target);
}

// 默认运动学限值多点位移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(const std::vector<std::vector<double>>& waypoints)
{
    return impl_->MoveJoint(waypoints);
}

// 时间约束单目标移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(const std::vector<double>& target,
                                                      const trajectory::TimeLimitedStrategy& strategy)
{
    return impl_->MoveJoint(target, strategy);
}

// 时间约束多点位移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(
    const std::vector<std::vector<double>>& waypoints, const trajectory::TimeLimitedStrategy& strategy)
{
    return impl_->MoveJoint(waypoints, strategy);
}

// 运动学约束单目标移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(const std::vector<double>& target,
                                                      const trajectory::KinematicLimitedStrategy& strategy)
{
    return impl_->MoveJoint(target, strategy);
}

// 运动学约束多点位移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(
    const std::vector<std::vector<double>>& waypoints, const trajectory::KinematicLimitedStrategy& strategy)
{
    return impl_->MoveJoint(waypoints, strategy);
}

// 自碰撞避障单目标移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(const std::vector<double>& target,
                                                      const trajectory::CollisionAvoidanceStrategy& strategy)
{
    return impl_->MoveJoint(target, strategy);
}

// 自碰撞避障多点位移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveJoint(
    const std::vector<std::vector<double>>& waypoints, const trajectory::CollisionAvoidanceStrategy& strategy)
{
    return impl_->MoveJoint(waypoints, strategy);
}

// 默认运动学限值笛卡尔移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveCartesianPtp(const arm_controller_driver::Pose& target)
{
    return impl_->MoveCartesianPtp(target);
}

// 时间约束笛卡尔移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveCartesianPtp(
    const arm_controller_driver::Pose& target, const trajectory::TimeLimitedStrategy& strategy)
{
    return impl_->MoveCartesianPtp(target, strategy);
}

// 运动学约束笛卡尔移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveCartesianPtp(
    const arm_controller_driver::Pose& target, const trajectory::KinematicLimitedStrategy& strategy)
{
    return impl_->MoveCartesianPtp(target, strategy);
}

// 自碰撞避障笛卡尔移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveCartesianPtp(
    const arm_controller_driver::Pose& target, const trajectory::CollisionAvoidanceStrategy& strategy)
{
    return impl_->MoveCartesianPtp(target, strategy);
}

// 单段笛卡尔直线移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveCartesianLine(
    const arm_controller_driver::CartesianLineTrajectoryCalculatorTarget& target)
{
    return impl_->MoveCartesianLine(target);
}

// 多段笛卡尔直线移动直接转发到 Impl。
std::future<SDKResult<void>> ArmController::MoveCartesianLine(
    const std::vector<arm_controller_driver::CartesianLineTrajectoryCalculatorTarget>& targets)
{
    return impl_->MoveCartesianLine(targets);
}

// 默认运动学回零直接转发到 Impl。
std::future<SDKResult<void>> ArmController::Homing()
{
    return impl_->Homing();
}

// 时间约束回零直接转发到 Impl。
std::future<SDKResult<void>> ArmController::Homing(const trajectory::TimeLimitedStrategy& strategy)
{
    return impl_->Homing(strategy);
}

// 运动学约束回零直接转发到 Impl。
std::future<SDKResult<void>> ArmController::Homing(const trajectory::KinematicLimitedStrategy& strategy)
{
    return impl_->Homing(strategy);
}

// 自碰撞避障回零直接转发到 Impl。
std::future<SDKResult<void>> ArmController::Homing(const trajectory::CollisionAvoidanceStrategy& strategy)
{
    return impl_->Homing(strategy);
}

// 状态读取直接访问驱动。
SDKResult<void> ArmController::GetJointStates(std::vector<arm_controller_driver::JointState>& out) { return impl_->GetJointStates(out); }

// 当前末端位姿查询直接访问驱动和独立运动学计算器。
SDKResult<void> ArmController::GetEndPose(arm_controller_driver::Pose& out)
{
    return impl_->GetEndPose(out);
}

// 直接返回底层驱动生效的关节名；驱动未打开或已关闭时返回空列表。
std::vector<std::string> ArmController::JointNames() const
{
    return impl_->driver_ ? impl_->driver_->JointNames() : std::vector<std::string>{};
}

// 返回构造时保存的 URDF XML；在生命周期各阶段均保持稳定，未设置时为空字符串。
const std::string& ArmController::GetUrdfXml() const { return impl_->cfg_.arm.urdf_xml; }

}  // namespace xr
