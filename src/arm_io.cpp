// 将 arm_control 的设备调用转发到 CAN，或转换为 SimRobot 的 MIT 命令与反馈。
#include "arm_io.h"
#include <utility>

#ifdef SPAN_WITH_MUJOCO
#include "dual_simulation.h"
#include <algorithm>
#include <array>
#include <atomic>
#endif

namespace xr::detail {
namespace {
using Driver = arm_controller_driver::ArmControllerDriver;
using Mode = arm_controller_driver::ControlMode;

class CanIo final : public ArmIo {
 public:
  explicit CanIo(std::unique_ptr<Driver> driver) : driver_(std::move(driver)) {}
  Error Start() override { return driver_->Start(Mode::kMit); }
  Error Reset() override { return driver_->Reset(); }
  Error Stop() override { return driver_->Stop(); }
  Error Close() override { return driver_->Close(); }
  Error Read(State& out) override { return driver_->Read(out); }
  Error Write(const Commands& commands) override { return driver_->Write(commands); }
  const std::vector<std::string>& JointNames() const override { return driver_->GetJointNames(); }

 private:
  std::unique_ptr<Driver> driver_;
};

#ifdef SPAN_WITH_MUJOCO
class MujocoIo final : public ArmIo {
 public:
  ~MujocoIo() override { Close(); }

  /** @brief 加载 MuJoCo 场景并将 SDK 的逻辑关节映射到模型执行器。
   * @param cfg 受控关节配置。 @return 模型或映射错误时拒绝启动。
   */
  Error Open(const Config& cfg) {
    if (cfg.arm.gripper != arm_controller_driver::GripperType::kArtiXonGGripperV1) return Error::kUnsupportedModel;
    binding_ = cfg.simulation_arm;
    if (binding_) {
      auto error = binding_->scene->Attach(binding_->side, robot_);
      if (error != Error::kOk) return error;
    } else {
      robot_ = CreateSimRobot(cfg.simulation_model_path, SPAN_SIM_MODEL, cfg.simulation_viewer);
      if (!robot_) return Error::kModelFailed;
    }

    // 设备名顺序与真机一致：型号默认名或调用方指定的物理顺序，独立于运控计算器顺序。
    names_ = cfg.arm.joint_names;
    if (names_.empty()) names_ = {"arm_joint1", "arm_joint2", "arm_joint3", "arm_joint4",
                                  "arm_joint5", "arm_joint6", "gripper"};
    const auto joints = robot_->ReadState().joints;
    if (joints.size() != (binding_ ? 14 : slots_.size()) || names_.size() != slots_.size()) return Error::kInvalidConfig;
    for (std::size_t i = 0; i < slots_.size(); ++i) {
      if (names_[i].empty() || std::count(names_.begin(), names_.end(), names_[i]) != 1) return Error::kInvalidConfig;
      const auto name = binding_ ? DualJointName(binding_->side, i) : ModelJointName(i);
      const auto it = std::find_if(joints.begin(), joints.end(), [&](const auto& j) { return j.joint_name == name; });
      if (it == joints.end()) return Error::kInvalidConfig;
      slots_[i] = static_cast<std::size_t>(it - joints.begin());
      batch_.push_back({name});
    }
    return Error::kOk;
  }

  Error Start() override {
    if (binding_) {
      const auto error = binding_->scene->Start(binding_->side);
      started_ = error == Error::kOk;
      return error;
    }
    robot_->Start();
    started_ = robot_->IsRunning();
    return started_ ? Error::kOk : Error::kStartFailed;
  }
  Error Reset() override { return Error::kUnsupportedEndpoint; }
  Error Stop() override {
    const bool was_started = started_.exchange(false);
    if (binding_) return binding_->scene->Stop(binding_->side);
    robot_->Stop();
    return was_started && robot_->ViewerFailed() ? Error::kModelFailed : Error::kOk;
  }
  Error Close() override {
    if (binding_ && robot_) {
      Stop();
      binding_->scene->Detach(binding_->side);
    }
    robot_.reset();
    return Error::kOk;
  }
  std::weak_ptr<span_mujoco::SimRobot> SimulationRobot() const override { return robot_; }
  const std::vector<std::string>& JointNames() const override { return names_; }
  Error Read(State& out) override {
    const auto state = robot_->ReadState();
    const bool running = binding_ ? binding_->scene->IsRunning(binding_->side) : robot_->IsRunning();
    const auto status = started_ && running ? arm_controller_driver::MotorStatus::kEnabled : arm_controller_driver::MotorStatus::kDisabled;
    out.resize(slots_.size());
    for (std::size_t i = 0; i < slots_.size(); ++i) {
      const auto& j = state.joints[slots_[i]];
      out[i] = {names_[i], j.position, j.velocity, j.torque, status};
    }
    // start 前也要读初始姿态；运行中关窗则让 SDK 结束运动循环。
    if (status == arm_controller_driver::MotorStatus::kDisabled && started_)
      return robot_->ViewerFailed() ? Error::kModelFailed : Error::kNotStarted;
    return Error::kOk;
  }
  Error Write(const Commands& commands) override {
    if (commands.empty()) return Error::kInvalidArgument;
    for (const auto& cmd : commands) {
      const auto index = std::find(names_.begin(), names_.end(), cmd.joint_name);
      if (index == names_.end()) return Error::kInvalidArgument;
      const bool torque = cmd.mode == Mode::kTorque;
      if (!torque && cmd.mode != Mode::kMit) return Error::kModeSwitchFailed;
    }
    for (const auto& cmd : commands) {
      const auto index = std::find(names_.begin(), names_.end(), cmd.joint_name);
      const bool torque = cmd.mode == Mode::kTorque;
      auto& motor = batch_[static_cast<std::size_t>(index - names_.begin())];
      motor.position = cmd.position;
      motor.velocity = cmd.velocity;
      motor.kp = torque ? 0.0 : cmd.kp;
      motor.kd = torque ? 0.0 : cmd.kd;
      motor.torque = cmd.torque;
    }
    const bool accepted = binding_ ? binding_->scene->Submit(binding_->side, batch_, started_) : robot_->Submit(batch_);
    return accepted ? Error::kOk : Error::kInvalidArgument;
  }

 private:
  std::shared_ptr<span_mujoco::SimRobot> robot_;
  std::shared_ptr<const SimArmBinding> binding_;
  std::vector<std::string> names_;
  std::array<std::size_t, 7> slots_{};
  std::vector<span_mujoco::MitCommand> batch_;
  std::atomic<bool> started_{false};
};
#endif
}  // namespace

ArmIo::Error OpenArmIo(const Config& cfg, std::unique_ptr<ArmIo>& out) {
  if (!cfg.simulation) {
    if (cfg.simulation_arm) return ArmIo::Error::kInvalidConfig;  // 已绑定的仿真端不能回退 CAN。
    std::unique_ptr<Driver> driver;
    auto error = Driver::Open(cfg.arm, driver);
    if (error != ArmIo::Error::kOk) return error;
    if (!driver) return ArmIo::Error::kInvalidConfig;
    out = std::make_unique<CanIo>(std::move(driver));
    return ArmIo::Error::kOk;
  }
#ifdef SPAN_WITH_MUJOCO
  auto driver = std::make_unique<MujocoIo>();
  auto error = driver->Open(cfg);
  if (error == ArmIo::Error::kOk) out = std::move(driver);
  return error;
#else
  return ArmIo::Error::kUnsupportedEndpoint;
#endif
}
}  // namespace xr::detail
