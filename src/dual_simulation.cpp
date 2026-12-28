// 两个控制器共用一个 MuJoCo 时钟和主摄窗口；每个控制器只持有自己的设备端点。
#include <span_sdk/camera.h>
#include <span_sdk/config.h>
#ifdef SPAN_WITH_MUJOCO
#include "dual_simulation.h"
#include "logger/logging.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <mutex>
#include <utility>

namespace xr::detail {
namespace {
bool EnvViewerDisabled() {
  const char* v = std::getenv("SPAN_SIM_VIEWER");
  return v && (std::strcmp(v, "0") == 0 || std::strcmp(v, "false") == 0 || std::strcmp(v, "FALSE") == 0);
}

/** @brief 定位实际加载的 SDK 动态库。
 * @return 动态库所在目录，定位失败时返回空路径。
 */
std::filesystem::path SdkDirectory()
{
  static const int anchor = 0;
  Dl_info info{};
  if (!dladdr(&anchor, &info) || !info.dli_fname)
  {
    return {};
  }
  std::error_code ec;
  return std::filesystem::canonical(info.dli_fname, ec).parent_path();
}
}  // namespace

std::shared_ptr<span_mujoco::SimRobot> CreateSimRobot(const std::string& model_path,
                                                      const char* default_model_name,
                                                      bool enable_viewer)
{
  span_mujoco::SimulationConfig options;
  options.sim = true;
  options.viewer = options.auto_viewer = enable_viewer && !EnvViewerDisabled();
  options.model_path = model_path;
  if (model_path.empty() || options.auto_viewer)
  {
    const auto dir = SdkDirectory();
    if (dir.empty())
    {
      XRLOG_ERROR(span_sdk) << "Cannot locate the Span SDK library for simulation";
      return nullptr;
    }
    // 构建树和安装包各自使用同一套模型和窗口，避免误用工作目录或旧源码中的资源。
    std::error_code ec;
    const bool in_build = std::filesystem::is_directory(dir / "span_sim", ec);
    if (model_path.empty())
    {
      const auto scenes = dir / (in_build ? "span_sim/models/scenes" : SPAN_INSTALLED_MODELS);
      options.model_path = (scenes / default_model_name).lexically_normal().string();
    }
    if (options.auto_viewer)
    {
      const auto bin = dir / (in_build ? "span_sim" : SPAN_INSTALLED_VIEWER_DIR);
      options.viewer_executable = (bin / SPAN_SIM_VIEWER).lexically_normal().string();
    }
  }
  std::string reason;
  auto robot = span_mujoco::SimRobot::Create(options, reason);
  if (!robot)
  {
    XRLOG_ERROR(span_sdk) << "MuJoCo: " << reason;
  }
  return robot;
}

#ifdef SPAN_DUAL_MODEL
class DesktopDualScene final : public DualSimScene {
 public:
  DesktopDualScene(std::array<SimCommands, 2> holds, std::string model_path, bool enable_viewer)
      : holds_(std::move(holds)), model_path_(std::move(model_path)), enable_viewer_(enable_viewer) {}
  SimError Attach(std::size_t side, std::shared_ptr<span_mujoco::SimRobot>& out) override;
  SimError Start(std::size_t side) override;
  SimError Stop(std::size_t side) override;
  bool ViewerClosed() const override;
  bool IsRunning(std::size_t side) const override;
  void Detach(std::size_t side) override;
  bool Submit(std::size_t side, const SimCommands& batch, bool started) override;
  std::shared_ptr<span_mujoco::SimRobot> Robot() const override;

 private:
  bool Hold(std::size_t side);
  mutable std::mutex mutex_;
  std::shared_ptr<span_mujoco::SimRobot> robot_;
  std::array<bool, 2> claimed_{};
  enum class RunState { Fresh, Active, Stopped };
  std::array<RunState, 2> run_state_{};
  std::array<SimCommands, 2> holds_;
  std::string model_path_;
  bool enable_viewer_ = true;
};

bool DesktopDualScene::Hold(std::size_t side) {
  const auto feedback = robot_->ReadState();
  auto frame = holds_[side];
  for (auto& cmd : frame) {
    const auto it = std::find_if(feedback.joints.begin(), feedback.joints.end(),
        [&](const auto& j) { return j.joint_name == cmd.joint_name; });
    if (it == feedback.joints.end()) return false;
    cmd.position = it->position;
    cmd.torque = it->bias_torque;
  }
  return robot_->SubmitGroup(frame);
}

SimError DesktopDualScene::Attach(std::size_t side, std::shared_ptr<span_mujoco::SimRobot>& out) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (claimed_[side]) return SimError::kEndpointBusy;
  if (!robot_) {
    robot_ = CreateSimRobot(model_path_, SPAN_DUAL_MODEL, enable_viewer_);
    if (!robot_) return SimError::kModelFailed;
    // 左右 start 可以顺序调用；在任何一侧开始物理步进前，另一侧也有完整保持命令。
    if (robot_->ReadState().joints.size() != 14 || !Hold(0) || !Hold(1)) {
      robot_.reset();
      return SimError::kInvalidConfig;
    }
  }
  claimed_[side] = true;
  out = robot_;
  return SimError::kOk;
}

SimError DesktopDualScene::Start(std::size_t side) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& peer = run_state_[1 - side];
  if (!robot_->IsRunning()) {
    if (peer == RunState::Active) {
      // 首次接入时若用户刚刚关窗，让演示正常退出；显式重启则停住另一侧的旧目标。
      if (run_state_[side] == RunState::Fresh) return SimError::kStartFailed;
      if (!Hold(1 - side)) return SimError::kModelFailed;
      peer = RunState::Stopped;
    }
    robot_->Start();
  }
  if (!robot_->IsRunning()) return SimError::kStartFailed;
  run_state_[side] = RunState::Active;
  return SimError::kOk;
}

SimError DesktopDualScene::Stop(std::size_t side) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (run_state_[side] != RunState::Active) return SimError::kOk;
  run_state_[side] = RunState::Stopped;
  const bool held = Hold(side);
  if (run_state_[1 - side] != RunState::Active) robot_->Stop();
  return held && !robot_->ViewerFailed() ? SimError::kOk : SimError::kModelFailed;
}

bool DesktopDualScene::ViewerClosed() const {
  std::lock_guard<std::mutex> lock(mutex_);
  // 主动 stop 会清除活跃状态；控制线程自身出错时，物理场景仍然在运行。
  return (run_state_[0] == RunState::Active || run_state_[1] == RunState::Active) && robot_ && !robot_->IsRunning() && !robot_->ViewerFailed();
}

bool DesktopDualScene::IsRunning(std::size_t side) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return run_state_[side] == RunState::Active && robot_->IsRunning();
}

bool DesktopDualScene::Submit(std::size_t side, const SimCommands& batch, bool started) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (started && run_state_[side] != RunState::Active) return false;
  const auto& expected = holds_[side];
  if (batch.size() != expected.size()) return false;
  for (std::size_t i = 0; i < batch.size(); ++i) {
    if (batch[i].joint_name != expected[i].joint_name) return false;
  }
  return robot_->SubmitGroup(batch);
}

void DesktopDualScene::Detach(std::size_t side) {
  std::lock_guard<std::mutex> lock(mutex_);
  claimed_[side] = false;
  if (!claimed_[1 - side] && robot_) {
    robot_.reset();
    run_state_ = {};
  }
}

std::shared_ptr<span_mujoco::SimRobot> DesktopDualScene::Robot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return robot_;
}

/** @brief 按设备轴序整理保持增益，支持控制器逻辑关节名重排。
 * @param cfg 此侧控制器配置。 @param side 左右索引。 @param frame 接收保持模板。 @return 配置有效时为 true。
 */
static bool HoldProfile(const Config& cfg, std::size_t side, SimCommands& frame) {
  const auto& params = cfg.arm_params;
  if (params.joint_names.size() != 6 || params.kp.size() != 6 || params.kd.size() != 6 ||
      (!cfg.arm.joint_names.empty() && cfg.arm.joint_names.size() != 7)) return false;
  for (const auto& name : cfg.arm.joint_names) {
    if (name.empty() || std::count(cfg.arm.joint_names.begin(), cfg.arm.joint_names.end(), name) != 1) return false;
  }
  for (std::size_t axis = 0; axis < 7; ++axis) {
    span_mujoco::MitCommand cmd{DualJointName(side, axis)};
    if (axis < 6) {
      const auto name = cfg.arm.joint_names.empty() ? "arm_joint" + std::to_string(axis + 1) : cfg.arm.joint_names[axis];
      auto it = std::find(params.joint_names.begin(), params.joint_names.end(), name);
      if (name.empty() || it == params.joint_names.end() || std::count(params.joint_names.begin(), params.joint_names.end(), name) != 1) return false;
      const auto index = it - params.joint_names.begin();
      cmd.kp = params.kp[index];
      cmd.kd = params.kd[index];
    } else {
      const auto gripper = cfg.arm.joint_names.empty() ? std::string("gripper") : cfg.arm.joint_names.back();
      if (gripper.empty() || gripper != cfg.gripper_params.joint_name ||
          std::find(params.joint_names.begin(), params.joint_names.end(), gripper) != params.joint_names.end()) return false;
      cmd.kp = cfg.gripper_params.kp;
      cmd.kd = cfg.gripper_params.kd;
    }
    if (!std::isfinite(cmd.kp) || !std::isfinite(cmd.kd) || cmd.kp < 0 || cmd.kd < 0) return false;
    frame.push_back(cmd);
  }
  return true;
}
#endif
}  // namespace xr::detail
#endif

namespace xr {
SDKResult<void> ConfigureDualArmSimulation(Config& left, Config& right, const std::string& model_path) {
  if (&left == &right) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
#ifdef SPAN_DUAL_MODEL
  if (left.arm.gripper != arm_controller_driver::GripperType::kArtiXonGGripperV1 ||
      right.arm.gripper != arm_controller_driver::GripperType::kArtiXonGGripperV1) return SDKResult<void>::Err(SDKError::UNSUPPORTED_MODEL);
  std::array<detail::SimCommands, 2> holds;
  if (!detail::HoldProfile(left, 0, holds[0]) || !detail::HoldProfile(right, 1, holds[1])) return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
  std::string resolved_model = model_path;
  if (resolved_model.empty()) resolved_model = left.simulation_model_path;
  if (resolved_model.empty()) resolved_model = right.simulation_model_path;
  const bool enable_viewer = left.simulation_viewer && right.simulation_viewer;
  auto scene = std::make_shared<detail::DesktopDualScene>(std::move(holds), std::move(resolved_model), enable_viewer);
  auto l = std::make_shared<detail::SimArmBinding>(detail::SimArmBinding{scene, 0});
  auto r = std::make_shared<detail::SimArmBinding>(detail::SimArmBinding{scene, 1});
  left.simulation_arm = std::move(l);
  right.simulation_arm = std::move(r);
  left.simulation = right.simulation = true;
  return SDKResult<void>::Ok();
#else
  (void)model_path;
  return SDKResult<void>::Err(SDKError::UNSUPPORTED_ENDPOINT);
#endif
}

SDKResult<void> ConfigureSimulationCamera(CameraParam& param, const Config& arm_config, const std::string& camera_name) {
  if (!arm_config.simulation || camera_name.empty()) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
#ifdef SPAN_HAS_SIM_CAMERA
  // 只有双臂配置有唯一的场景身份，单臂由调用方传入已启动的控制器。
  if (!arm_config.simulation_arm) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
  auto scene = arm_config.simulation_arm->scene;
  param.simulation_source = std::make_shared<detail::SimCameraSource>(
      detail::SimCameraSource{[scene] { return scene->Robot(); }});
  param.device = "sim://" + camera_name;
  return SDKResult<void>::Ok();
#else
  (void)param;
  return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
#endif
}
}  // namespace xr
