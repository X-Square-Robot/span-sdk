// 单臂示例共用的反馈检查，不修改控制器配置或运动限值。
#include "sim_feedback.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace example {
namespace {
using namespace std::chrono_literals;

// 仅六轴需要停稳，夹爪可以独立运动。
bool Settled(const ArmState& state) {
  return std::all_of(state.begin(), state.begin() + 6, [](const auto& j) { return std::abs(j.velocity) < 0.05; });
}

template<typename Sample>
xr::SDKResult<void> WaitUntil(Sample sample) {
  const auto deadline = std::chrono::steady_clock::now() + 20s;
  do {
    bool reached = false;
    const auto result = sample(reached);
    if (!result.is_success || reached) return result;
    std::this_thread::sleep_for(20ms);
  } while (std::chrono::steady_clock::now() < deadline);
  std::fprintf(stderr, "Timed out waiting for simulation feedback.\n");
  return xr::SDKResult<void>::Err(xr::SDKError::TRAJECTORY_FAILED);
}
}  // namespace

xr::SDKResult<void> WaitForState(xr::ArmController& arm, const std::function<bool(const ArmState&)>& reached) {
  ArmState state;
  return WaitUntil([&](bool& done) {
    const auto result = arm.GetJointStates(state);
    if (!result.is_success) return result;
    if (state.size() != 7) return xr::SDKResult<void>::Err(xr::SDKError::READ_FAILED);
    done = reached(state);
    return xr::SDKResult<void>::Ok();
  });
}

xr::SDKResult<void> WaitForPose(xr::ArmController& arm, const arm_controller_driver::Pose& target) {
  ArmState state;
  return WaitUntil([&](bool& done) {
    auto result = arm.GetJointStates(state);
    if (!result.is_success) return result;
    if (state.size() != 7) return xr::SDKResult<void>::Err(xr::SDKError::READ_FAILED);
    if (!Settled(state)) return xr::SDKResult<void>::Ok();
    arm_controller_driver::Pose actual;
    result = arm.GetEndPose(actual);
    if (!result.is_success) return result;
    const double distance = std::hypot(actual.x - target.x, actual.y - target.y, actual.z - target.z);
    const double dot = actual.qx * target.qx + actual.qy * target.qy + actual.qz * target.qz + actual.qw * target.qw;
    done = distance < 0.003 && std::abs(dot) > std::cos(0.02);
    return xr::SDKResult<void>::Ok();
  });
}

xr::SDKResult<void> FinishCartesianHome(xr::ArmController& arm) {
  // 首先确认已离开初始 Idle，再把 Idle 排在 Homing 后面。即使一开始就在零位也不会提前继续。
  auto result = WaitForState(arm, [&](const ArmState&) { return arm.GetMode() == xr::Mode::MOVE_CARTESIAN; });
  if (!result.is_success) return result;
  result = arm.SetMode(xr::Mode::IDLE).get();
  if (!result.is_success) return result;
  result = WaitForState(arm, [&](const ArmState& s) {
    return arm.GetMode() == xr::Mode::IDLE && Settled(s) &&
           std::all_of(s.begin(), s.begin() + 6, [](const auto& j) { return std::abs(j.position) < 0.02; });
  });
  return result.is_success ? arm.SetMode(xr::Mode::MOVE_CARTESIAN).get() : result;
}
}  // namespace example
