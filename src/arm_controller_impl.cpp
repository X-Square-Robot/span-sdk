#include "arm_controller_impl.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef __APPLE__
#include <pthread.h>
#else
// 放在标准头之后。libstdc++ 会先打开 _GNU_SOURCE，pthread_setaffinity_np、pthread_setname_np 和 CPU_SET 才可见。
#include <pthread.h>
#include <sched.h>
#endif

#include "logger/logging.h"
#include "sdk_log.h"

namespace xr {
namespace {

using arm_controller_driver::ActuatorCommand;
using arm_controller_driver::Error;
using arm_controller_driver::JointCollisionTrajectoryCalculatorTarget;
using arm_controller_driver::JointImpedanceCalculatorTarget;
using arm_controller_driver::JointPositions;
using arm_controller_driver::JointState;
using arm_controller_driver::JointTrajectory;
using arm_controller_driver::JointTrajectoryCalculatorParams;
using arm_controller_driver::JointTrajectoryCalculatorTarget;
using arm_controller_driver::Pose;
using arm_controller_driver::TrajectoryPoint;
using CartesianLineTarget = arm_controller_driver::CartesianLineTrajectoryCalculatorTarget;
using Clock = std::chrono::steady_clock;
using JointStateVec = std::vector<JointState>;
using Waypoints = std::vector<std::vector<double>>;

// 同步失败时直接返回一个已完成的失败 Future。
std::future<SDKResult<void>> ReadyFuture(SDKResult<void> result)
{
    std::promise<SDKResult<void>> promise;
    std::future<SDKResult<void>> future = promise.get_future();
    promise.set_value(std::move(result));
    return future;
}

// 返回模式名称
const char* ModeName(Mode mode)
{
    static constexpr std::array<const char*, 7> kModeNames{
        "Idle", "MoveJoint", "MoveCartesian", "GravityCompensation", "ServoJoint", "ServoCartesian", "PassThrough"};
    const auto index = static_cast<std::size_t>(mode);
    return index < kModeNames.size() ? kModeNames[index] : "Unknown";
}

// 机械臂关节数（不含夹爪）。
constexpr std::size_t kArmJointCount = 6;
// 含夹爪时的总关节数。
constexpr std::size_t kArmWithGripperJointCount = 7;
// SDK 控制工作线程名；Linux 内核 TASK_COMM_LEN 为 16 字节（含结尾 '\0'），有效长度不超过 15。
constexpr char kWorkerThreadName[] = "sdk_controller";
static_assert(sizeof(kWorkerThreadName) <= 16, "Linux thread name must be at most 15 characters");

/**
 * @brief 为当前 SDK 控制线程设置系统线程名，便于监控调度策略和 CPU 亲和性。
 * @param name 线程名字符串，Linux 下长度不得超过 15 字符。
 * @return 无。设置失败时仅记录警告，不影响控制线程运行。
 */
void SetWorkerThreadName(const char* name)
{
#ifdef __APPLE__
    const int err = pthread_setname_np(name);
#else
    const int err = pthread_setname_np(pthread_self(), name);
#endif
    if (err != 0)
    {
        XRLOG_WARNING(span_sdk) << "SDK worker thread rename failed: name=" << name << ", err=" << err;
    }
}

/**
 * @brief 在当前 SDK 控制线程上应用 CPU 亲和性和实时调度优先级。
 * @param thread_priority Linux SCHED_FIFO 优先级，范围 [0, 99]；0 表示不提升实时优先级。
 * @param cpu_affinity Linux 逻辑核号列表；空列表表示不绑核，越界核号会被忽略。
 * @return 无。系统调用失败时记录警告并保持当前调度状态，不影响控制线程继续运行。
 */
void ApplyWorkerThreadScheduling(int thread_priority, const std::vector<int>& cpu_affinity)
{
#ifdef __APPLE__
    // macOS 不支持 Linux SCHED_FIFO；核亲和性字段同样忽略，不读取也不记录日志。
    (void)thread_priority;
    (void)cpu_affinity;
#else
    // 先绑定 CPU，使后续实时优先级作用于预期的逻辑核集合。
    if (!cpu_affinity.empty())
    {
        cpu_set_t set;
        CPU_ZERO(&set);
        int kept = 0;
        for (int cpu : cpu_affinity)
        {
            // CPU_SET 对越界核号属于未定义行为，因此跳过无效核号并继续尝试其余核号。
            if (cpu < 0 || cpu >= CPU_SETSIZE)
            {
                XRLOG_WARNING(span_sdk) << "worker cpu " << cpu << " ignored, out of [0, " << CPU_SETSIZE << ")";
                continue;
            }
            CPU_SET(cpu, &set);
            ++kept;
        }
        if (kept == 0)
        {
            // 空掩码无法绑定，保持原亲和性并让 SDK 控制线程继续运行。
            XRLOG_WARNING(span_sdk) << "cpu affinity has no usable cpu, SDK worker thread stays unbound";
        }
        else
        {
            const int err = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
            if (err != 0)
            {
                XRLOG_WARNING(span_sdk) << "SDK worker cpu affinity failed err=" << err
                                        << ", worker thread stays unbound";
            }
            else
            {
                XRLOG_INFO(span_sdk) << "SDK worker thread cpu affinity count=" << kept;
            }
        }
    }

    // 再按配置提升实时优先级；0 表示维持普通优先级，不发起系统调用也不记录警告。
    if (thread_priority > 0)
    {
        sched_param param{};
        param.sched_priority = thread_priority;
        const int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
        // 缺少 rtprio 或 CAP_SYS_NICE 时通常返回 EPERM，保持普通优先级继续运行。
        if (err != 0)
        {
            XRLOG_WARNING(span_sdk) << "SDK worker SCHED_FIFO " << thread_priority << " failed err=" << err
                                    << ", worker thread keeps normal priority";
        }
        else
        {
            XRLOG_INFO(span_sdk) << "SDK worker thread SCHED_FIFO priority=" << thread_priority;
        }
    }
#endif
}

// 驱动错误码和 SDK 错误码按固定数值一一对应；Error::kOk 映射为成功结果。
SDKResult<void> FromDriver(Error error)
{
    if (error == Error::kOk) return SDKResult<void>::Ok();
    return SDKResult<void>::Err(static_cast<SDKError>(static_cast<std::uint32_t>(error)));
}

// 空数组视为有效；任何 NaN/Inf 都无效。
bool AllFinite(const std::vector<double>& values)
{
    return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

// 检查数值数组长度和有限性，失败时记录字段名。
bool CheckValues(const std::vector<double>& values, std::size_t expected, const char* field)
{
    if (values.size() != expected)
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: count=" << values.size()
                               << ", expected=" << expected;
        return false;
    }
    if (!AllFinite(values))
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: contains a non-finite value";
        return false;
    }
    return true;
}

// 检查正数数组长度和有限性，失败时记录字段名。
bool CheckPositiveValues(const std::vector<double>& values, std::size_t expected, const char* field)
{
    if (values.size() != expected)
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: count=" << values.size() << ", expected=" << expected;
        return false;
    }
    if (!std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value) && value > 0.0; }))
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: expected finite values > 0";
        return false;
    }
    return true;
}

// 时间、周期等标量必须是有限正数。
bool CheckPositive(double value, const char* field)
{
    if (!(value > 0) || !std::isfinite(value))
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: value=" << value
                               << ", expected finite value > 0";
        return false;
    }
    return true;
}

// 轨迹时长等标量允许为 0（自动规划），但必须非负且有限。
bool CheckNonNegative(double value, const char* field)
{
    if (!std::isfinite(value) || value < 0.0)
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: value=" << value << ", expected finite value >= 0";
        return false;
    }
    return true;
}

// 检查 waypoint 列表非空且每个目标都是 6 个有限数值。
bool CheckWaypoints(const Waypoints& waypoints, const char* field)
{
    if (waypoints.empty())
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: empty waypoints";
        return false;
    }
    for (const std::vector<double>& point : waypoints)
        if (!CheckValues(point, kArmJointCount, field)) return false;
    return true;
}

/**
 * @brief 检查笛卡尔位姿的位置和四元数是否可用于 IK。
 * @param pose 待检查位姿。
 * @param field 日志字段名。
 * @return 所有字段有限且四元数范数大于 0 时返回 true。
 */
bool CheckPose(const Pose& pose, const char* field)
{
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z) || !std::isfinite(pose.qx) ||
        !std::isfinite(pose.qy) || !std::isfinite(pose.qz) || !std::isfinite(pose.qw))
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: pose contains a non-finite value";
        return false;
    }

    const double quaternion_norm = std::hypot(std::hypot(pose.qx, pose.qy), std::hypot(pose.qz, pose.qw));
    if (!(quaternion_norm > 0.0) || !std::isfinite(quaternion_norm))
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: quaternion norm must be finite and greater than 0";
        return false;
    }
    return true;
}

/**
 * @brief 检查透传命令的关节名、控制模式和数值字段。
 * @param command 待检查的驱动命令。
 * @return 字段有效返回 true，否则记录错误并返回 false。
 */
bool CheckDriverCommand(const ActuatorCommand& command)
{
    if (command.joint_name.empty() || !std::isfinite(command.position) || !std::isfinite(command.velocity) ||
        !std::isfinite(command.torque) || !std::isfinite(command.kp) || !std::isfinite(command.kd))
    {
        XRLOG_ERROR(span_sdk) << "driver command rejected: invalid joint name or non-finite field";
        return false;
    }
    switch (command.mode)
    {
        case arm_controller_driver::ControlMode::kMit:
        case arm_controller_driver::ControlMode::kTorque: return true;
    }
    XRLOG_ERROR(span_sdk) << "driver command rejected: invalid control mode";
    return false;
}

/**
 * @brief 检查笛卡尔直线目标列表。
 * @param targets 待检查的目标列表。
 * @return 列表非空且每个目标位姿及运动约束都有效时返回 true。
 */
bool CheckCartesianLineTargets(const std::vector<CartesianLineTarget>& targets)
{
    if (targets.empty())
    {
        XRLOG_ERROR(span_sdk) << "move_cartesian_line.targets rejected: empty targets";
        return false;
    }
    for (const CartesianLineTarget& target : targets)
    {
        if (!CheckPose(target, "move_cartesian_line.targets") ||
            !CheckPositive(target.max_linear_velocity, "move_cartesian_line.max_linear_velocity") ||
            !CheckPositive(target.max_linear_acceleration, "move_cartesian_line.max_linear_acceleration") ||
            !CheckPositive(target.max_angular_velocity, "move_cartesian_line.max_angular_velocity") ||
            !CheckPositive(target.max_angular_acceleration, "move_cartesian_line.max_angular_acceleration") ||
            !CheckNonNegative(target.duration, "move_cartesian_line.duration"))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 从驱动反馈按配置关节名提取机械臂关节位置。
 * @param state 驱动反馈。
 * @param joint_names 期望的 6 个机械臂关节名。
 * @param out 输出关节目标；失败时保持不变。
 * @return 成功返回 SDKResult<void>::Ok()，缺失、重复或非有限反馈返回 SDKResult<void>::Err(SDKError::INVALID_ARGUMENT)。
 */
SDKResult<void> JointPositionsFromState(const JointStateVec& state,
                                        const std::vector<std::string>& joint_names,
                                        JointPositions& out)
{
    if (joint_names.size() != kArmJointCount)
    {
        XRLOG_ERROR(span_sdk) << "feedback extraction rejected: config joint count=" << joint_names.size()
                                << ", expected=" << kArmJointCount;
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    JointPositions result;
    result.joint_names = joint_names;
    result.positions.reserve(kArmJointCount);
    for (const std::string& name : joint_names)
    {
        const auto joint = std::find_if(state.begin(), state.end(),
                                        [&name](const JointState& value) { return value.joint_name == name; });
        if (joint == state.end() || !std::isfinite(joint->position))
        {
            XRLOG_ERROR(span_sdk) << "feedback extraction rejected: missing or non-finite joint " << name;
            return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        }
        result.positions.push_back(joint->position);
    }
    out = std::move(result);
    return SDKResult<void>::Ok();
}

/**
 * @brief 按配置关节顺序重排运动学限值。
 * @param limits 调用方提供的限值。
 * @param expected_names 配置中的机械臂关节名。
 * @param out 重排后的限值。
 * @param field 日志字段名。
 * @return 配置或限值无效时返回对应错误码。
 */
SDKResult<void> NormalizeKinematicLimits(const trajectory::JointKinematicLimits& limits,
                                         const std::vector<std::string>& expected_names,
                                         trajectory::JointKinematicLimits& out,
                                         const char* field)
{
    if (expected_names.size() != kArmJointCount)
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: config joint count=" << expected_names.size()
                                << ", expected=" << kArmJointCount;
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    if (limits.joint_names.size() != kArmJointCount ||
        !CheckPositiveValues(limits.max_vel, kArmJointCount, "kinematic_limits.max_vel") ||
        !CheckPositiveValues(limits.max_acc, kArmJointCount, "kinematic_limits.max_acc") ||
        !CheckPositiveValues(limits.max_jerk, kArmJointCount, "kinematic_limits.max_jerk"))
    {
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    out = trajectory::JointKinematicLimits{};
    out.joint_names = expected_names;
    out.max_vel.resize(kArmJointCount);
    out.max_acc.resize(kArmJointCount);
    out.max_jerk.resize(kArmJointCount);

    std::array<bool, kArmJointCount> matched{};
    for (std::size_t target_index = 0; target_index < kArmJointCount; ++target_index)
    {
        const auto it = std::find(limits.joint_names.begin(), limits.joint_names.end(), expected_names[target_index]);
        if (it == limits.joint_names.end())
        {
            XRLOG_ERROR(span_sdk) << field << " rejected: missing joint " << expected_names[target_index];
            return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        }
        const std::size_t source_index = static_cast<std::size_t>(std::distance(limits.joint_names.begin(), it));
        if (matched[source_index])
        {
            XRLOG_ERROR(span_sdk) << field << " rejected: duplicate joint " << expected_names[target_index];
            return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        }
        matched[source_index] = true;
        out.max_vel[target_index] = limits.max_vel[source_index];
        out.max_acc[target_index] = limits.max_acc[source_index];
        out.max_jerk[target_index] = limits.max_jerk[source_index];
    }
    return SDKResult<void>::Ok();
}

/**
 * @brief 将不在允许集合中的驱动错误记录下来。
 * @param err 待检查的驱动错误。
 * @param args 允许接受的错误集合；为空时仅允许 Error::kOk。
 * @return 错误不在允许集合时返回该错误，否则返回 std::nullopt。
 */
template <typename... Args>
std::optional<Error> IsDriverError(const Error& err, Args... args)
{
    // 未指定允许集合时只接受 Ok；指定后仅接受列出的错误码。
    const bool all_not_equal = sizeof...(Args) == 0 ? (err != Error::kOk) : ((err != args) && ...);
    if (all_not_equal)
    {
        XRLOG_ERROR(span_sdk) << "driver error: " << ErrorInfo(FromDriver(err));
        return err;
    }
    return std::nullopt;
}

/**
 * @brief 基于 6 轴机械臂命令缓冲构造临时运动命令缓冲。
 * @param arm_commands 预填 6 个机械臂关节名的基础缓冲。
 * @param gripper_name 夹爪关节名。
 * @param include_gripper 为 true 时在末尾追加夹爪关节槽位。
 * @return 含 6 个或 7 个关节名的临时命令缓冲。
 */
std::vector<ActuatorCommand> MakeMotionCommands(const std::vector<ActuatorCommand>& arm_commands,
                                                const std::string& gripper_name,
                                                bool include_gripper)
{
    std::vector<ActuatorCommand> commands = arm_commands;
    if (include_gripper) commands.emplace_back().joint_name = gripper_name;
    return commands;
}

/**
 * @brief 构造时间约束轨迹规划参数。
 * @param duration_s 单段指定时长（秒），必须为正有限数。
 * @param joint_names 已校验的 6 个机械臂关节名。
 * @return 可直接交给 JointTrajectoryCalculator 的时间约束参数。
 * @note 上游计算器在指定 duration > 0 时仍强制校验限值数组非空且大于 0，
 *       因此填入占位正值 1.0，使默认限值关闭时 TimeLimitedStrategy 仍可用。
 */
JointMotionPlan MakeTimeLimitedPlan(double duration_s, const std::vector<std::string>& joint_names)
{
    JointMotionPlan plan;
    plan.segment_duration_s = duration_s;
    plan.limits.joint_names = joint_names;
    plan.limits.max_vel.assign(kArmJointCount, 1.0);
    plan.limits.max_acc.assign(kArmJointCount, 1.0);
    plan.limits.max_jerk.assign(kArmJointCount, 1.0);
    return plan;
}

}  // namespace

/**
 * @brief 单个异步控制任务的 Promise 状态。
 *
 * 正常完成时写入实际结果；尚未完成就被销毁时自动返回 TASK_CANCELLED，
 * 用于覆盖取消、模式切换和进程退出等路径。
 */
class ArmController::Impl::PromiseState
{
   public:
    /**
     * @brief 获取与当前 Promise 状态绑定的 Future。
     * @return 只能获取一次并等待控制线程结算的 Future。
     */
    std::future<SDKResult<void>> Future() { return promise_.get_future(); }

    /**
     * @brief 写入最终结果；重复调用不会再次修改 Promise。
     * @param result 要交给等待方的 SDK 结果。
     * @return 无。
     */
    void Complete(SDKResult<void> result) noexcept
    {
        if (completed_) return;
        completed_ = true;
        promise_.set_value(std::move(result));
    }

    // 未结算的 Future 在状态对象释放时统一以 TASK_CANCELLED 结束。
    ~PromiseState() { Complete(SDKResult<void>::Err(SDKError::TASK_CANCELLED)); }

   private:
    std::promise<SDKResult<void>> promise_;
    bool completed_{false};
};

// 在打开设备前校验频率、URDF XML、计算器参数和回零目标。
SDKResult<void> ArmController::Impl::CheckConfig() const
{
    if (cfg_.arm.frequency_hz < 100 || cfg_.arm.frequency_hz >= 500)
    {
        XRLOG_ERROR(span_sdk) << "config rejected: frequency_hz=" << cfg_.arm.frequency_hz
                               << ", expected range=[100, 500)";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.arm.thread_priority < 0 || cfg_.arm.thread_priority > 99)
    {
        XRLOG_ERROR(span_sdk) << "config.arm.thread_priority rejected: value=" << cfg_.arm.thread_priority
                              << ", expected range=[0, 99]";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.thread_priority < 0 || cfg_.thread_priority > 99)
    {
        XRLOG_ERROR(span_sdk) << "config.thread_priority rejected: value=" << cfg_.thread_priority
                              << ", expected range=[0, 99]";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (std::any_of(cfg_.arm.cpu_affinity.begin(), cfg_.arm.cpu_affinity.end(), [](int cpu) { return cpu < 0; }))
    {
        XRLOG_ERROR(span_sdk) << "config.arm.cpu_affinity rejected: contains negative cpu";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (std::any_of(cfg_.cpu_affinity.begin(), cfg_.cpu_affinity.end(), [](int cpu) { return cpu < 0; }))
    {
        XRLOG_ERROR(span_sdk) << "config.cpu_affinity rejected: contains negative cpu";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.thread_priority > 0 && cfg_.arm.thread_priority <= cfg_.thread_priority)
    {
        XRLOG_ERROR(span_sdk) << "config thread priority hierarchy rejected: arm.thread_priority="
                              << cfg_.arm.thread_priority << ", thread_priority=" << cfg_.thread_priority
                              << ", expected arm.thread_priority > thread_priority when thread_priority > 0";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.arm.urdf_xml.empty())
    {
        XRLOG_ERROR(span_sdk) << "config rejected: arm.urdf_xml is empty";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    if (cfg_.arm_params.joint_names.size() != kArmJointCount)
    {
        XRLOG_ERROR(span_sdk) << "config.arm_params.joint_names rejected: count="
                                << cfg_.arm_params.joint_names.size() << ", expected=" << kArmJointCount;
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (!CheckValues(cfg_.arm_params.kp, kArmJointCount, "config.arm_params.kp") ||
        !CheckValues(cfg_.arm_params.kd, kArmJointCount, "config.arm_params.kd"))
    {
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    if (cfg_.cartesian_params.joint_names != cfg_.arm_params.joint_names)
    {
        XRLOG_ERROR(span_sdk) << "config.cartesian_params.joint_names rejected: "
                                << "must match config.arm_params.joint_names";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.cartesian_qp_params.joint_names != cfg_.arm_params.joint_names)
    {
        XRLOG_ERROR(span_sdk) << "config.cartesian_qp_params.joint_names rejected: "
                              << "must match config.arm_params.joint_names";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    const double qp_period = 1.0 / static_cast<double>(cfg_.arm.frequency_hz);
    if (cfg_.cartesian_qp_params.period != qp_period)
    {
        XRLOG_ERROR(span_sdk) << "config.cartesian_qp_params.period rejected: value=" << cfg_.cartesian_qp_params.period
                              << ", expected=" << qp_period;
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.cartesian_line_params.joint_names != cfg_.arm_params.joint_names)
    {
        XRLOG_ERROR(span_sdk) << "config.cartesian_line_params.joint_names rejected: "
                                << "must match config.arm_params.joint_names";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.cartesian_params.base_link.empty() || cfg_.cartesian_params.ee_link.empty() ||
        cfg_.cartesian_qp_params.base_link != cfg_.cartesian_params.base_link ||
        cfg_.cartesian_qp_params.ee_link != cfg_.cartesian_params.ee_link ||
        cfg_.cartesian_params.base_link != cfg_.cartesian_line_params.base_link ||
        cfg_.cartesian_params.ee_link != cfg_.cartesian_line_params.ee_link)
    {
        XRLOG_ERROR(span_sdk) << "config Cartesian links rejected: "
                              << "all Cartesian calculators must use the same non-empty base_link and ee_link";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (!(cfg_.cartesian_line_params.period > 0.0) || !std::isfinite(cfg_.cartesian_line_params.period))
    {
        XRLOG_ERROR(span_sdk) << "config.cartesian_line_params.period rejected: value="
                                << cfg_.cartesian_line_params.period << ", expected finite value > 0";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.gravity_params.joint_names != cfg_.arm_params.joint_names)
    {
        XRLOG_ERROR(span_sdk) << "config.gravity_params.joint_names rejected: "
                               << "must match config.arm_params.joint_names";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (!cfg_.joint_collision_params.srdf_xml.empty())
    {
        // SRDF 非空时才启用避障计算器；关节集合和采样周期必须与 SDK 控制链一致。
        if (cfg_.joint_collision_params.joint_names != cfg_.arm_params.joint_names ||
            !std::isfinite(cfg_.joint_collision_params.period) || cfg_.joint_collision_params.period <= 0.0)
        {
            XRLOG_ERROR(span_sdk)
                << "config.joint_collision_params rejected: joint names must match arm and period must be finite > 0";
            return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
        }
    }
    // 仅在配置了夹爪型号时校验夹爪关节名；无夹爪模式允许 gripper_params.joint_name 为空。
    if (cfg_.arm.gripper != arm_controller_driver::GripperType::kNone && cfg_.gripper_params.joint_name.empty())
    {
        XRLOG_ERROR(span_sdk) << "config.gripper_params.joint_name rejected: empty";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    if (!cfg_.home_positions.empty() &&
        !CheckValues(cfg_.home_positions, kArmJointCount, "config.home_positions"))
    {
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    if (cfg_.use_default_kinematic_limits && (!CheckPositiveValues(cfg_.max_vel, kArmJointCount, "config.max_vel") ||
                                              !CheckPositiveValues(cfg_.max_acc, kArmJointCount, "config.max_acc") ||
                                              !CheckPositiveValues(cfg_.max_jerk, kArmJointCount, "config.max_jerk")))
    {
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    return SDKResult<void>::Ok();
}

// 启动中途失败时统一停止并关闭驱动。
void ArmController::Impl::CleanupDriver()
{
    if (!driver_) return;
    XRLOG_INFO(span_sdk) << "cleaning up driver after failed startup";
    if (IsDriverError(driver_->Stop())) XRLOG_WARNING(span_sdk) << "cleanup driver stop failed: ";
    if (IsDriverError(driver_->Close())) XRLOG_WARNING(span_sdk) << "cleanup driver close failed: ";
    driver_.reset();
    joint_count_ = 0;
}

// 初始化顺序：日志、配置、驱动、计算器、初始保持帧、worker。
SDKResult<void> ArmController::Impl::Start()
{
    if (running_.load())
    {
        XRLOG_WARNING(span_sdk) << "start rejected: already running";
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }
    if (worker_.joinable()) worker_.join();

    // 日志初始化
    if (!SdkLog::InitSdkLog(cfg_.log_dir))
    {
        XRLOG_ERROR(span_sdk) << "SDK log initialization failed";
        return SDKResult<void>::Err(SDKError::LOG_FAILED);
    }
    XRLOG_INFO(span_sdk) << "starting ArmController: interface=" << cfg_.arm.interface_name
                           << ", frequency_hz=" << cfg_.arm.frequency_hz;

    // 配置检查
    const SDKResult<void> config_result = CheckConfig();
    if (!config_result.is_success) return config_result;

    // 配置有效后再打开选定的设备。
    if (!driver_)
    {
        if (auto err = IsDriverError(detail::OpenArmIo(cfg_, driver_)))
        {
            XRLOG_ERROR(span_sdk) << "open failed, driver error" << ErrorInfo(FromDriver(*err));
            return SDKResult<void>::Err(SDKError::SDK_START_FAILED);
        }
    }
    if (!driver_)
    {
        XRLOG_ERROR(span_sdk) << "driver open returned an empty handle";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    const std::size_t driver_joint_count = driver_->JointNames().size();
    if (driver_joint_count != kArmJointCount && driver_joint_count != kArmWithGripperJointCount)
    {
        XRLOG_ERROR(span_sdk) << "driver joint count rejected: " << driver_joint_count
                                << ", expected=" << kArmJointCount << " or " << kArmWithGripperJointCount;
        CleanupDriver();
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    joint_count_ = driver_joint_count;
    XRLOG_INFO(span_sdk) << "driver opened with " << joint_count_ << " joints";

    // 计算器都从同一份已拼接 URDF XML 加载，并写入独立日志目录。
    const std::string log_root = cfg_.arm.log_path;
    Error error = impedance_.load(cfg_.arm.urdf_xml, cfg_.arm_params, log_root);
    if (error == Error::kOk)
    {
        JointTrajectoryCalculatorParams params;
        params.period = 1.0 / static_cast<double>(cfg_.arm.frequency_hz);
        error = trajectory_.load(cfg_.arm.urdf_xml, params, log_root);
    }
    if (error == Error::kOk) error = gravity_.load(cfg_.arm.urdf_xml, cfg_.gravity_params, log_root);
    // 仅在驱动包含夹爪关节时加载夹爪计算器，无夹爪模式下跳过加载。
    if (error == Error::kOk && joint_count_ == kArmWithGripperJointCount)
        error = gripper_.load(cfg_.arm.urdf_xml, cfg_.gripper_params, log_root);
    if (error == Error::kOk) error = cartesian_.load(cfg_.arm.urdf_xml, cfg_.cartesian_params, log_root);
    if (error == Error::kOk) error = cartesian_qp_.load(cfg_.arm.urdf_xml, cfg_.cartesian_qp_params, log_root);
    if (error == Error::kOk) error = cartesian_line_.load(cfg_.arm.urdf_xml, cfg_.cartesian_line_params, log_root);
    if (error == Error::kOk && !cfg_.joint_collision_params.srdf_xml.empty())
    {
        error = joint_collision_.load(cfg_.arm.urdf_xml, cfg_.joint_collision_params, log_root);
    }
    if (error != Error::kOk)
    {
        CleanupDriver();
        return FromDriver(error);
    }
    gravity_needs_reset_ = true;
    XRLOG_INFO(span_sdk) << "motion calculators loaded";
    // 驱动先失能再以 MIT 启动，确保重复 start 时状态一致。
    if (auto err = IsDriverError(driver_->Stop()))
    {
        XRLOG_ERROR(span_sdk) << "driver stop before start failed: ";
        CleanupDriver();
        return FromDriver(*err);
    }
    std::future<SDKResult<void>> ready;
    if (cfg_.simulation) ready = sim_ready_.emplace().get_future();
    else if (auto err = IsDriverError(driver_->Start()))
    {
        XRLOG_ERROR(span_sdk) << "driver start failed: ";
        CleanupDriver();
        return FromDriver(*err);
    }

    // 启动后进入 Idle，未收到目标任务时不主动下发机械臂命令。
    mode_.store(static_cast<int>(Mode::IDLE));

    // 清理上一次运行遗留的任务后启动周期线程。
    tasks_.Clear();
    running_.store(true);
    worker_ = std::thread(&Impl::Loop, this);
    if (ready.valid())
    {
        const auto result = ready.get();
        if (!result.is_success)
        {
            worker_.join();
            CleanupDriver();
            return result;
        }
    }
    XRLOG_INFO(span_sdk) << "ArmController started, mode=Idle";
    return SDKResult<void>::Ok();
}

// 驱动恢复会改写底层连接和使能状态，因此先暂停 SDK 控制线程，再恢复它。
SDKResult<void> ArmController::Impl::ResetDriver()
{
    if (!running_.load() || !driver_)
    {
        XRLOG_WARNING(span_sdk) << "reset_driver rejected: controller is not running";
        return SDKResult<void>::Err(SDKError::NOT_STARTED);
    }
    if (cfg_.simulation)
    {
        XRLOG_WARNING(span_sdk) << "reset_driver rejected: simulation has no motor driver";
        return FromDriver(driver_->Reset());
    }

    running_.store(false);
    if (worker_.joinable()) worker_.join();
    tasks_.Clear();

    XRLOG_INFO(span_sdk) << "resetting arm_control driver";
    const Error error = driver_->Reset();
    // 驱动恢复后反馈历史不再连续，下一次进入零力模式必须重新初始化虚拟墙边界。
    gravity_needs_reset_ = true;
    // 所有 QP 历史都不能跨驱动恢复继续使用，下一次进入该模式时必须重新同步。
    servo_cartesian_needs_reset_ = true;
    if (error == Error::kOk)
    {
        XRLOG_INFO(span_sdk) << "arm_control driver reset succeeded";
    }
    else
    {
        // 恢复失败时禁用自动目标下发，避免继续执行恢复前的旧目标。
        UpdateMode(Mode::IDLE);
        XRLOG_ERROR(span_sdk) << "arm_control driver reset failed: " << ErrorInfo(FromDriver(error));
    }

    running_.store(true);
    worker_ = std::thread(&Impl::Loop, this);
    return FromDriver(error);
}

// 先通知控制线程停止并回收线程，再关闭驱动。
SDKResult<void> ArmController::Impl::Stop()
{
    XRLOG_INFO(span_sdk) << "stopping ArmController";
    running_.store(false);
    if (worker_.joinable()) worker_.join();
    tasks_.Clear();
    if (!driver_) return SDKResult<void>::Ok();
    if (auto err = IsDriverError(driver_->Stop()))
    {
        XRLOG_ERROR(span_sdk) << "arm stop failed";
        return FromDriver(*err);
    }

    XRLOG_INFO(span_sdk) << "ArmController stopped";
    return SDKResult<void>::Ok();
}

// Close 在 Stop 后关闭总线，并保留配置供下一次 Start 使用。
SDKResult<void> ArmController::Impl::Close()
{
    XRLOG_INFO(span_sdk) << "closing ArmController";
    SDKResult<void> result = Stop();
    if (driver_)
    {
        if (IsDriverError(driver_->Close())) XRLOG_ERROR(span_sdk) << "driver close failed: ";
        driver_.reset();
    }
    joint_count_ = 0;
    servo_cartesian_target_.reset();
    mode_.store(static_cast<int>(Mode::IDLE));
    XRLOG_INFO(span_sdk) << "ArmController closed";
    return result;
}

// 每个控制周期按固定节拍执行本拍开始时的任务快照，再更新实时笛卡尔和零力模式。
void ArmController::Impl::Loop()
{
    // 线程名与调度参数随 worker 生命周期重新应用，覆盖 Start()、重启和 ResetDriver() 重建线程的路径。
    SetWorkerThreadName(kWorkerThreadName);
    ApplyWorkerThreadScheduling(cfg_.thread_priority, cfg_.cpu_affinity);

    // 常规机械臂任务与零力模式共用的 6 轴临时命令缓冲；仅避免热路径重复分配，不跨任务保留状态。
    ActuatorCmdVec arm_commands;
    arm_commands.reserve(kArmJointCount);
    for (const std::string& joint_name : cfg_.arm_params.joint_names)
        arm_commands.emplace_back().joint_name = joint_name;
    if (cfg_.simulation)
    {
        // 同步首帧保持命令后才启动物理步进，并将启动结果交给调用线程；该临时缓冲不进入主循环。
        ActuatorCmdVec initial_commands =
            MakeMotionCommands(arm_commands, cfg_.gripper_params.joint_name, joint_count_ == kArmWithGripperJointCount);
        JointStateVec initial;
        auto error = driver_->Read(initial);
        if (error == Error::kOk && initial.size() != joint_count_) error = Error::kInvalidConfig;
        if (error == Error::kOk) error = impedance_.update(initial, {}, initial_commands);
        if (error == Error::kOk && joint_count_ == kArmWithGripperJointCount)
            error = gripper_.update(initial, {}, initial_commands);
        if (error == Error::kOk) error = driver_->Write(initial_commands);
        if (error == Error::kOk) error = driver_->Start();
        if (error != Error::kOk) running_.store(false);
        sim_ready_->set_value(FromDriver(error));
        if (error != Error::kOk) return;
    }
    JointStateVec state(joint_count_);

    // 使用纳秒周期避免每次 duration_cast 把小数周期截断成不同长度。
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::nanoseconds(std::llround(1e9 / static_cast<double>(cfg_.arm.frequency_hz))));
    auto next_time = Clock::now();
    while (running_.load())
    {
        // 只处理本拍开始时已可读的任务；本拍期间新提交的任务留到下一拍，避免挤压周期预算。
        const std::size_t task_count = tasks_.ReadableCount();
        for (std::size_t i = 0; i < task_count && running_.load(); ++i)
        {
            // task 在循环体内析构，立即释放 lambda 捕获的 Promise 引用，确保成员指针可唯一完成它。
            ControlTask task;
            if (!tasks_.TryPop(task)) break;
            task(state, arm_commands);
        }

        const SDKResult<void> servo_result = StepServoCartesian(state);
        if (servo_cartesian_promise_)
        {
            servo_cartesian_promise_->Complete(servo_result);
            servo_cartesian_promise_.reset();
        }
        StepZeroForce(state, arm_commands);

        // 未超拍时睡到本拍边界；已超拍时跳过错过整拍，按原周期网格等待下一个未来边界。
        next_time += period;
        const auto now = Clock::now();
        if (next_time <= now)
        {
            const auto skipped_cycles = (now - next_time) / period + 1;
            next_time += period * skipped_cycles;
            XRLOG_WARNING(span_sdk) << "control cycle overrun: frequency_hz=" << cfg_.arm.frequency_hz
                                     << ", skipped_cycles=" << skipped_cycles;
        }
        std::this_thread::sleep_until(next_time);
    }

    // worker 因驱动或仿真故障退出时，销毁剩余任务以完成其挂起 Future。
    ControlTask pending;
    while (tasks_.TryPop(pending)) {}
    // 尚未执行的实时伺服目标没有对应驱动反馈，统一按任务取消结算。
    servo_cartesian_promise_.reset();
}

// 零力模式单拍重力补偿更新与下发；计算或写入失败时降级回 Idle，不停止控制线程。
void ArmController::Impl::StepZeroForce(JointStateVec& state, ActuatorCmdVec& arm_commands)
{
    if (!running_.load()) return;

    if (mode_.load() != static_cast<int>(Mode::GRAVITY_COMPENSATION)) return;
    if (gravity_needs_reset_)
    {
        if (IsDriverError(gravity_.reset()))
        {
            XRLOG_ERROR(span_sdk) << "gravity reset failed in zero force mode, switching to Idle";
            UpdateMode(Mode::IDLE);
            return;
        }
        gravity_needs_reset_ = false;
    }
    if (!ReadState(state))
    {
        // 仿真关窗会结束控制循环，窗口故障已由 ReadDriver 记录。
        if (!cfg_.simulation || running_.load())
        {
            XRLOG_ERROR(span_sdk) << "state read failed in zero force mode, switching to Idle";
        }
        UpdateMode(Mode::IDLE);
        return;
    }
    if (IsDriverError(gravity_.update(state, {}, arm_commands)))
    {
        XRLOG_ERROR(span_sdk) << "gravity update failed in zero force mode, switching to Idle";
        UpdateMode(Mode::IDLE);
        return;
    }
    if (!WriteDriver(arm_commands))
    {
        XRLOG_ERROR(span_sdk) << "write failed in zero force mode, switching to Idle";
        UpdateMode(Mode::IDLE);
    }
}

// SERVO_CARTESIAN 首次进入或写失败恢复前只 reset 一次，随后执行 read -> update -> write 并返回本拍执行结果。
SDKResult<void> ArmController::Impl::StepServoCartesian(JointStateVec& state)
{
    if (!running_.load()) return SDKResult<void>::Err(SDKError::TASK_CANCELLED);
    if (mode_.load() != static_cast<int>(Mode::SERVO_CARTESIAN))
        return SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED);

    if (servo_cartesian_needs_reset_)
    {
        if (IsDriverError(cartesian_qp_.reset()))
        {
            XRLOG_ERROR(span_sdk) << "Cartesian QP reset failed; retrying next cycle";
            return SDKResult<void>::Err(SDKError::SERVO_CARTESIAN_RESET_FAILED);
        }
        servo_cartesian_needs_reset_ = false;
    }

    if (!ReadState(state))
    {
        XRLOG_ERROR(span_sdk) << "Cartesian QP state read failed; retrying next cycle";
        return SDKResult<void>::Err(SDKError::READ_FAILED);
    }

    servo_cartesian_output_.commands.clear();
    if (IsDriverError(cartesian_qp_.update(state, servo_cartesian_target_, servo_cartesian_output_)))
    {
        XRLOG_WARNING(span_sdk) << "Cartesian QP update detail=" << servo_cartesian_output_.detail;
        return SDKResult<void>::Err(SDKError::SERVO_CARTESIAN_UPDATE_FAILED);
    }
    if (!WriteDriver(servo_cartesian_output_.commands))
    {
        XRLOG_ERROR(span_sdk) << "Cartesian QP write failed; resetting before retry";
        servo_cartesian_needs_reset_ = true;
        return SDKResult<void>::Err(SDKError::WRITE_FAILED);
    }
    return SDKResult<void>::Ok();
}

// 应用线程只入队，不在提交路径访问驱动或计算器。
SDKResult<void> ArmController::Impl::SubmitTask(ControlTask task)
{
    if (!running_.load())
    {
        XRLOG_WARNING(span_sdk) << "task rejected: not running";
        return SDKResult<void>::Err(SDKError::NOT_STARTED);
    }
    if (!tasks_.TryPush(std::move(task)))
    {
        XRLOG_ERROR(span_sdk) << "task rejected: control queue is full";
        return SDKResult<void>::Err(SDKError::QUEUE_FULL);
    }
    return SDKResult<void>::Ok();
}

std::future<SDKResult<void>> ArmController::Impl::SubmitResultTask(ResultTask task)
{
    auto completion = std::make_shared<PromiseState>();
    std::future<SDKResult<void>> future = completion->Future();
    const SDKResult<void> submitted =
        SubmitTask([completion, task = std::move(task)](JointStateVec& state, ActuatorCmdVec& commands) {
            completion->Complete(task(state, commands));
        });
    if (!submitted.is_success)
    {
        completion->Complete(SDKResult<void>::Err(*submitted.error));
    }
    return future;
}

// 模式判断只针对机械臂，夹爪目标不受机械臂模式限制。
bool ArmController::Impl::IsMode(Mode mode) const
{
    if (mode_ == static_cast<int>(mode)) return true;
    XRLOG_WARNING(span_sdk) << "mode mismatch: current arm mode=" << mode_ << ", expected=" << static_cast<int>(mode);
    return false;
}

// 模式变化经过统一入口，确保任何零力模式离开或进入路径都会重置虚拟墙状态。
void ArmController::Impl::UpdateMode(Mode mode)
{
    const Mode previous_mode = static_cast<Mode>(mode_.exchange(static_cast<int>(mode)));
    if (previous_mode == mode) return;
    // 模式切换后旧伺服目标不再适用；释放最后一个引用会为未完成 Future 填入 TASK_CANCELLED。
    servo_cartesian_promise_.reset();
    servo_cartesian_target_.reset();
    if (mode == Mode::SERVO_CARTESIAN) servo_cartesian_needs_reset_ = true;
    if (previous_mode == Mode::GRAVITY_COMPENSATION || mode == Mode::GRAVITY_COMPENSATION) gravity_needs_reset_ = true;
    XRLOG_INFO(span_sdk) << "mode changed: " << ModeName(previous_mode) << " -> " << ModeName(mode);
}

// SDK 内部所有驱动读取都必须经过该接口；仿真关窗或模型故障时结束控制循环。
bool ArmController::Impl::ReadDriver(JointStateVec& state)
{
    const Error err = driver_->Read(state);
    if (cfg_.simulation && (err == Error::kNotStarted || err == Error::kModelFailed))
    {
        running_.store(false);
        // 主动关窗结束仿真读取，窗口进程故障仍走下方的错误记录。
        if (err == Error::kNotStarted) return false;
    }
    return !IsDriverError(err, Error::kOk, Error::kLimitExceeded);
}

// SDK 内部所有驱动命令下发都必须经过该接口。
bool ArmController::Impl::WriteDriver(const ActuatorCmdVec& commands)
{
    return !IsDriverError(driver_->Write(commands), Error::kOk, Error::kLimitExceeded);
}

// 读取失败或关节数不符时仅记录错误并返回 false，不停止控制线程。
bool ArmController::Impl::ReadState(JointStateVec& state)
{
    if (!ReadDriver(state)) return false;
    if (state.size() != joint_count_)
    {
        XRLOG_ERROR(span_sdk) << "state size mismatch: actual=" << state.size() << ", expected=" << joint_count_;
        return false;
    }
    return true;
}

// 读出当前六轴位置，生成一次 MIT 保持命令并仅下发机械臂 6 个关节，避免影响夹爪或保留旧目标。
SDKResult<void> ArmController::Impl::HoldCurrentPosition(JointStateVec& state, ActuatorCmdVec& arm_commands)
{
    if (!ReadState(state)) return SDKResult<void>::Err(SDKError::READ_FAILED);
    JointPositions target;
    const SDKResult<void> extract = JointPositionsFromState(state, cfg_.arm_params.joint_names, target);
    if (!extract.is_success) return extract;
    if (IsDriverError(impedance_.update(state, target, arm_commands)))
        return SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED);
    if (!WriteDriver(arm_commands))
    {
        XRLOG_ERROR(span_sdk) << "failed to write current-position hold command after mode change";
        return SDKResult<void>::Err(SDKError::WRITE_FAILED);
    }
    return SDKResult<void>::Ok();
}

// 存在夹爪时将夹爪阻抗命令更新为回零目标 0.0；无夹爪时直接忽略。
bool ArmController::Impl::UpdateGripperHome(const JointStateVec& state, ActuatorCmdVec& commands)
{
    if (joint_count_ != kArmWithGripperJointCount) return true;
    const arm_controller_driver::GripperImpedanceCalculatorTarget gripper_target{cfg_.gripper_params.joint_name, 0.0};
    if (IsDriverError(gripper_.update(state, gripper_target, commands)))
    {
        XRLOG_ERROR(span_sdk) << "gripper home update failed";
        return false;
    }
    return true;
}

// 先完整验证轨迹结构，再按每点绝对时间执行，避免执行到一半才发现格式错误。
bool ArmController::Impl::RunJointTrajectory(JointStateVec& state,
                                             ActuatorCmdVec& commands,
                                             const JointTrajectory& trajectory,
                                             bool home_gripper)
{
    if (trajectory.joint_names != cfg_.arm_params.joint_names || trajectory.points.empty())
    {
        XRLOG_ERROR(span_sdk) << "trajectory rejected: joint names mismatch or empty points";
        return false;
    }

    double previous_time = -1.0;
    for (const TrajectoryPoint& point : trajectory.points)
    {
        if (!std::isfinite(point.time_from_start) || point.time_from_start < 0.0 ||
            point.time_from_start <= previous_time || point.positions.size() != kArmJointCount ||
            !AllFinite(point.positions))
        {
            XRLOG_ERROR(span_sdk) << "trajectory rejected: invalid timestamp or joint positions";
            return false;
        }
        previous_time = point.time_from_start;
    }

    JointImpedanceCalculatorTarget arm_target{cfg_.arm_params.joint_names, {}};
    const auto start_time = Clock::now();
    for (const TrajectoryPoint& point : trajectory.points)
    {
        if (!running_.load()) return false;
        const auto deadline = start_time + std::chrono::duration_cast<Clock::duration>(
                                               std::chrono::duration<double>(point.time_from_start));
        std::this_thread::sleep_until(deadline);
        if (!ReadState(state)) return false;
        arm_target.positions = point.positions;
        if (IsDriverError(impedance_.update(state, arm_target, commands)))
        {
            XRLOG_ERROR(span_sdk) << "update failed";
            return false;
        }
        if (home_gripper && !UpdateGripperHome(state, commands)) return false;
        if (!WriteDriver(commands)) return false;
    }

    XRLOG_INFO(span_sdk) << "joint trajectory completed: points=" << trajectory.points.size();
    return running_.load();
}

// 使用 Config 构造默认运动学限值。
trajectory::JointKinematicLimits ArmController::Impl::DefaultKinematicLimits() const
{
    return trajectory::JointKinematicLimits{cfg_.arm_params.joint_names, cfg_.max_vel, cfg_.max_acc, cfg_.max_jerk};
}

// 模式任务只设置机械臂模式，不改变夹爪目标，并将实际切换及保持命令结果写入 Future。
std::future<SDKResult<void>> ArmController::Impl::SetMode(Mode mode)
{
    return SubmitResultTask([this, mode](JointStateVec& state, ActuatorCmdVec& arm_commands) {
        if (mode_.load() == static_cast<int>(mode)) return SDKResult<void>::Ok();
        UpdateMode(mode);
        const SDKResult<void> hold_result = HoldCurrentPosition(state, arm_commands);
        if (!hold_result.is_success)
            XRLOG_WARNING(span_sdk) << "mode changed without a current-position hold command";
        return hold_result;
    });
}

// 机械臂目标在 worker 内检查模式，直接通过阻抗计算器下发 6 个机械臂关节，并将执行结果写入 Future。
std::future<SDKResult<void>> ArmController::Impl::SetJointPosition(const std::vector<double>& target)
{
    if (!CheckValues(target, kArmJointCount, "set_joint_position.target"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    return SubmitResultTask([this, target](JointStateVec& state, ActuatorCmdVec& arm_commands) {
        if (!IsMode(Mode::SERVO_JOINT)) return SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED);
        if (!ReadState(state)) return SDKResult<void>::Err(SDKError::READ_FAILED);
        const JointImpedanceCalculatorTarget arm_target{cfg_.arm_params.joint_names, target};
        if (const auto error = IsDriverError(impedance_.update(state, arm_target, arm_commands)))
        {
            XRLOG_ERROR(span_sdk) << "update failed";
            return FromDriver(*error);
        }
        if (!WriteDriver(arm_commands)) return SDKResult<void>::Err(SDKError::WRITE_FAILED);
        return SDKResult<void>::Ok();
    });
}

// 实时笛卡尔接口只更新控制线程持有的最新目标；实际 QP 下发统一由固定周期 Loop() 完成。
std::future<SDKResult<void>> ArmController::Impl::SetCartesianPose(const Pose& target)
{
    if (!CheckPose(target, "set_cartesian_pose.target"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));

    auto completion = std::make_shared<PromiseState>();
    std::future<SDKResult<void>> future = completion->Future();
    const SDKResult<void> submitted = SubmitTask([this, target, completion](JointStateVec&, ActuatorCmdVec&) {
        if (!IsMode(Mode::SERVO_CARTESIAN))
        {
            completion->Complete(SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED));
            return;
        }
        if (servo_cartesian_promise_)
        {
            // 同一周期内的后一个目标覆盖前一个尚未下发的目标；旧 Future 仍按成功结束并携带状态码。
            servo_cartesian_promise_->Complete(SDKResult<void>::Ok(SDKError::SERVO_TARGET_SUPERSEDED));
        }
        servo_cartesian_target_ = target;
        servo_cartesian_promise_ = completion;
    });
    if (!submitted.is_success) completion->Complete(SDKResult<void>::Err(*submitted.error));
    return future;
}

// PASS_THROUGH 命令不做运动计算，控制线程直接写入驱动，并将实际写入结果写入 Future。
std::future<SDKResult<void>> ArmController::Impl::SetDriverCmd(const ActuatorCommand& command)
{
    if (!CheckDriverCommand(command)) return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    return SubmitResultTask([this, command](JointStateVec&, ActuatorCmdVec&) {
        if (!IsMode(Mode::PASS_THROUGH)) return SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED);
        const ActuatorCmdVec direct{command};
        if (!WriteDriver(direct)) return SDKResult<void>::Err(SDKError::WRITE_FAILED);
        return SDKResult<void>::Ok();
    });
}

// 夹爪目标独立于机械臂模式，直接通过夹爪计算器下发，不在共享缓冲中持久记录，并将实际执行结果写入 Future。
std::future<SDKResult<void>> ArmController::Impl::SetGripperTarget(double target)
{
    if (!std::isfinite(target))
    {
        XRLOG_WARNING(span_sdk) << "set_gripper_target rejected: non-finite target";
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    }
    if (!running_.load())
    {
        XRLOG_WARNING(span_sdk) << "set_gripper_target rejected: not running";
        return ReadyFuture(SDKResult<void>::Err(SDKError::NOT_STARTED));
    }
    // 无夹爪模式下驱动只有 6 个机械臂关节，提交阶段直接拒绝，避免入队后控制线程报错。
    if (joint_count_ != kArmWithGripperJointCount)
    {
        XRLOG_WARNING(span_sdk) << "set_gripper_target rejected: no gripper configured";
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_CONFIG));
    }
    return SubmitResultTask([this, target](JointStateVec& state, ActuatorCmdVec&) {
        if (!ReadState(state)) return SDKResult<void>::Err(SDKError::READ_FAILED);
        ActuatorCmdVec gripper_commands(1);
        gripper_commands.front().joint_name = cfg_.gripper_params.joint_name;
        const arm_controller_driver::GripperImpedanceCalculatorTarget gripper_target{cfg_.gripper_params.joint_name, target};
        if (IsDriverError(gripper_.update(state, gripper_target, gripper_commands)))
        {
            XRLOG_ERROR(span_sdk) << "gripper update failed";
            return SDKResult<void>::Err(SDKError::GRIPPER_UPDATE_FAILED);
        }
        // 夹爪命令独立下发；驱动按关节名保留其他关节命令，不在 SDK 侧缓存夹爪目标。
        if (!WriteDriver(gripper_commands)) return SDKResult<void>::Err(SDKError::WRITE_FAILED);
        return SDKResult<void>::Ok();
    });
}

// 单目标移动复用多点位入口。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const std::vector<double>& target)
{
    return MoveJoint(Waypoints{target});
}

// 无显式策略时使用 Config 中的默认运动学限值。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const Waypoints& waypoints)
{
    if (!cfg_.use_default_kinematic_limits)
    {
        XRLOG_WARNING(span_sdk) << "move_joint rejected: default kinematic limits are disabled";
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_CONFIG));
    }
    return MoveJoint(waypoints, trajectory::KinematicLimitedStrategy(DefaultKinematicLimits()));
}

// 单目标时间约束移动复用多点位入口。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const std::vector<double>& target,
                                                            const trajectory::TimeLimitedStrategy& strategy)
{
    return MoveJoint(Waypoints{target}, strategy);
}

/**
 * @brief 校验避障策略并构造普通规划器与避障规划器共用的参数结构。
 */
SDKResult<void> ArmController::Impl::BuildCollisionPlan(const trajectory::CollisionAvoidanceStrategy& strategy,
                                                        std::size_t segment_count,
                                                        JointMotionPlan& plan,
                                                        const char* field) const
{
    if (!CheckNonNegative(strategy.DurationS(), field)) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    if (segment_count == 0)
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: segment count must be greater than 0";
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }
    if (cfg_.joint_collision_params.srdf_xml.empty())
    {
        XRLOG_ERROR(span_sdk) << field << " rejected: config does not provide collision avoidance SRDF";
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    plan.collision_avoidance = true;
    plan.segment_duration_s = strategy.DurationS() / static_cast<double>(segment_count);
    return SDKResult<void>::Ok();
}

// 已校验的关节移动任务按分段逐点调用轨迹规划与执行器。
std::future<SDKResult<void>> ArmController::Impl::SubmitJointMove(Waypoints waypoints, JointMotionPlan plan)
{
    return SubmitResultTask([this, waypoints = std::move(waypoints), plan = std::move(plan)](
                                JointStateVec& state, ActuatorCmdVec& arm_commands) {
        if (!IsMode(Mode::MOVE_JOINT)) return SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED);
        for (const std::vector<double>& target : waypoints)
        {
            const SDKResult<void> move_result = RunJointMotion(state, arm_commands, target, plan);
            if (!move_result.is_success) return move_result;
        }
        return SDKResult<void>::Ok();
    });
}

// 时间约束任务按 waypoint 均分总时长，通过 JointTrajectoryCalculator 生成五次多项式轨迹。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const Waypoints& waypoints,
                                                            const trajectory::TimeLimitedStrategy& strategy)
{
    const double duration_s = strategy.DurationS();
    if (!CheckWaypoints(waypoints, "move_joint.waypoints") || !CheckPositive(duration_s, "move_joint.duration_s"))
    {
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    }
    const double segment_s = duration_s / static_cast<double>(waypoints.size());
    return SubmitJointMove(waypoints, MakeTimeLimitedPlan(segment_s, cfg_.arm_params.joint_names));
}

// 单目标运动学约束移动复用多点位入口。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const std::vector<double>& target,
                                                            const trajectory::KinematicLimitedStrategy& strategy)
{
    return MoveJoint(Waypoints{target}, strategy);
}

// 运动学约束任务先归一化关节顺序，再交由控制线程逐点规划并执行。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const Waypoints& waypoints,
                                                            const trajectory::KinematicLimitedStrategy& strategy)
{
    if (!CheckWaypoints(waypoints, "move_joint.waypoints"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    JointMotionPlan plan;
    const SDKResult<void> normalize_result = NormalizeKinematicLimits(strategy.Limits(), cfg_.arm_params.joint_names,
                                                                      plan.limits, "move_joint.kinematic_limits");
    if (!normalize_result.is_success) return ReadyFuture(normalize_result);
    return SubmitJointMove(waypoints, std::move(plan));
}

// 单目标避障移动复用多点位入口，保持与普通策略一致的参数校验。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const std::vector<double>& target,
                                                            const trajectory::CollisionAvoidanceStrategy& strategy)
{
    return MoveJoint(Waypoints{target}, strategy);
}

// 避障移动按 waypoint 均分指定总时长，未指定时由避障计算器按默认限值自动规划。
std::future<SDKResult<void>> ArmController::Impl::MoveJoint(const Waypoints& waypoints,
                                                            const trajectory::CollisionAvoidanceStrategy& strategy)
{
    if (!CheckWaypoints(waypoints, "move_joint.waypoints"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    JointMotionPlan plan;
    const SDKResult<void> plan_result =
        BuildCollisionPlan(strategy, waypoints.size(), plan, "move_joint.collision_avoidance.duration_s");
    if (!plan_result.is_success) return ReadyFuture(plan_result);
    return SubmitJointMove(waypoints, std::move(plan));
}

// 无显式策略时使用 Config 中的默认运动学限值。
std::future<SDKResult<void>> ArmController::Impl::MoveCartesianPtp(const Pose& target)
{
    if (!CheckPose(target, "move_cartesian_ptp.target"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    if (!cfg_.use_default_kinematic_limits)
    {
        XRLOG_WARNING(span_sdk) << "move_cartesian_ptp rejected: default kinematic limits are disabled";
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_CONFIG));
    }

    JointMotionPlan plan;
    const SDKResult<void> normalize_result =
        NormalizeKinematicLimits(DefaultKinematicLimits(), cfg_.arm_params.joint_names, plan.limits,
                                 "move_cartesian_ptp.default_kinematic_limits");
    if (!normalize_result.is_success) return ReadyFuture(normalize_result);
    return SubmitCartesianMotion(target, std::move(plan));
}

// 时间约束策略在进入控制线程前完成目标位姿和时长校验。
std::future<SDKResult<void>> ArmController::Impl::MoveCartesianPtp(const Pose& target,
                                                                   const trajectory::TimeLimitedStrategy& strategy)
{
    if (!CheckPose(target, "move_cartesian_ptp.target") ||
        !CheckPositive(strategy.DurationS(), "move_cartesian_ptp.duration_s"))
    {
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    }

    return SubmitCartesianMotion(target, MakeTimeLimitedPlan(strategy.DurationS(), cfg_.arm_params.joint_names));
}

// 运动学约束策略在进入控制线程前完成目标位姿和限值归一化。
std::future<SDKResult<void>> ArmController::Impl::MoveCartesianPtp(const Pose& target,
                                                                   const trajectory::KinematicLimitedStrategy& strategy)
{
    if (!CheckPose(target, "move_cartesian_ptp.target"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));

    JointMotionPlan plan;
    const SDKResult<void> normalize_result = NormalizeKinematicLimits(
        strategy.Limits(), cfg_.arm_params.joint_names, plan.limits, "move_cartesian_ptp.kinematic_limits");
    if (!normalize_result.is_success) return ReadyFuture(normalize_result);
    return SubmitCartesianMotion(target, std::move(plan));
}

// 避障笛卡尔点位先求逆解，再使用避障计算器生成并执行关节轨迹。
std::future<SDKResult<void>> ArmController::Impl::MoveCartesianPtp(
    const Pose& target, const trajectory::CollisionAvoidanceStrategy& strategy)
{
    if (!CheckPose(target, "move_cartesian_ptp.target"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    JointMotionPlan plan;
    const SDKResult<void> plan_result =
        BuildCollisionPlan(strategy, 1, plan, "move_cartesian_ptp.collision_avoidance.duration_s");
    if (!plan_result.is_success) return ReadyFuture(plan_result);
    return SubmitCartesianMotion(target, std::move(plan));
}

// 已校验的笛卡尔点位任务只负责求逆解并按具体插值参数执行。
std::future<SDKResult<void>> ArmController::Impl::SubmitCartesianMotion(const Pose& target, JointMotionPlan plan)
{
    return SubmitResultTask([this, target, plan = std::move(plan)](JointStateVec& state, ActuatorCmdVec& commands) {
        if (!IsMode(Mode::MOVE_CARTESIAN)) return SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED);
        if (!ReadState(state)) return SDKResult<void>::Err(SDKError::READ_FAILED);
        JointPositions joint_target;
        if (const auto error = IsDriverError(cartesian_.update(state, target, joint_target)))
        {
            XRLOG_ERROR(span_sdk) << "cartesian update failed";
            return FromDriver(*error);
        }
        XRLOG_INFO(span_sdk) << "cartesian inverse kinematics solved";
        const SDKResult<void> move_result = RunJointMotion(state, commands, joint_target.positions, plan);
        if (!move_result.is_success) return move_result;
        XRLOG_INFO(span_sdk) << "cartesian point-to-point motion completed";
        return SDKResult<void>::Ok();
    });
}

// 单段目标复用多段实现，统一处理目标校验和队列语义。
std::future<SDKResult<void>> ArmController::Impl::MoveCartesianLine(const CartesianLineTarget& target)
{
    return MoveCartesianLine(std::vector<CartesianLineTarget>{target});
}

// 每段使用最新反馈独立规划，并直接执行计算器输出的关节轨迹。
std::future<SDKResult<void>> ArmController::Impl::MoveCartesianLine(const std::vector<CartesianLineTarget>& targets)
{
    if (!CheckCartesianLineTargets(targets)) return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));

    return SubmitResultTask([this, targets](JointStateVec& state, ActuatorCmdVec& commands) {
        if (!IsMode(Mode::MOVE_CARTESIAN)) return SDKResult<void>::Err(SDKError::MODE_SWITCH_FAILED);
        for (const CartesianLineTarget& target : targets)
        {
            if (!running_.load()) return SDKResult<void>::Err(SDKError::TASK_CANCELLED);
            if (!ReadState(state)) return SDKResult<void>::Err(SDKError::READ_FAILED);

            JointTrajectory trajectory;
            if (const auto error = IsDriverError(cartesian_line_.update(state, target, trajectory)))
            {
                XRLOG_ERROR(span_sdk) << "cartesian line update failed";
                return FromDriver(*error);
            }
            if (!RunJointTrajectory(state, commands, trajectory))
                return SDKResult<void>::Err(running_.load() ? SDKError::TRAJECTORY_FAILED : SDKError::TASK_CANCELLED);
        }
        XRLOG_INFO(span_sdk) << "cartesian line sequence completed: segments=" << targets.size();
        return SDKResult<void>::Ok();
    });
}

// 统一调用 JointTrajectoryCalculator 生成五次多项式轨迹并按时间戳执行；含夹爪回零时构造临时 7 关节缓冲同步下发。
SDKResult<void> ArmController::Impl::RunJointMotion(JointStateVec& state,
                                                    ActuatorCmdVec& arm_commands,
                                                    const std::vector<double>& target,
                                                    const JointMotionPlan& plan,
                                                    bool home_gripper)
{
    if (plan.collision_avoidance)
    {
        XRLOG_INFO(span_sdk) << "collision-avoidance joint motion started: duration_s=" << plan.segment_duration_s;
    }
    else if (plan.segment_duration_s > 0.0)
    {
        XRLOG_INFO(span_sdk) << "time-limited joint motion started: duration_s=" << plan.segment_duration_s;
    }
    else
    {
        XRLOG_INFO(span_sdk) << "kinematic-limited joint motion started";
    }

    if (!ReadState(state))
    {
        return SDKResult<void>::Err(running_.load() ? SDKError::TRAJECTORY_FAILED : SDKError::TASK_CANCELLED);
    }

    JointTrajectory trajectory;
    if (plan.collision_avoidance)
    {
        // 避障计算器按名字规划；max_* 留空以沿用 Config::joint_collision_params 的默认限值。
        JointCollisionTrajectoryCalculatorTarget collision_target;
        collision_target.joint_names = cfg_.arm_params.joint_names;
        collision_target.positions = target;
        collision_target.duration = plan.segment_duration_s;
        if (const auto error = IsDriverError(joint_collision_.update(state, collision_target, trajectory)))
        {
            XRLOG_ERROR(span_sdk) << "collision-avoidance trajectory update failed";
            if (!running_.load()) return SDKResult<void>::Err(SDKError::TASK_CANCELLED);
            return FromDriver(*error);
        }
    }
    else
    {
        JointTrajectoryCalculatorTarget trajectory_target;
        trajectory_target.joint_names = plan.limits.joint_names;
        trajectory_target.positions = target;
        trajectory_target.max_vel = plan.limits.max_vel;
        trajectory_target.max_acc = plan.limits.max_acc;
        trajectory_target.max_jerk = plan.limits.max_jerk;
        trajectory_target.duration = plan.segment_duration_s;
        if (const auto error = IsDriverError(trajectory_.update(state, trajectory_target, trajectory)))
        {
            XRLOG_ERROR(span_sdk) << "update failed";
            if (!running_.load()) return SDKResult<void>::Err(SDKError::TASK_CANCELLED);
            return FromDriver(*error);
        }
    }

    const bool include_gripper = home_gripper && joint_count_ == kArmWithGripperJointCount;
    ActuatorCmdVec home_commands;
    if (include_gripper)
    {
        // 回零仅在本次任务作用域内临时拼接夹爪槽位，结束后销毁，不进入共享机械臂缓冲。
        home_commands = MakeMotionCommands(arm_commands, cfg_.gripper_params.joint_name, true);
    }
    ActuatorCmdVec& motion_commands = include_gripper ? home_commands : arm_commands;
    if (!RunJointTrajectory(state, motion_commands, trajectory, include_gripper))
    {
        return SDKResult<void>::Err(running_.load() ? SDKError::TRAJECTORY_FAILED : SDKError::TASK_CANCELLED);
    }
    return SDKResult<void>::Ok();
}

// 回零目标为空时使用全零姿态，否则必须保持 6 个有限关节值。
SDKResult<void> ArmController::Impl::PrepareHomeTarget(std::vector<double>& out) const
{
    out = cfg_.home_positions;
    if (out.empty()) out.assign(kArmJointCount, 0.0);
    if (!CheckValues(out, kArmJointCount, "home.target")) return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    return SDKResult<void>::Ok();
}

// 回零在执行期间临时切换到 JointImpedance，存在夹爪时同步将夹爪回零到 0.0，结束后恢复原模式。
std::future<SDKResult<void>> ArmController::Impl::SubmitHome(std::vector<double> target, JointMotionPlan plan)
{
    return SubmitResultTask(
        [this, target = std::move(target), plan = std::move(plan)](JointStateVec& state, ActuatorCmdVec& commands) {
            const Mode previous_mode = static_cast<Mode>(mode_.load());
            UpdateMode(Mode::MOVE_JOINT);
            const SDKResult<void> move_result = RunJointMotion(state, commands, target, plan, true);
            UpdateMode(previous_mode);
            if (!move_result.is_success) return move_result;
            return SDKResult<void>::Ok();
        });
}

// 无显式策略时使用 Config 中的默认运动学限值回零。
std::future<SDKResult<void>> ArmController::Impl::Homing()
{
    std::vector<double> target;
    const SDKResult<void> target_result = PrepareHomeTarget(target);
    if (!target_result.is_success) return ReadyFuture(target_result);
    if (!cfg_.use_default_kinematic_limits)
    {
        XRLOG_WARNING(span_sdk) << "homing rejected: default kinematic limits are disabled";
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_CONFIG));
    }

    JointMotionPlan plan;
    const SDKResult<void> normalize_result = NormalizeKinematicLimits(
        DefaultKinematicLimits(), cfg_.arm_params.joint_names, plan.limits, "homing.default_kinematic_limits");
    if (!normalize_result.is_success) return ReadyFuture(normalize_result);
    return SubmitHome(std::move(target), std::move(plan));
}

// 时间约束策略在提交前校验回零目标和移动时长。
std::future<SDKResult<void>> ArmController::Impl::Homing(const trajectory::TimeLimitedStrategy& strategy)
{
    std::vector<double> target;
    const SDKResult<void> target_result = PrepareHomeTarget(target);
    if (!target_result.is_success) return ReadyFuture(target_result);
    if (!CheckPositive(strategy.DurationS(), "homing.time_limited.duration_s"))
        return ReadyFuture(SDKResult<void>::Err(SDKError::INVALID_ARGUMENT));
    return SubmitHome(std::move(target), MakeTimeLimitedPlan(strategy.DurationS(), cfg_.arm_params.joint_names));
}

// 运动学约束策略在提交前校验回零目标并归一化显式限值。
std::future<SDKResult<void>> ArmController::Impl::Homing(const trajectory::KinematicLimitedStrategy& strategy)
{
    std::vector<double> target;
    const SDKResult<void> target_result = PrepareHomeTarget(target);
    if (!target_result.is_success) return ReadyFuture(target_result);

    JointMotionPlan plan;
    const SDKResult<void> normalize_result = NormalizeKinematicLimits(
        strategy.Limits(), cfg_.arm_params.joint_names, plan.limits, "homing.kinematic_limits");
    if (!normalize_result.is_success) return ReadyFuture(normalize_result);
    return SubmitHome(std::move(target), std::move(plan));
}

// 避障回零先校验目标，再按配置默认限值或指定总时长生成关节轨迹。
std::future<SDKResult<void>> ArmController::Impl::Homing(const trajectory::CollisionAvoidanceStrategy& strategy)
{
    std::vector<double> target;
    const SDKResult<void> target_result = PrepareHomeTarget(target);
    if (!target_result.is_success) return ReadyFuture(target_result);
    JointMotionPlan plan;
    const SDKResult<void> plan_result = BuildCollisionPlan(strategy, 1, plan, "homing.collision_avoidance.duration_s");
    if (!plan_result.is_success) return ReadyFuture(plan_result);
    return SubmitHome(std::move(target), std::move(plan));
}

// GetJointStates 在调用线程直接读取驱动。
SDKResult<void> ArmController::Impl::GetJointStates(JointStateVec& out)
{
    if (!driver_ || !running_.load())
    {
        XRLOG_WARNING(span_sdk) << "state rejected: not running";
        return SDKResult<void>::Err(SDKError::NOT_STARTED);
    }
    return ReadDriver(out) ? SDKResult<void>::Ok() : SDKResult<void>::Err(SDKError::READ_FAILED);
}

// 位姿查询使用独立的计算器实例，避免应用线程与 worker 共享计算器内部状态。
SDKResult<void> ArmController::Impl::GetEndPose(Pose& out)
{
    JointStateVec state_values;
    const SDKResult<void> read_result = GetJointStates(state_values);
    if (!read_result.is_success) return read_result;

    JointPositions joint_positions;
    const SDKResult<void> extract_result =
        JointPositionsFromState(state_values, cfg_.arm_params.joint_names, joint_positions);
    if (!extract_result.is_success) return extract_result;

    Pose pose;
    if (const auto fk_error = IsDriverError(cartesian_.forward_kinematics(joint_positions, pose)))
    {
        XRLOG_ERROR(span_sdk) << "cartesian fk failed";
        return FromDriver(*fk_error);
    }
    out = pose;
    return read_result;
}

}  // namespace xr
