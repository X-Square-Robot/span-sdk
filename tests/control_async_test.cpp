// 纯软件异步控制测试：使用桩 ArmIo 驱动验证线程调度前置校验，以及 SetMode、SwitchToZeroForceMode、
// SetJointPosition、SetCartesianPose、SetDriverCmd 与 SetGripperTarget 的控制线程执行及各种返回值。
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <pthread.h>

#include <span_sdk/arm_controller.h>

#include "arm_io.h"

namespace {

using namespace std::chrono_literals;
using Error = arm_controller_driver::Error;

// 统一断言输出，失败时打印具体原因。
bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "check failed: %s\n", message);
    return false;
}

bool IsErr(const xr::SDKResult<void>& result, xr::SDKError expected)
{
    return !result.is_success && result.error == expected;
}

bool IsReadyErr(std::future<xr::SDKResult<void>>& future, xr::SDKError expected)
{
    return future.wait_for(0s) == std::future_status::ready && IsErr(future.get(), expected);
}

// 可注入读写故障并记录写入历史的桩设备。
struct MockDriverState
{
    std::atomic<Error> read_error{Error::kOk};
    std::atomic<Error> write_error{Error::kOk};
    std::atomic<bool> inject_nan_position{false};
    std::atomic<int> write_delay_us{0};
    std::atomic<int> one_shot_write_delay_us{0};
    std::atomic<bool> one_shot_write_done{false};
    std::atomic<int> write_calls{0};
    std::atomic<int> opened_count{0};
    std::mutex mutex;
    std::vector<arm_controller_driver::ActuatorCommand> last_commands;
    std::vector<std::vector<arm_controller_driver::ActuatorCommand>> write_history;
    std::vector<std::chrono::steady_clock::time_point> write_times;
    std::vector<bool> opened_enable_protection;
    std::string last_write_thread_name;
};

MockDriverState& SharedMockState()
{
    static MockDriverState state;
    return state;
}

class MockArmIo final : public xr::detail::ArmIo
{
   public:
    explicit MockArmIo(std::vector<std::string> joint_names) : joint_names_(std::move(joint_names)) {}

    Error Start() override { return Error::kOk; }
    Error Reset() override { return Error::kOk; }
    Error Stop() override { return Error::kOk; }
    Error Close() override { return Error::kOk; }

    Error Read(State& out) override
    {
        const Error err = SharedMockState().read_error.load();
        if (err != Error::kOk) return err;
        out.clear();
        out.reserve(joint_names_.size());
        const bool inject_nan = SharedMockState().inject_nan_position.load();
        for (const std::string& name : joint_names_)
        {
            arm_controller_driver::JointState joint;
            joint.joint_name = name;
            joint.position = inject_nan ? std::numeric_limits<double>::quiet_NaN() : 0.0;
            joint.velocity = 0.0;
            joint.torque = 0.0;
            joint.status = arm_controller_driver::MotorStatus::kEnabled;
            out.push_back(std::move(joint));
        }
        return Error::kOk;
    }

    Error Write(const Commands& commands) override
    {
        const Error err = SharedMockState().write_error.load();
        if (err != Error::kOk) return err;
        SharedMockState().write_calls.fetch_add(1);
        const int one_shot_delay_us = SharedMockState().one_shot_write_delay_us.exchange(0);
        const int delay_us = one_shot_delay_us > 0 ? one_shot_delay_us : SharedMockState().write_delay_us.load();
        if (delay_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
        {
            std::lock_guard<std::mutex> lock(SharedMockState().mutex);
            // 单次长超拍完成时重置时间戳起点，确保后续样本精确对应超拍结束后的恢复周期。
            if (one_shot_delay_us > 0) SharedMockState().write_times.clear();
            SharedMockState().last_commands = commands;
            SharedMockState().write_history.push_back(commands);
            SharedMockState().write_times.push_back(std::chrono::steady_clock::now());
            char thread_name[32]{};
            if (pthread_getname_np(pthread_self(), thread_name, sizeof(thread_name)) == 0)
            {
                SharedMockState().last_write_thread_name = thread_name;
            }
        }
        if (one_shot_delay_us > 0) SharedMockState().one_shot_write_done.store(true);
        return Error::kOk;
    }

    const std::vector<std::string>& JointNames() const override { return joint_names_; }

   private:
    std::vector<std::string> joint_names_;
};

}  // namespace

namespace xr::detail {

// 本测试可执行文件独占链接此桩实现，不连接真实 CAN 设备。
ArmIo::Error OpenArmIo(const Config& cfg, std::unique_ptr<ArmIo>& out)
{
    std::vector<std::string> names = cfg.arm_params.joint_names;
    if (cfg.arm.gripper != arm_controller_driver::GripperType::kNone) names.push_back(cfg.gripper_params.joint_name);
    {
        std::lock_guard<std::mutex> lock(SharedMockState().mutex);
        SharedMockState().opened_enable_protection = cfg.arm.enable_protection;
        SharedMockState().opened_count.fetch_add(1);
    }
    out = std::make_unique<MockArmIo>(std::move(names));
    return ArmIo::Error::kOk;
}

}  // namespace xr::detail

int main()
{
    const std::filesystem::path log_dir = "/tmp/span_sdk_control_async_test";
    std::error_code cleanup_error;
    std::filesystem::remove_all(log_dir, cleanup_error);
    std::filesystem::create_directories(log_dir);

    const std::string res_dir(SPAN_SDK_TEST_RESOURCE_DIR);
    xr::Config config;
    config.arm.frequency_hz = 200;
    config.arm.log_path = (log_dir / "arm_control").string();
    config.log_dir = (log_dir / "sdk").string();
    config.arm_params.joint_names = {"arm_joint1", "arm_joint2", "arm_joint3",
                                     "arm_joint4", "arm_joint5", "arm_joint6"};
    config.arm_params.kp = {400, 400, 400, 66, 33, 30};
    config.arm_params.kd = {20, 20, 20, 0.8, 0.8, 1.0};
    config.cartesian_params.joint_names = config.arm_params.joint_names;
    config.cartesian_qp_params.joint_names = config.arm_params.joint_names;
    config.cartesian_qp_params.period = 1.0 / config.arm.frequency_hz;
    config.cartesian_line_params.joint_names = config.arm_params.joint_names;
    config.gravity_params.joint_names = config.arm_params.joint_names;
    config.gripper_params.joint_name = "gripper";
    config.gripper_params.kp = 6.0;
    config.gripper_params.kd = 0.1;
    if (!Check(config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2,
                                  res_dir + "/arm/SpanV2/SpanV2.urdf",
                                  arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                  res_dir + "/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf")
                   .is_success,
               "CombineUrdf must succeed"))
        return 1;

    // 非法调度配置必须在 OpenArmIo 前被拒绝；每次调用前后比较打开计数，证明未触碰底层驱动。
    const auto expect_invalid_scheduling_without_open = [&](int arm_priority, const std::vector<int>& arm_affinity,
                                                            int sdk_priority, const std::vector<int>& sdk_affinity,
                                                            const char* message) {
        xr::Config invalid_config = config;
        invalid_config.arm.thread_priority = arm_priority;
        invalid_config.arm.cpu_affinity = arm_affinity;
        invalid_config.thread_priority = sdk_priority;
        invalid_config.cpu_affinity = sdk_affinity;
        const int opened_before = SharedMockState().opened_count.load();
        xr::ArmController invalid_arm(invalid_config);
        const xr::SDKResult<void> result = invalid_arm.Start();
        const int opened_after = SharedMockState().opened_count.load();
        return Check(IsErr(result, xr::SDKError::INVALID_CONFIG) && opened_after == opened_before, message);
    };
    if (!expect_invalid_scheduling_without_open(-1, {}, 80, {},
                                                "Start must reject negative driver priority before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(100, {}, 80, {},
                                                "Start must reject driver priority above 99 before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(90, {}, -1, {},
                                                "Start must reject negative SDK priority before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(90, {}, 100, {},
                                                "Start must reject SDK priority above 99 before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(90, {-1}, 80, {},
                                                "Start must reject negative driver CPU before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(90, {}, 80, {0, -1},
                                                "Start must reject negative SDK CPU before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(80, {}, 80, {},
                                                "Start must reject equal nonzero priorities before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(70, {}, 80, {},
                                                "Start must reject driver priority below SDK priority before opening"))
        return 1;
    if (!expect_invalid_scheduling_without_open(
            0, {}, 10, {}, "Start must reject real-time SDK with zero driver priority before opening"))
        return 1;

    // 合法组合应在 mock ArmIo 下完成启动、进入运行态、停止并关闭控制线程。
    const auto expect_valid_start_stop = [&](xr::Config candidate, const char* message) {
        xr::ArmController scheduled_arm(std::move(candidate));
        const bool started = scheduled_arm.Start().is_success && scheduled_arm.IsRunning();
        const bool stopped = started && scheduled_arm.Stop().is_success && !scheduled_arm.IsRunning();
        const bool closed = stopped && scheduled_arm.Close().is_success;
        return Check(started && stopped && closed, message);
    };
    xr::Config standard_priority = config;
    if (!Check(standard_priority.SetThreadScheduling(90, {}, 80, {}).is_success,
               "arm=90, sdk=80 must pass scheduling validation"))
        return 1;
    if (!expect_valid_start_stop(standard_priority, "Start must support arm=90, sdk=80")) return 1;

    xr::Config no_realtime = config;
    if (!Check(no_realtime.SetThreadScheduling(0, {}, 0, {}).is_success,
               "arm=0, sdk=0 must pass scheduling validation"))
        return 1;
    if (!expect_valid_start_stop(no_realtime, "Start must support arm=0, sdk=0")) return 1;

    xr::Config driver_only_realtime = config;
    if (!Check(driver_only_realtime.SetThreadScheduling(80, {}, 0, {}).is_success,
               "arm=80, sdk=0 must pass scheduling validation"))
        return 1;
    if (!expect_valid_start_stop(driver_only_realtime, "Start must support arm=80, sdk=0")) return 1;

    xr::Config pinned_worker = config;
    if (!Check(pinned_worker.SetThreadScheduling(90, {}, 80, {0}).is_success,
               "SDK CPU affinity {0} must pass scheduling validation"))
        return 1;
    if (!expect_valid_start_stop(pinned_worker, "Start must accept SDK CPU affinity {0}")) return 1;

#ifndef __APPLE__
    // Linux 运行时忽略超出 CPU_SETSIZE 的核号并降级为不绑核，不能因此阻止控制线程启动。
    xr::Config oversized_worker_cpu = config;
    if (!Check(oversized_worker_cpu.SetThreadScheduling(90, {}, 80, {100000}).is_success,
               "oversized SDK CPU must still pass static scheduling validation"))
        return 1;
    if (!expect_valid_start_stop(oversized_worker_cpu,
                                 "Linux Start must degrade oversized CPU affinity without failing"))
        return 1;
#endif

    // SRDF 非空时，避障参数必须在打开驱动前通过关节集合和采样周期校验。
    xr::Config invalid_collision_config = config;
    invalid_collision_config.joint_collision_params.srdf_xml = "<robot name=\"collision_test\"/>";
    invalid_collision_config.joint_collision_params.period = 0.0;
    xr::ArmController invalid_collision_arm(invalid_collision_config);
    if (!Check(IsErr(invalid_collision_arm.Start(), xr::SDKError::INVALID_CONFIG),
               "Start must reject invalid collision period before opening the driver"))
        return 1;
    invalid_collision_config.joint_collision_params.period = 0.005;
    invalid_collision_config.joint_collision_params.joint_names.resize(3);
    xr::ArmController mismatched_collision_arm(invalid_collision_config);
    if (!Check(IsErr(mismatched_collision_arm.Start(), xr::SDKError::INVALID_CONFIG),
               "Start must reject collision joint names that differ from arm_params"))
        return 1;

    xr::ArmController arm(config);
    if (!Check(arm.Start().is_success, "Start with mock ArmIo must succeed")) return 1;

    const std::vector<double> joint_target = {0.1, 0.2, -0.3, 0.0, 0.1, -0.1};
    arm_controller_driver::Pose target_pose;
    if (!Check(arm.GetEndPose(target_pose).is_success, "GetEndPose must succeed")) return 1;
    arm_controller_driver::ActuatorCommand driver_cmd;
    driver_cmd.joint_name = "arm_joint1";
    driver_cmd.mode = arm_controller_driver::ControlMode::kMit;
    driver_cmd.position = 0.15;
    driver_cmd.kp = 100.0;
    driver_cmd.kd = 1.0;

    // 1. IDLE 模式下三种异步设置接口均应返回 MODE_SWITCH_FAILED。
    if (!Check(IsErr(arm.SetJointPosition(joint_target).get(), xr::SDKError::MODE_SWITCH_FAILED),
               "SetJointPosition in IDLE must return MODE_SWITCH_FAILED"))
        return 1;
    if (!Check(IsErr(arm.SetCartesianPose(target_pose).get(), xr::SDKError::MODE_SWITCH_FAILED),
               "SetCartesianPose in IDLE must return MODE_SWITCH_FAILED"))
        return 1;
    if (!Check(IsErr(arm.SetDriverCmd(driver_cmd).get(), xr::SDKError::MODE_SWITCH_FAILED),
               "SetDriverCmd in IDLE must return MODE_SWITCH_FAILED"))
        return 1;

    // 2. 测试 SetMode 与 SwitchToZeroForceMode 的异步成功、同模式幂等、保持命令读/写失败。
    if (!Check(arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success && arm.GetMode() == xr::Mode::MOVE_JOINT,
               "switch to MOVE_JOINT"))
        return 1;
    {
        std::lock_guard<std::mutex> lock(SharedMockState().mutex);
        if (!Check(SharedMockState().last_write_thread_name == "sdk_controller",
                   "SDK worker thread must be named sdk_controller"))
            return 1;
    }
    if (!Check(IsErr(arm.SetJointPosition(joint_target).get(), xr::SDKError::MODE_SWITCH_FAILED),
               "SetJointPosition in MOVE_JOINT must return MODE_SWITCH_FAILED"))
        return 1;
    if (!Check(arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success, "same mode SetMode must succeed")) return 1;
    SharedMockState().read_error.store(Error::kSafetyCommunicationLost);
    if (!Check(IsErr(arm.SwitchToZeroForceMode().get(), xr::SDKError::READ_FAILED),
               "SwitchToZeroForceMode must return READ_FAILED when hold read fails"))
        return 1;
    SharedMockState().read_error.store(Error::kOk);
    if (!Check(arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success && arm.GetMode() == xr::Mode::MOVE_JOINT,
               "restore MOVE_JOINT after read error test"))
        return 1;
    SharedMockState().write_error.store(Error::kJointUnavailable);
    if (!Check(IsErr(arm.SetMode(xr::Mode::IDLE).get(), xr::SDKError::WRITE_FAILED),
               "SetMode must return WRITE_FAILED when hold write fails"))
        return 1;
    SharedMockState().write_error.store(Error::kOk);
    if (!Check(arm.SwitchToZeroForceMode().get().is_success &&
                   arm.GetMode() == xr::Mode::GRAVITY_COMPENSATION,
               "SwitchToZeroForceMode must switch to GRAVITY_COMPENSATION"))
        return 1;

    // 3. SERVO_JOINT 下测试 SetJointPosition 成功、读失败、写失败。
    if (!Check(arm.SetMode(xr::Mode::SERVO_JOINT).get().is_success && arm.GetMode() == xr::Mode::SERVO_JOINT,
               "switch to SERVO_JOINT for SetJointPosition"))
        return 1;
    if (!Check(arm.SetJointPosition(joint_target).get().is_success,
               "SetJointPosition in SERVO_JOINT must succeed"))
        return 1;
    {
        std::lock_guard<std::mutex> lock(SharedMockState().mutex);
        if (!Check(SharedMockState().last_commands.size() == 6 &&
                       std::abs(SharedMockState().last_commands[0].position - 0.1) < 1e-9,
                   "SetJointPosition must write 6 arm commands"))
            return 1;
    }

    SharedMockState().read_error.store(Error::kSafetyCommunicationLost);
    if (!Check(IsErr(arm.SetJointPosition(joint_target).get(), xr::SDKError::READ_FAILED),
               "SetJointPosition must return READ_FAILED on driver read failure"))
        return 1;
    SharedMockState().read_error.store(Error::kOk);

    SharedMockState().write_error.store(Error::kJointUnavailable);
    if (!Check(IsErr(arm.SetJointPosition(joint_target).get(), xr::SDKError::WRITE_FAILED),
               "SetJointPosition must return WRITE_FAILED on driver write failure"))
        return 1;
    SharedMockState().write_error.store(Error::kOk);

    // 4. SERVO_CARTESIAN 下测试周期伺服结果，以及后续目标覆盖尚未执行目标的状态语义。
    if (!Check(arm.SetMode(xr::Mode::SERVO_CARTESIAN).get().is_success &&
                   arm.GetMode() == xr::Mode::SERVO_CARTESIAN,
               "switch to SERVO_CARTESIAN"))
        return 1;
    if (!Check(arm.SetCartesianPose(target_pose).get().is_success,
               "SetCartesianPose in SERVO_CARTESIAN must succeed"))
        return 1;

    SharedMockState().read_error.store(Error::kSafetyCommunicationLost);
    if (!Check(IsErr(arm.SetCartesianPose(target_pose).get(), xr::SDKError::READ_FAILED),
               "SetCartesianPose must return READ_FAILED when StepServoCartesian read fails"))
        return 1;
    SharedMockState().read_error.store(Error::kOk);

    SharedMockState().write_error.store(Error::kJointUnavailable);
    if (!Check(IsErr(arm.SetCartesianPose(target_pose).get(), xr::SDKError::WRITE_FAILED),
               "SetCartesianPose must return WRITE_FAILED when StepServoCartesian write fails"))
        return 1;
    SharedMockState().write_error.store(Error::kOk);

    SharedMockState().inject_nan_position.store(true);
    if (!Check(IsErr(arm.SetCartesianPose(target_pose).get(), xr::SDKError::SERVO_CARTESIAN_UPDATE_FAILED),
               "SetCartesianPose must return SERVO_CARTESIAN_UPDATE_FAILED when QP update fails"))
        return 1;
    SharedMockState().inject_nan_position.store(false);

    // 超拍调度验证：
    // 1) 每拍写入 5.6ms（超过 5ms 周期）时，应跳过已错过边界并等待未来边界，而不是约 5.6ms 立即续跑；
    //    用“等待采满样本 + 超时上限”替代固定 140ms 窗口，避免虚拟化 CI 定时器聚合导致样本数不足或上界误报。
    // 2) 单次长超拍（35ms，跨越多个周期）结束后，后续写入不得连续补跑积压周期。
    {
        SharedMockState().write_delay_us.store(5600);
        {
            std::lock_guard<std::mutex> lock(SharedMockState().mutex);
            SharedMockState().write_times.clear();
        }
        std::vector<std::chrono::steady_clock::time_point> write_times;
        const auto overrun_deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < overrun_deadline)
        {
            {
                std::lock_guard<std::mutex> lock(SharedMockState().mutex);
                if (SharedMockState().write_times.size() >= 10)
                {
                    write_times = SharedMockState().write_times;
                    break;
                }
            }
            std::this_thread::sleep_for(5ms);
        }
        SharedMockState().write_delay_us.store(0);
        if (!Check(write_times.size() >= 10, "fixed-rate servo must keep producing writes after overruns")) return 1;
        std::vector<double> intervals_ms;
        for (std::size_t i = 1; i < write_times.size(); ++i)
        {
            intervals_ms.push_back(
                std::chrono::duration<double, std::milli>(write_times[i] - write_times[i - 1]).count());
        }
        std::sort(intervals_ms.begin(), intervals_ms.end());
        const double median_ms = intervals_ms[intervals_ms.size() / 2];
        // 5ms 周期下超拍一次至少落到 10ms 网格；上界保留宽松余量以容忍非实时虚拟机的定时器聚合过睡。
        if (!Check(median_ms > 9.0 && median_ms < 50.0,
                   "overrun cycle must skip the missed boundary and wait for a future boundary"))
            return 1;

        // 单次 35ms 超拍后立即恢复正常写入，验证跳过错过周期且不会连续补跑积压拍。
        SharedMockState().one_shot_write_done.store(false);
        SharedMockState().one_shot_write_delay_us.store(35000);
        std::vector<std::chrono::steady_clock::time_point> recovery_times;
        const auto recovery_deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < recovery_deadline)
        {
            if (SharedMockState().one_shot_write_done.load())
            {
                std::lock_guard<std::mutex> lock(SharedMockState().mutex);
                if (SharedMockState().write_times.size() >= 8)
                {
                    recovery_times = SharedMockState().write_times;
                    break;
                }
            }
            std::this_thread::sleep_for(5ms);
        }
        if (!Check(recovery_times.size() >= 8, "servo must resume normal writes after a multi-cycle overrun"))
            return 1;
        // recovery_times[0] 为 35ms 超拍结束时刻，后续 7 次写入至少跨越 6 个完整 5ms 周期（> 30ms）；
        // 若未跳过错过周期而连续补跑，7 次写入会在数毫秒内集中完成。
        const double recovery_span_ms =
            std::chrono::duration<double, std::milli>(recovery_times[7] - recovery_times[0]).count();
        if (!Check(recovery_span_ms > 28.0,
                   "multi-cycle overrun must skip missed cycles instead of bursting catch-up writes"))
            return 1;
    }

    // 借用 Homing 占用 worker 150ms，使两个 SetCartesianPose 都进入同一拍开始时的任务快照。
    arm_controller_driver::Pose pose1 = target_pose;
    pose1.x += 0.02;
    arm_controller_driver::Pose pose2 = target_pose;
    pose2.y += 0.02;
    auto hold_worker = arm.Homing(xr::trajectory::TimeLimitedStrategy(0.15));
    auto first_pose = arm.SetCartesianPose(pose1);
    auto second_pose = arm.SetCartesianPose(pose2);
    if (!Check(hold_worker.get().is_success, "Homing before rapid SetCartesianPose must succeed")) return 1;
    {
        const xr::SDKResult<void> first_result = first_pose.get();
        if (!Check(first_result.is_success && first_result.error == xr::SDKError::SERVO_TARGET_SUPERSEDED,
                   "superseded SetCartesianPose must succeed with SERVO_TARGET_SUPERSEDED"))
            return 1;
        const xr::SDKResult<void> second_result = second_pose.get();
        if (!Check(second_result.is_success && !second_result.error.has_value(),
                   "latest rapid SetCartesianPose must report the QP execution result"))
            return 1;
    }

    // 尚未执行的伺服目标遇到模式变化时必须按取消结束，不能把旧目标继续下发。
    {
        auto hold_for_cancel = arm.Homing(xr::trajectory::TimeLimitedStrategy(0.15));
        auto cancelled_pose = arm.SetCartesianPose(pose1);
        auto idle_mode = arm.SetMode(xr::Mode::IDLE);
        if (!Check(hold_for_cancel.get().is_success, "Homing before cancellation test must succeed")) return 1;
        if (!Check(IsErr(cancelled_pose.get(), xr::SDKError::TASK_CANCELLED),
                   "pending SetCartesianPose must be cancelled by a mode change"))
            return 1;
        if (!Check(idle_mode.get().is_success && arm.GetMode() == xr::Mode::IDLE,
                   "mode change after pending SetCartesianPose must succeed"))
            return 1;
    }

    // 在零力模式任务执行期间提交另一个任务；本拍快照只能执行前者，并完成一次重力补偿写入。
    {
        std::size_t baseline_history = 0;
        {
            std::lock_guard<std::mutex> lock(SharedMockState().mutex);
            baseline_history = SharedMockState().write_history.size();
        }
        const int baseline_calls = SharedMockState().write_calls.load();
        SharedMockState().write_delay_us.store(30000);
        auto gravity_mode = arm.SetMode(xr::Mode::GRAVITY_COMPENSATION);
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        while (SharedMockState().write_calls.load() == baseline_calls &&
               std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(1ms);
        }
        if (!Check(SharedMockState().write_calls.load() > baseline_calls,
                   "zero-force mode task must reach its hold write"))
            return 1;
        // 此时 worker 已持有本拍任务快照；新提交的 Idle 必须留到下一拍。
        auto idle_mode = arm.SetMode(xr::Mode::IDLE);
        if (!Check(gravity_mode.get().is_success && idle_mode.get().is_success,
                   "zero-force snapshot tasks must complete"))
            return 1;
        SharedMockState().write_delay_us.store(0);
        std::lock_guard<std::mutex> lock(SharedMockState().mutex);
        if (!Check(SharedMockState().write_history.size() - baseline_history == 3,
                   "current cycle must run one gravity write before the next-cycle Idle task"))
            return 1;
    }

    // 5. PASS_THROUGH 下测试 SetDriverCmd 成功和写失败。
    if (!Check(arm.SetMode(xr::Mode::PASS_THROUGH).get().is_success && arm.GetMode() == xr::Mode::PASS_THROUGH,
               "switch to PASS_THROUGH"))
        return 1;
    if (!Check(arm.SetDriverCmd(driver_cmd).get().is_success,
               "SetDriverCmd in PASS_THROUGH must succeed"))
        return 1;
    {
        std::lock_guard<std::mutex> lock(SharedMockState().mutex);
        if (!Check(SharedMockState().last_commands.size() == 1 &&
                       SharedMockState().last_commands[0].joint_name == "arm_joint1" &&
                       std::abs(SharedMockState().last_commands[0].position - 0.15) < 1e-9,
                   "SetDriverCmd must write exact actuator command"))
            return 1;
    }

    SharedMockState().write_error.store(Error::kInvalidArgument);
    if (!Check(IsErr(arm.SetDriverCmd(driver_cmd).get(), xr::SDKError::WRITE_FAILED),
               "SetDriverCmd must return WRITE_FAILED on driver write error"))
        return 1;
    SharedMockState().write_error.store(Error::kOk);

    // 5. 测试 SetGripperTarget 独立于机械臂模式执行（成功、读失败、写失败）以及无夹爪配置返回 INVALID_CONFIG。
    if (!Check(arm.SetGripperTarget(0.25).get().is_success,
               "SetGripperTarget must succeed regardless of arm mode"))
        return 1;
    {
        std::lock_guard<std::mutex> lock(SharedMockState().mutex);
        if (!Check(SharedMockState().last_commands.size() == 1 &&
                       SharedMockState().last_commands[0].joint_name == "gripper" &&
                       std::abs(SharedMockState().last_commands[0].position - 0.25) < 1e-9,
                   "SetGripperTarget must write 1 gripper command"))
            return 1;
    }

    SharedMockState().read_error.store(Error::kSafetyCommunicationLost);
    if (!Check(IsErr(arm.SetGripperTarget(0.25).get(), xr::SDKError::READ_FAILED),
               "SetGripperTarget must return READ_FAILED on driver read failure"))
        return 1;
    SharedMockState().read_error.store(Error::kOk);

    SharedMockState().write_error.store(Error::kJointUnavailable);
    if (!Check(IsErr(arm.SetGripperTarget(0.25).get(), xr::SDKError::WRITE_FAILED),
               "SetGripperTarget must return WRITE_FAILED on driver write failure"))
        return 1;
    SharedMockState().write_error.store(Error::kOk);

    SharedMockState().inject_nan_position.store(true);
    if (!Check(IsErr(arm.SetGripperTarget(0.25).get(), xr::SDKError::GRIPPER_UPDATE_FAILED),
               "SetGripperTarget must return GRIPPER_UPDATE_FAILED when gripper update fails"))
        return 1;
    SharedMockState().inject_nan_position.store(false);

    // 7. 测试 QUEUE_FULL 与 Stop() 取消未执行任务。
    if (!Check(arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success && arm.GetMode() == xr::Mode::MOVE_JOINT,
               "switch to MOVE_JOINT for queue/cancel test"))
        return 1;
    auto blocking_move = arm.MoveJoint(joint_target, xr::trajectory::TimeLimitedStrategy(5.0));
    // 等待 worker 取出 blocking_move 并进入轨迹执行循环，保证后续 127 个任务全部留在队列中。
    std::this_thread::sleep_for(30ms);
    std::vector<std::future<xr::SDKResult<void>>> filler;
    for (int i = 0; i < 123; ++i)
    {
        filler.push_back(arm.SetJointPosition(joint_target));
    }
    auto cancelled_pose = arm.SetCartesianPose(target_pose);
    auto cancelled_gripper = arm.SetGripperTarget(0.2);
    auto cancelled_mode = arm.SetMode(xr::Mode::IDLE);
    auto cancelled_zero_force = arm.SwitchToZeroForceMode();
    // 队列容量 128（SPSC 环形缓冲最多容纳 127 项），此时再提交必须立即返回 QUEUE_FULL。
    auto full_joint = arm.SetJointPosition(joint_target);
    auto full_pose = arm.SetCartesianPose(target_pose);
    auto full_cmd = arm.SetDriverCmd(driver_cmd);
    auto full_gripper = arm.SetGripperTarget(0.2);
    auto full_mode = arm.SetMode(xr::Mode::IDLE);
    auto full_zero_force = arm.SwitchToZeroForceMode();
    if (!Check(IsReadyErr(full_joint, xr::SDKError::QUEUE_FULL),
               "SetJointPosition when queue is full must return ready QUEUE_FULL"))
        return 1;
    if (!Check(IsReadyErr(full_pose, xr::SDKError::QUEUE_FULL),
               "SetCartesianPose when queue is full must return ready QUEUE_FULL"))
        return 1;
    if (!Check(IsReadyErr(full_cmd, xr::SDKError::QUEUE_FULL),
               "SetDriverCmd when queue is full must return ready QUEUE_FULL"))
        return 1;
    if (!Check(IsReadyErr(full_gripper, xr::SDKError::QUEUE_FULL),
               "SetGripperTarget when queue is full must return ready QUEUE_FULL"))
        return 1;
    if (!Check(IsReadyErr(full_mode, xr::SDKError::QUEUE_FULL),
               "SetMode when queue is full must return ready QUEUE_FULL"))
        return 1;
    if (!Check(IsReadyErr(full_zero_force, xr::SDKError::QUEUE_FULL),
               "SwitchToZeroForceMode when queue is full must return ready QUEUE_FULL"))
        return 1;

    if (!Check(arm.Stop().is_success, "Stop during queued tasks must succeed")) return 1;
    if (!Check(IsErr(blocking_move.get(), xr::SDKError::TASK_CANCELLED),
               "blocking move must return TASK_CANCELLED on Stop"))
        return 1;
    if (!Check(IsErr(cancelled_pose.get(), xr::SDKError::TASK_CANCELLED),
               "queued SetCartesianPose must return TASK_CANCELLED on Stop"))
        return 1;
    if (!Check(IsErr(cancelled_gripper.get(), xr::SDKError::TASK_CANCELLED),
               "queued SetGripperTarget must return TASK_CANCELLED on Stop"))
        return 1;
    if (!Check(IsErr(cancelled_mode.get(), xr::SDKError::TASK_CANCELLED),
               "queued SetMode must return TASK_CANCELLED on Stop"))
        return 1;
    if (!Check(IsErr(cancelled_zero_force.get(), xr::SDKError::TASK_CANCELLED),
               "queued SwitchToZeroForceMode must return TASK_CANCELLED on Stop"))
        return 1;
    for (auto& fut : filler)
    {
        if (!Check(IsErr(fut.get(), xr::SDKError::TASK_CANCELLED),
                   "queued SetJointPosition must return TASK_CANCELLED on Stop"))
            return 1;
    }

    if (!Check(arm.Close().is_success, "Close must succeed")) return 1;

    // 7. 无夹爪配置启动后调用 SetGripperTarget 必须立即返回已完成的 INVALID_CONFIG Future。
    xr::Config no_gripper_config = config;
    no_gripper_config.arm.gripper = arm_controller_driver::GripperType::kNone;
    no_gripper_config.gripper_params.joint_name.clear();
    if (!Check(no_gripper_config
                   .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, res_dir + "/arm/SpanV2/SpanV2.urdf",
                                arm_controller_driver::GripperType::kNone, "")
                   .is_success,
               "CombineUrdf without gripper must succeed"))
        return 1;
    xr::ArmController no_gripper_arm(no_gripper_config);
    if (!Check(no_gripper_arm.Start().is_success, "Start without gripper must succeed")) return 1;
    auto no_gripper_fut = no_gripper_arm.SetGripperTarget(0.1);
    if (!Check(IsReadyErr(no_gripper_fut, xr::SDKError::INVALID_CONFIG),
               "SetGripperTarget without gripper must return ready INVALID_CONFIG"))
        return 1;
    if (!Check(no_gripper_arm.Close().is_success, "Close without gripper must succeed")) return 1;

    // 8. 通过 YAML 加载完整避障参数和 SRDF，验证避障策略可规划并复用统一轨迹执行链。
    xr::Config collision_config;
    collision_config.log_dir = (log_dir / "collision_sdk").string();
    collision_config.arm.log_path = (log_dir / "collision_arm_control").string();
    if (!Check(collision_config
                   .LoadArmControlFromYaml(res_dir + "/arm/SpanV2/params.yaml",
                                           res_dir + "/gripper/ArtiXonGGripperV1/params.yaml", 200)
                   .is_success,
               "collision controller YAML load must succeed"))
        return 1;
    if (!Check(collision_config
                   .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, res_dir + "/arm/SpanV2/SpanV2.urdf",
                                arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                res_dir + "/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf")
                   .is_success,
               "collision controller URDF combination must succeed"))
        return 1;
    // 自定义保护数组用于验证 Start() 不会覆盖 YAML 或调用方已经提供的配置。
    collision_config.arm.enable_protection = {false, true, false, true, false, true, true};
    collision_config.home_positions = {0.01, 0.0, 0.0, 0.0, 0.0, 0.0};
    xr::ArmController collision_arm(collision_config);
    {
        const std::vector<double> joint_target{0.01, 0.0, 0.0, 0.0, 0.0, 0.0};
        const std::vector<std::vector<double>> waypoints{joint_target};
        const xr::trajectory::CollisionAvoidanceStrategy strategy;
        auto single = collision_arm.MoveJoint(joint_target, strategy);
        auto multiple = collision_arm.MoveJoint(waypoints, strategy);
        auto cartesian = collision_arm.MoveCartesianPtp(arm_controller_driver::Pose{}, strategy);
        auto homing = collision_arm.Homing(strategy);
        if (!Check(IsReadyErr(single, xr::SDKError::NOT_STARTED) &&
                       IsReadyErr(multiple, xr::SDKError::NOT_STARTED) &&
                       IsReadyErr(cartesian, xr::SDKError::NOT_STARTED) &&
                       IsReadyErr(homing, xr::SDKError::NOT_STARTED),
                   "valid collision config before Start must return NOT_STARTED"))
            return 1;
    }
    if (!Check(collision_arm.Start().is_success, "Start with collision parameters must succeed")) return 1;
    {
        std::lock_guard<std::mutex> lock(SharedMockState().mutex);
        if (!Check(SharedMockState().opened_enable_protection == collision_config.arm.enable_protection,
                   "Start must preserve configured enable_protection"))
            return 1;
    }
    if (!Check(collision_arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success,
               "collision controller must enter MOVE_JOINT"))
        return 1;
    if (!Check(collision_arm
                   .MoveJoint(std::vector<double>{0.01, 0.0, 0.0, 0.0, 0.0, 0.0},
                              xr::trajectory::CollisionAvoidanceStrategy(0.2))
                   .get()
                   .is_success,
               "single-target collision-avoidance MoveJoint must succeed"))
        return 1;
    if (!Check(collision_arm
                   .MoveJoint(std::vector<std::vector<double>>{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
                                                               {0.01, 0.0, 0.0, 0.0, 0.0, 0.0}},
                              xr::trajectory::CollisionAvoidanceStrategy(0.2))
                   .get()
                   .is_success,
               "multi-waypoint collision-avoidance MoveJoint must succeed"))
        return 1;
    if (!Check(collision_arm.Homing(xr::trajectory::CollisionAvoidanceStrategy(0.2)).get().is_success,
               "collision-avoidance Homing must succeed"))
        return 1;

    arm_controller_driver::Pose collision_pose;
    if (!Check(collision_arm.GetEndPose(collision_pose).is_success,
               "collision controller must read current end pose"))
        return 1;
    if (!Check(collision_arm.SetMode(xr::Mode::MOVE_CARTESIAN).get().is_success,
               "collision controller must enter MOVE_CARTESIAN"))
        return 1;
    if (!Check(collision_arm
                   .MoveCartesianPtp(collision_pose, xr::trajectory::CollisionAvoidanceStrategy(0.2))
                   .get()
                   .is_success,
               "collision-avoidance MoveCartesianPtp must succeed"))
        return 1;
    if (!Check(collision_arm.Close().is_success, "Close collision controller must succeed")) return 1;
    {
        auto closed = collision_arm.MoveJoint(
            std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
            xr::trajectory::CollisionAvoidanceStrategy{});
        if (!Check(IsReadyErr(closed, xr::SDKError::NOT_STARTED),
                   "valid collision config after Close must remain NOT_STARTED"))
            return 1;
    }

    std::printf("control_async_test passed\n");
    return 0;
}
