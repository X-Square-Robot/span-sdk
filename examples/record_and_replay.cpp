// 录制与回放示例（支持单臂或双臂）：
// 1. 启动并回零；2. 切零力模式并按固定频率录制关节与末端位姿；3. 输入 ok 停止录制；
// 4. set_joint_position 回放；5. 回零；6. set_cartesian_pose 回放。
// 用法：record_and_replay [--can can1] [--can2 can2] [--freq 100]
//                         [--gripper-type None|ArtiXonGGripperV1]
#include <algorithm>
#include <atomic>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <future>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <span_sdk/arm_controller.h>
#include "common.h"

namespace {

using Clock = std::chrono::steady_clock;
constexpr std::size_t kArmJointCount = 6;
constexpr int kDefaultFreqHz = 100;

// 单帧录制数据：6 轴位置、可选夹爪位置与末端位姿。
struct Frame {
    std::vector<double> joints;
    std::optional<double> gripper;
    arm_controller_driver::Pose pose;
};

// 单条机械臂上下文；单臂为 1 项，双臂为 2 项。
struct Arm {
    std::string name;
    std::unique_ptr<xr::ArmController> ctrl;
    std::vector<Frame> frames;
};

/** @brief 推进节拍并休眠到下一周期。 @param next 下一拍时刻。 @param period 周期。 */
void SleepTick(Clock::time_point& next, Clock::duration period) {
    next += period;
    if (const auto now = Clock::now(); next <= now) next = now + period;
    std::this_thread::sleep_until(next);
}

/** @brief 忽略空白与大小写判断输入是否为 "ok"。 @param s 输入文本。 @return 匹配返回 true。 */
bool IsOk(const std::string& s) {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return false;
    const auto e = s.find_last_not_of(" \t\r\n");
    return e - b == 1 && std::tolower(static_cast<unsigned char>(s[b])) == 'o' &&
           std::tolower(static_cast<unsigned char>(s[b + 1])) == 'k';
}

/** @brief 对单臂提交任务，队列满时最多重试 1 秒。 @param a 机械臂。 @param tag 操作名。 @param fn 提交调用。 @return 成功返回 true。 */
template <typename Fn>
bool Submit(Arm& a, const char* tag, Fn&& fn) {
    for (const auto deadline = Clock::now() + std::chrono::seconds(1);;) {
        if (!a.ctrl->IsRunning()) {
            std::fprintf(stderr, "[%s] %s failed: stopped\n", a.name.c_str(), tag);
            return false;
        }
        const xr::SDKResult<void> r = fn();
        if (r.is_success) return true;
        if (r.error != xr::SDKError::QUEUE_FULL || Clock::now() >= deadline) {
            std::fprintf(stderr, "[%s] %s failed: %s\n", a.name.c_str(), tag, xr::ErrorInfo(r));
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

/** @brief 对全部机械臂提交同一类任务。 @param arms 机械臂列表。 @param tag 操作名。 @param fn 任务回调。 @return 全部成功返回 true。 */
template <typename Fn>
bool ForAll(std::vector<Arm>& arms, const char* tag, Fn&& fn) {
    for (Arm& a : arms)
        if (!Submit(a, tag, [&] { return fn(a); })) return false;
    return true;
}

/** @brief 等待全部机械臂到达指定模式（兼作 FIFO 任务完成屏障）。 @param arms 机械臂列表。 @param mode 目标模式。 @return 全部到达返回 true。 */
bool WaitMode(const std::vector<Arm>& arms, xr::Mode mode) {
    for (const auto deadline = Clock::now() + std::chrono::seconds(30); Clock::now() < deadline;) {
        bool ready = true;
        for (const Arm& a : arms) {
            if (!a.ctrl->IsRunning()) {
                std::fprintf(stderr, "[%s] stopped waiting mode %d\n", a.name.c_str(), static_cast<int>(mode));
                return false;
            }
            if (a.ctrl->GetMode() != mode) ready = false;
        }
        if (ready) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::fprintf(stderr, "timed out waiting mode %d\n", static_cast<int>(mode));
    return false;
}

/** @brief 切换全部机械臂模式并等待生效。 @param arms 机械臂列表。 @param mode 目标模式。 @return 成功返回 true。 */
bool SetMode(std::vector<Arm>& arms, xr::Mode mode) {
    return ForAll(arms, "set_mode", [&](Arm& a) { return a.ctrl->SetMode(mode).get(); }) && WaitMode(arms, mode);
}

/** @brief 全部机械臂回零，并通过模式屏障等待完成。 @param arms 机械臂列表。 @param after 回零后目标模式。 @return 成功返回 true。 */
bool HomeAll(std::vector<Arm>& arms, xr::Mode after) {
    // 先切至与 after 不同的模式，确保观测到 after 时队列中的 home() 已执行完毕。
    return SetMode(arms, after == xr::Mode::IDLE ? xr::Mode::MOVE_JOINT : xr::Mode::IDLE) &&
           ForAll(arms, "home", [](Arm& a) { return a.ctrl->Homing().get(); }) && SetMode(arms, after);
}

/** @brief 采集单臂全部关节位置（含可选夹爪）与末端位姿。 @param a 机械臂。 @param cfg 配置。 @param out 输出帧。 @return 成功返回 true。 */
bool Sample(const Arm& a, const xr::Config& cfg, Frame& out) {
    std::vector<arm_controller_driver::JointState> st;
    if (const xr::SDKResult<void> r = a.ctrl->GetJointStates(st); !r.is_success) {
        std::fprintf(stderr, "[%s] state failed: %s\n", a.name.c_str(), xr::ErrorInfo(r));
        return false;
    }
    auto find = [&](const std::string& name) {
        return std::find_if(st.begin(), st.end(), [&](const auto& j) { return j.joint_name == name; });
    };
    Frame f;
    f.joints.reserve(kArmJointCount);
    for (const std::string& name : cfg.arm_params.joint_names) {
        const auto it = find(name);
        if (it == st.end()) return false;
        f.joints.push_back(it->position);
    }
    if (st.size() > kArmJointCount && !cfg.gripper_params.joint_name.empty())
        if (const auto it = find(cfg.gripper_params.joint_name); it != st.end()) f.gripper = it->position;
    if (const xr::SDKResult<void> r = a.ctrl->GetEndPose(f.pose); !r.is_success) {
        std::fprintf(stderr, "[%s] get_end_pose failed: %s\n", a.name.c_str(), xr::ErrorInfo(r));
        return false;
    }
    out = std::move(f);
    return true;
}

/** @brief 先平滑过渡到第 0 帧，再按固定频率用 set_joint_position 或 set_cartesian_pose 逐帧回放。
 * @param arms 机械臂列表。 @param period 回放周期。 @param cartesian true 为笛卡尔回放，false 为关节回放。 @return 成功返回 true。
 * @note 笛卡尔回放使用 SERVO_CARTESIAN 的最新目标跟随；起步点到点移动仍使用 MOVE_CARTESIAN。
 */
bool Replay(std::vector<Arm>& arms, Clock::duration period, bool cartesian) {
    const xr::Mode move_mode = cartesian ? xr::Mode::MOVE_CARTESIAN : xr::Mode::MOVE_JOINT;
    const xr::Mode replay_mode = cartesian ? xr::Mode::SERVO_CARTESIAN : xr::Mode::SERVO_JOINT;
    const char* tag = cartesian ? "set_cartesian_pose" : "set_joint_position";
    auto send_gripper = [](Arm& a, const Frame& f) {
        return !f.gripper || Submit(a, "set_gripper_target", [&] { return a.ctrl->SetGripperTarget(*f.gripper).get(); });
    };

    // 平滑移动到录制第 0 帧并经由 Idle 屏障确认到位，避免直接跳变触发跟随误差保护。
    std::printf("[%s] 移动到起点...\n", tag);
    if (!SetMode(arms, move_mode) ||
        !ForAll(arms, cartesian ? "move_cartesian_ptp" : "move_joint",
                [&](Arm& a) {
                    const Frame& f = a.frames.front();
                    return cartesian ? a.ctrl->MoveCartesianPtp(f.pose).get() : a.ctrl->MoveJoint(f.joints).get();
                }))
        return false;
    for (Arm& a : arms)
        if (!send_gripper(a, a.frames.front())) return false;
    if (!SetMode(arms, xr::Mode::IDLE) || !SetMode(arms, replay_mode)) return false;

    const std::size_t n = arms.front().frames.size();
    std::printf("[%s] 回放 %zu 帧...\n", tag, n);
    auto next = Clock::now();
    for (std::size_t i = 0; i < n; ++i) {
        // 先为全部机械臂提交本帧目标（含可选夹爪），再统一等待执行结果，保证双臂同拍执行且每帧结果均被检查。
        std::vector<std::tuple<Arm*, const char*, std::future<xr::SDKResult<void>>>> futures;
        futures.reserve(arms.size() * 2);
        for (Arm& a : arms) {
            const Frame& f = a.frames[i];
            futures.emplace_back(&a, tag,
                                 cartesian ? a.ctrl->SetCartesianPose(f.pose) : a.ctrl->SetJointPosition(f.joints));
            if (f.gripper) futures.emplace_back(&a, "set_gripper_target", a.ctrl->SetGripperTarget(*f.gripper));
        }
        for (auto& [arm, op, future] : futures) {
            if (const xr::SDKResult<void> r = future.get(); !r.is_success) {
                std::fprintf(stderr, "[%s] %s failed: %s\n", arm->name.c_str(), op, xr::ErrorInfo(r));
                return false;
            }
        }
        SleepTick(next, period);
    }
    return SetMode(arms, xr::Mode::IDLE);
}

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    // 解析参数：省略 --can2 为单臂，提供 --can2 为双臂。
    example::ArgumentMap args;
    if (!example::ParseArguments(argc, argv, args)) return 1;
    if (args.count("help")) {
        std::printf("usage: %s [--can can1] [--can2 can2] [--freq 100] "
                    "[--gripper-type None|ArtiXonGGripperV1]\n",
                    argv[0]);
        return 0;
    }
    auto opt = [&](const char* key, const std::string& def) {
        const auto it = args.find(key);
        return it == args.end() ? def : it->second;
    };

    const std::map<std::string, arm_controller_driver::GripperType> grippers{
        {"None", arm_controller_driver::GripperType::kNone},
        {"ArtiXonGGripperV1", arm_controller_driver::GripperType::kArtiXonGGripperV1},
    };
    const auto gripper_it = grippers.find(opt("gripper-type", "ArtiXonGGripperV1"));
    if (gripper_it == grippers.end()) {
        std::fprintf(stderr, "unsupported --gripper-type\n");
        return 1;
    }

    int freq_hz = kDefaultFreqHz;
    if (const auto it = args.find("freq"); it != args.end()) {
        const auto [p, ec] = std::from_chars(it->second.data(), it->second.data() + it->second.size(), freq_hz);
        if (ec != std::errc{} || p != it->second.data() + it->second.size() || freq_hz <= 0) {
            std::fprintf(stderr, "--freq must be a positive integer\n");
            return 1;
        }
    }

    // 先加载 SDK 默认配置，再构造基础配置；单/双臂共享模型与控制参数，仅区分 CAN 接口。
    xr::Config base;
    CHECK(base.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    const std::string gripper_urdf_path =
        gripper_it->second == arm_controller_driver::GripperType::kNone ? "" : example::DefaultGripperUrdfPath();
    CHECK(base.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                           gripper_it->second, gripper_urdf_path));
    CHECK(base.LoadArmControlFromYaml(example::DefaultArmConfigPath(),
                                      example::DefaultGripperConfigPath(gripper_it->second), 200));
    base.log_dir = "log";
    base.arm.log_path = "log";
    // 限制起步点到点和回零阶段使用的单次 IK 预算。
    base.cartesian_params.max_solve_time = std::min(0.01, 0.8 / static_cast<double>(freq_hz));
    if (freq_hz > base.arm.frequency_hz) {
        std::fprintf(stderr, "--freq (%d) exceeds control frequency (%d)\n", freq_hz, base.arm.frequency_hz);
        return 1;
    }

    std::vector<std::string> cans{opt("can", "can1")};
    if (const auto it = args.find("can2"); it != args.end()) {
        if (it->second == cans.front()) {
            std::fprintf(stderr, "--can2 must differ from --can\n");
            return 1;
        }
        cans.push_back(it->second);
    }

    // ArmController 析构会自动 stop/close，确保任意提前返回都能安全释放设备。
    std::vector<Arm> arms;
    for (std::size_t i = 0; i < cans.size(); ++i) {
        xr::Config cfg = base;
        cfg.arm.interface_name = cans[i];
        arms.push_back({"arm" + std::to_string(i + 1), std::make_unique<xr::ArmController>(cfg), {}});
    }

    // 1. 启动并回零。
    std::printf("[1/6] 启动(%s)并回零...\n", arms.size() == 1 ? "单臂" : "双臂");
    for (Arm& a : arms) CHECK(a.ctrl->Start());
    if (!HomeAll(arms, xr::Mode::IDLE)) return 1;

    // 2. 切换零力模式，打印日志并启动独立线程按固定频率录制关节位置和末端位姿。
    std::printf("[2/6] 切换为零力模式...\n");
    if (!ForAll(arms, "switch_to_zero_force_mode", [](Arm& a) { return a.ctrl->SwitchToZeroForceMode().get(); }) ||
        !WaitMode(arms, xr::Mode::GRAVITY_COMPENSATION))
        return 1;
    std::printf("[2/6] 已进入零力模式，开始录制(%d Hz)。\n[3/6] 拖动完成后输入 ok（忽略大小写）停止录制：\n", freq_hz);

    const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / freq_hz));
    std::atomic<bool> recording{true};
    std::atomic<bool> record_ok{true};
    std::thread recorder([&] {
        auto next = Clock::now();
        while (recording.load(std::memory_order_acquire)) {
            // 双臂同拍成对采样，保证录制帧数严格一致。
            std::vector<Frame> batch(arms.size());
            for (std::size_t i = 0; i < arms.size(); ++i) {
                if (!Sample(arms[i], base, batch[i])) {
                    record_ok.store(false, std::memory_order_release);
                    return;
                }
            }
            for (std::size_t i = 0; i < arms.size(); ++i) arms[i].frames.push_back(std::move(batch[i]));
            SleepTick(next, period);
        }
    });

    // 3. 等待用户输入 ok（忽略大小写）后停止并回收录制线程；EOF 未确认时取消回放直接退出。
    bool confirmed = false;
    for (std::string line; std::getline(std::cin, line);) {
        if (IsOk(line)) {
            confirmed = true;
            break;
        }
        std::printf("请输入 ok（忽略大小写）停止录制：\n");
    }
    recording.store(false, std::memory_order_release);
    recorder.join();
    if (!record_ok.load(std::memory_order_acquire)) return 1;
    if (!confirmed) {
        std::fprintf(stderr, "[3/6] 未收到 ok 确认（输入已结束），取消回放并退出。\n");
        return 1;
    }
    if (arms.front().frames.empty()) return 0;
    std::printf("[3/6] 录制结束，共 %zu 帧。\n", arms.front().frames.size());

    // 4. set_joint_position 回放 -> 5. 回零 -> 6. set_cartesian_pose 回放。
    std::printf("[4/6] set_joint_position 回放...\n");
    if (!Replay(arms, period, false)) return 1;
    std::printf("[5/6] 回零...\n");
    if (!HomeAll(arms, xr::Mode::MOVE_CARTESIAN)) return 1;
    std::printf("[6/6] set_cartesian_pose 回放...\n");
    if (!Replay(arms, period, true)) return 1;
    if (!HomeAll(arms, xr::Mode::MOVE_CARTESIAN)) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(3));

    std::printf("录制与回放完成。\n");
    return 0;
}
