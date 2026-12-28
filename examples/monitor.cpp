// 单臂监控示例：应用层采样反馈、记录预期关节点，并生成 JSON 和 HTML 图表。
// 用法：monitor [--can interface] [--output json]
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <span_sdk/arm_controller.h>
#include "common.h"
#include <armcontrol/motion/cartesian_calculator.h>

namespace {

using Clock = std::chrono::steady_clock;
using JointState = arm_controller_driver::JointState;
using ActuatorCommand = arm_controller_driver::ActuatorCommand;

template <typename T>
struct Record
{
    Clock::time_point timestamp;
    std::vector<T> items;
};

struct EventRecord
{
    Clock::time_point timestamp;
    std::string name;
};

struct Data
{
    std::vector<Record<JointState>> reads;
    std::vector<Record<ActuatorCommand>> writes;
    std::vector<EventRecord> events;
};

class Monitor
{
   public:
    Monitor(xr::ArmController& arm, Clock::duration period) : arm_(arm), period_(period) {}
    ~Monitor() { Stop(); }

    bool Start()
    {
        if (thread_.joinable()) return false;
        running_.store(true, std::memory_order_release);
        thread_ = std::thread(&Monitor::Loop, this);
        return true;
    }

    void StopSampling()
    {
        running_.store(false, std::memory_order_release);
        if (thread_.joinable()) thread_.join();
    }

    Data Stop()
    {
        StopSampling();
        std::lock_guard<std::mutex> lock(mutex_);
        Data out = std::move(data_);
        data_ = {};
        return out;
    }

    void Event(std::string name)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        data_.events.push_back({Clock::now(), std::move(name)});
    }

    void JointTarget(std::string name, const std::vector<double>& positions)
    {
        auto commands = CurrentCommands();
        const auto count = std::min({std::size_t{6}, commands.size(), positions.size()});
        for (std::size_t i = 0; i < count; ++i)
            commands[i].position = positions[i];
        AddTarget(std::move(name), std::move(commands));
    }

    void GripperTarget(std::string name, double position)
    {
        auto commands = CurrentCommands();
        if (!commands.empty()) commands.back().position = position;
        AddTarget(std::move(name), std::move(commands));
    }

   private:
    std::vector<ActuatorCommand> CurrentCommands()
    {
        const auto names = arm_.JointNames();
        std::vector<ActuatorCommand> commands(names.size());
        for (std::size_t i = 0; i < names.size(); ++i) commands[i].joint_name = names[i];

        std::vector<JointState> state;
        if (!arm_.GetJointStates(state).is_success || state.size() != commands.size()) return commands;
        for (std::size_t i = 0; i < commands.size(); ++i) commands[i].position = state[i].position;
        return commands;
    }

    void AddTarget(std::string name, std::vector<ActuatorCommand> commands)
    {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        data_.events.push_back({now, std::move(name)});
        data_.writes.push_back({now, std::move(commands)});
    }

    void Loop()
    {
        auto next_time = Clock::now();
        while (running_.load(std::memory_order_acquire))
        {
            std::vector<JointState> state;
            if (arm_.GetJointStates(state).is_success && !state.empty())
            {
                std::lock_guard<std::mutex> lock(mutex_);
                data_.reads.push_back({Clock::now(), std::move(state)});
            }
            next_time += period_;
            const auto now = Clock::now();
            if (next_time <= now) next_time = now + period_;
            std::this_thread::sleep_until(next_time);
        }
    }

    xr::ArmController& arm_;
    Clock::duration period_;
    std::atomic<bool> running_{false};
    std::thread thread_;
    std::mutex mutex_;
    Data data_;
};

template <typename T>
std::vector<std::string> JointNames(const std::vector<Record<T>>& records)
{
    if (records.empty()) return {};
    std::vector<std::string> names;
    for (const auto& item : records.front().items) names.push_back(item.joint_name);
    return names;
}

void WriteJsonString(std::ostream& out, std::string_view value)
{
    out << '"';
    for (const char ch : value)
    {
        if (ch == '"' || ch == '\\') out << '\\';
        if (ch == '\n')
            out << "\\n";
        else if (ch == '\r')
            out << "\\r";
        else if (ch == '\t')
            out << "\\t";
        else if (static_cast<unsigned char>(ch) >= 0x20)
            out << ch;
    }
    out << '"';
}

template <typename T>
void WriteSeries(std::ostream& out,
                 const std::vector<Record<T>>& records,
                 std::size_t joint_count,
                 Clock::time_point origin)
{
    out << "{\"t\":[";
    for (std::size_t i = 0; i < records.size(); ++i)
    {
        if (i > 0) out << ',';
        out << std::chrono::duration<double>(records[i].timestamp - origin).count();
    }
    out << "],\"p\":[";
    for (std::size_t j = 0; j < joint_count; ++j)
    {
        if (j > 0) out << ',';
        out << '[';
        for (std::size_t i = 0; i < records.size(); ++i)
        {
            if (i > 0) out << ',';
            out << records[i].items[j].position;
        }
        out << ']';
    }
    out << "]}";
}

bool WriteJson(const Data& data, std::string output_path)
{
    if (output_path.empty()) return false;
    std::filesystem::path json_path(std::move(output_path));
    if (json_path.extension().empty()) json_path.replace_extension(".json");
    if (json_path.extension() != ".json")
    {
        std::fprintf(stderr, "monitor: output must use .json\n");
        return false;
    }

    const auto read_names = JointNames(data.reads);
    const auto write_names = JointNames(data.writes);
    const auto& joint_names = read_names.empty() ? write_names : read_names;
    if (joint_names.empty())
    {
        std::fprintf(stderr, "monitor: no sampled data\n");
        return false;
    }

    auto origin = Clock::time_point::max();
    if (!data.reads.empty()) origin = data.reads.front().timestamp;
    if (!data.writes.empty()) origin = std::min(origin, data.writes.front().timestamp);
    if (!data.events.empty()) origin = std::min(origin, data.events.front().timestamp);

    std::error_code error;
    if (json_path.has_parent_path()) std::filesystem::create_directories(json_path.parent_path(), error);
    if (error)
    {
        std::fprintf(stderr, "monitor: create output directory failed: %s\n", error.message().c_str());
        return false;
    }

    std::ofstream out(json_path, std::ios::binary | std::ios::trunc);
    if (!out)
    {
        std::fprintf(stderr, "monitor: open JSON output failed: %s\n", json_path.string().c_str());
        return false;
    }
    out.imbue(std::locale::classic());
    out << std::setprecision(9) << "{\"joints\":[";
    for (std::size_t i = 0; i < joint_names.size(); ++i)
    {
        if (i > 0) out << ',';
        WriteJsonString(out, joint_names[i]);
    }
    out << "],\"reads\":";
    WriteSeries(out, data.reads, joint_names.size(), origin);
    out << ",\"writes\":";
    WriteSeries(out, data.writes, joint_names.size(), origin);
    out << ",\"events\":[";
    for (std::size_t i = 0; i < data.events.size(); ++i)
    {
        if (i > 0) out << ',';
        const auto& event = data.events[i];
        out << "{\"t\":" << std::chrono::duration<double>(event.timestamp - origin).count() << ",\"name\":";
        WriteJsonString(out, event.name);
        out << '}';
    }
    out << "]}";
    out.flush();
    if (!out)
    {
        std::fprintf(stderr, "monitor: write JSON failed: %s\n", json_path.string().c_str());
        return false;
    }

    std::printf("monitor json: %s\nmonitor viewer: examples/monitor.html\n",
                json_path.string().c_str());
    return true;
}

std::string OptionValue(const example::ArgumentMap& arguments, const char* key, const std::string& fallback)
{
    const auto item = arguments.find(key);
    return item == arguments.end() ? fallback : item->second;
}

}  // namespace

int main(int argc, char** argv)
{
    using namespace std::chrono_literals;

    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 1;
    if (arguments.find("help") != arguments.end())
    {
        std::printf("usage: %s [--can interface] [--output json]\n", argv[0]);
        return 0;
    }

    xr::Config config;
    // 先加载包内 SDK 默认配置，再追加日志、模型和 arm_control 运行参数。
    CHECK(config.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    CHECK(config.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, example::DefaultArmUrdfPath(),
                             arm_controller_driver::GripperType::kArtiXonGGripperV1, example::DefaultGripperUrdfPath()));
    CHECK(config.LoadArmControlFromYaml(example::DefaultArmConfigPath(), example::DefaultGripperConfigPath(), 200));
    config.log_dir = "log";
    config.arm.log_path = "log";
    config.arm.interface_name = OptionValue(arguments, "can", "can1");
    config.cartesian_params.max_solve_time = 1.0;
    config.cartesian_line_params.max_solve_time = 1;
    config.cartesian_line_params.max_total_solve_time = 3.0;

    arm_controller_driver::CartesianCalculator cartesian;
    const auto loaded = cartesian.load(config.arm.urdf_xml, config.cartesian_params,
                                       config.arm.log_path + "/monitor_cartesian");
    if (loaded != arm_controller_driver::Error::kOk)
    {
        std::fprintf(stderr, "monitor: load CartesianCalculator failed: %d\n", static_cast<int>(loaded));
        return 1;
    }

    xr::ArmController arm(config);
    CHECK(arm.Start());
    Monitor monitor(arm, 10ms);
    if (!monitor.Start()) return 1;

    CHECK(arm.SetMode(xr::Mode::MOVE_JOINT).get());
    monitor.Event("set_mode(joint_impedance)");
    const std::vector<double> target{-0.04, 0.30, -0.6, 0.1, -0.06, 0.002};
    const std::vector<double> home =
        config.home_positions.empty() ? std::vector<double>(6, 0.0) : config.home_positions;

    monitor.JointTarget("homing(kinematic)", home);
    CHECK(arm.Homing().get());
    monitor.JointTarget("move_joint(kinematic)", target);
    CHECK(arm.MoveJoint(target).get());
    monitor.JointTarget("move_joint(time_limited)", target);
    CHECK(arm.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(3.0)).get());
    monitor.JointTarget("homing(kinematic)", home);
    CHECK(arm.Homing().get());

    CHECK(arm.SetMode(xr::Mode::MOVE_CARTESIAN).get());
    monitor.Event("set_mode(cartesian)");
    arm_controller_driver::Pose pose;
    CHECK(arm.GetEndPose(pose));
    pose.z += 0.1;
    std::vector<JointState> state;
    CHECK(arm.GetJointStates(state));
    arm_controller_driver::JointPositions joints;
    const auto ik = cartesian.update(state, pose, joints);
    if (ik != arm_controller_driver::Error::kOk) return 1;
    monitor.JointTarget("move_cartesian_ptp(time_limited)", joints.positions);
    CHECK(arm.MoveCartesianPtp(pose, xr::trajectory::TimeLimitedStrategy(2.0)).get());

    monitor.GripperTarget("set_gripper_target", 0.3);
    CHECK(arm.SetGripperTarget(0.3).get());
    std::this_thread::sleep_for(5s);
    monitor.JointTarget("homing(kinematic)", home);
    CHECK(arm.Homing().get());
    CHECK(arm.GetJointStates(state));
    std::vector<double> current;
    for (std::size_t i = 0; i < 6; ++i) current.push_back(state[i].position);
    monitor.JointTarget("zero_force", current);
    CHECK(arm.SwitchToZeroForceMode().get());
    std::this_thread::sleep_for(2s);

    monitor.StopSampling();
    CHECK(arm.Stop());
    CHECK(arm.Close());
    const auto data = monitor.Stop();
    if (!WriteJson(data, OptionValue(arguments, "output", "log/monitor.json"))) return 1;
    return 0;
}
