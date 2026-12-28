// 驱动透传示例：在 PASS_THROUGH 模式下通过 SetDriverCmd 直接下发执行器命令。
// 用法：passthrough [--arm-type TYPE] [--gripper-type TYPE] [--can interface]
//                   [--arm-urdf path] [--gripper-urdf path] [--log-dir path]
#include <array>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "common.h"
#include <armcontrol/urdf_combiner.h>
#include <span_sdk/arm_controller.h>

namespace driver = arm_controller_driver;

namespace {

constexpr int kFrequencyHz = 200;
constexpr auto kLoopPeriod = std::chrono::milliseconds(1000 / kFrequencyHz);

struct HoldJoint
{
    const char* name;
    double kp;
    double kd;
};

// 与六轴关节阻抗示例保持一致的透传增益。
constexpr std::array<HoldJoint, 6> kHoldJoints{{
    {"arm_joint1", 400.0, 5.0},
    {"arm_joint2", 400.0, 5.0},
    {"arm_joint3", 400.0, 5.0},
    {"arm_joint4", 66.0, 0.8},
    {"arm_joint5", 33.0, 0.8},
    {"arm_joint6", 30.0, 1.0},
}};

/**
 * @brief 为没有内置 YAML 的历史臂或夹爪组合填写透传所需的最小参数。
 * @param config 待填充的配置；保留已完成的 URDF 与型号字段。
 * @param gripper_type 实际夹爪型号；非 None 时启用夹爪关节参数。
 * @return 无返回值。
 */
void FillLegacyPassthroughParams(xr::Config& config, driver::GripperType gripper_type)
{
    const bool has_gripper = gripper_type != driver::GripperType::kNone;
    config.arm_params.joint_names = {"arm_joint1", "arm_joint2", "arm_joint3",
                                     "arm_joint4", "arm_joint5", "arm_joint6"};
    config.arm_params.kp = {400, 400, 400, 66, 33, 30};
    config.arm_params.kd = {20, 20, 20, 0.8, 0.8, 1.0};
    config.gravity_params.joint_names = config.arm_params.joint_names;
    config.cartesian_params.joint_names = config.arm_params.joint_names;
    config.cartesian_qp_params.joint_names = config.arm_params.joint_names;
    config.cartesian_line_params.joint_names = config.arm_params.joint_names;

    config.gripper_params = driver::GripperImpedanceCalculatorParams{};
    if (has_gripper)
    {
        config.gripper_params.kp = 6.0;
        config.gripper_params.kd = 0.1;
    }
    else
    {
        config.gripper_params.joint_name.clear();
    }

    // 历史型号没有内置安全参数，清空后使用驱动默认值；透传保护开关由下方按实际关节单独设置。
    config.arm.enable_protection.clear();
    config.arm.position_lower_limit_margin.clear();
    config.arm.position_upper_limit_margin.clear();
    config.arm.following_error_threshold.clear();
    config.arm.position_limit_recovery_tolerance.clear();
}

// 信号处理只修改停止标志，主循环负责正常停止。
volatile std::sig_atomic_t g_stop_requested = 0;

void OnSignal(int) { g_stop_requested = 1; }

/**
 * @brief 读取命令行命名参数。
 * @param arguments 已解析参数表。
 * @param key 参数名。
 * @param fallback 缺省值。
 * @return 参数值或缺省值。
 */
std::string OptionValue(const example::ArgumentMap& arguments, const char* key, const std::string& fallback)
{
    const auto item = arguments.find(key);
    return item == arguments.end() ? fallback : item->second;
}

std::string DefaultArmUrdf(const std::string& type)
{
    return std::string(SPAN_SDK_ARMCONTROL_RESOURCE_DIR) + "/arm/" + type + "/" + type + ".urdf";
}

std::string DefaultGripperUrdf(const std::string& type)
{
    if (type == "None" || type == "CustomGripper") return {};
    return std::string(SPAN_SDK_ARMCONTROL_RESOURCE_DIR) + "/gripper/" + type + "/" + type + ".urdf";
}

/**
 * @brief 按关节名选择透传位置增益。
 * @param joint_name 驱动关节名。
 * @param kp 输出位置刚度。
 * @param kd 输出速度阻尼。
 * @return 找不到配置时返回 false。
 */
bool JointGains(const std::string& joint_name, double& kp, double& kd)
{
    if (joint_name == "gripper")
    {
        kp = 6.0;
        kd = 0.1;
        return true;
    }
    for (const HoldJoint& joint : kHoldJoints)
    {
        if (joint_name == joint.name)
        {
            kp = joint.kp;
            kd = joint.kd;
            return true;
        }
    }
    return false;
}

/**
 * @brief 将当前反馈位置封装成 MIT 命令并逐条通过 SDK 透传接口下发，随后检查同周期写入结果。
 * @param arm SDK 控制器。
 * @param state 当前驱动状态。
 * @return 所有命令均成功入队并写入驱动时返回 true。
 */
bool SendCurrentCommands(xr::ArmController& arm, const std::vector<driver::JointState>& state)
{
    // 先将本拍全部关节命令一次入队，再统一等待结果，确保所有关节在同一控制周期下发。
    std::vector<std::future<xr::SDKResult<void>>> futures;
    futures.reserve(state.size());
    for (const driver::JointState& joint : state)
    {
        driver::ActuatorCommand command;
        command.joint_name = joint.joint_name;
        command.mode = driver::ControlMode::kMit;
        command.position = joint.position;
        if (!JointGains(joint.joint_name, command.kp, command.kd))
        {
            std::fprintf(stderr, "missing pass-through gains for %s\n", joint.joint_name.c_str());
            return false;
        }
        futures.push_back(arm.SetDriverCmd(command));
    }
    for (auto& future : futures)
    {
        if (!future.get().is_success) return false;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv)
{
    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 2;
    if (arguments.find("help") != arguments.end())
    {
        std::printf("usage: %s [--arm-type SpanV1|SpanV2|JqlHyV2] "
                    "[--gripper-type None|CustomGripper|ArtiXonGGripperV1] "
                    "[--can interface] [--arm-urdf path] [--gripper-urdf path] "
                    "[--log-dir path] [--help]\n",
                    argv[0]);
        return 0;
    }

    const std::map<std::string, driver::ArmType> arm_types{
        {"SpanV1", driver::ArmType::kSpanV1}, {"SpanV2", driver::ArmType::kSpanV2}, {"JqlHyV2", driver::ArmType::kJqlHyV2}};
    const std::map<std::string, driver::GripperType> gripper_types{
        {"None", driver::GripperType::kNone}, {"CustomGripper", driver::GripperType::kNone},
        {"ArtiXonGGripperV1", driver::GripperType::kArtiXonGGripperV1}};

    const auto arm_type = OptionValue(arguments, "arm-type", "SpanV2");
    const auto gripper_type = OptionValue(arguments, "gripper-type", "ArtiXonGGripperV1");
    const auto can_interface = OptionValue(arguments, "can", "can1");
    const auto arm_urdf = OptionValue(arguments, "arm-urdf", DefaultArmUrdf(arm_type));
    const auto gripper_urdf = OptionValue(arguments, "gripper-urdf", DefaultGripperUrdf(gripper_type));
    const auto log_dir = OptionValue(arguments, "log-dir", "log");

    const auto arm_item = arm_types.find(arm_type);
    const auto gripper_item = gripper_types.find(gripper_type);
    if (arm_item == arm_types.end() || gripper_item == gripper_types.end())
    {
        std::fprintf(stderr, "unsupported arm-type or gripper-type\n");
        return 2;
    }
    const bool has_gripper_motor = gripper_item->second != driver::GripperType::kNone;
    const std::string arm_yaml = example::DefaultArmConfigPath(arm_item->second);
    const std::string gripper_yaml = example::DefaultGripperConfigPath(gripper_item->second);
    // CustomGripper 使用 GripperType::kNone 但允许传入自定义末端 URDF，路径组合不满足 Config::CombineUrdf
    // 的内置型号契约；普通分支交给 Config::CombineUrdf，自定义分支直接调用底层 combine_urdf。
    const bool uses_custom_gripper = gripper_type == "CustomGripper" && !gripper_urdf.empty();

    xr::Config config;
    // 先加载包内 SDK 默认配置，再按透传型号选择 arm_control 参数和运行期覆盖。
    CHECK(config.LoadSdkFromYaml(example::DefaultSdkConfigPath()));
    if (uses_custom_gripper)
    {
        // 自定义末端不满足 Config::CombineUrdf 的内置型号契约，先由底层接口完成 URDF 组合。
        const driver::UrdfConnection connection{"gripper_connector", "arm_link6", "gripper_base_link"};
        const driver::Error combine_error =
            driver::combine_urdf(arm_urdf, gripper_urdf, {}, connection, {}, config.arm.urdf_xml);
        if (combine_error != driver::Error::kOk)
        {
            std::fprintf(stderr, "combine URDF failed: %s\n",
                         xr::ErrorInfo(static_cast<xr::SDKError>(static_cast<std::uint32_t>(combine_error))));
            return 1;
        }
        config.arm.arm = arm_item->second;
        config.arm.gripper = gripper_item->second;
    }
    else
    {
        CHECK(config.CombineUrdf(arm_item->second, arm_urdf, gripper_item->second, gripper_urdf));
    }

    // 整套臂和夹爪均有内置 YAML 时直接加载；None 表示无夹爪电机，只需加载机械臂 YAML。
    if (!arm_yaml.empty() && (gripper_item->second == driver::GripperType::kNone || !gripper_yaml.empty()))
    {
        CHECK(config.LoadArmControlFromYaml(arm_yaml, gripper_yaml, kFrequencyHz));
    }
    else
    {
        // SpanV1 等没有内置 YAML 的型号，只为透传补齐最小运行参数。
        FillLegacyPassthroughParams(config, gripper_item->second);
    }

    config.arm.arm = arm_item->second;
    config.arm.gripper = gripper_item->second;
    config.arm.interface_name = can_interface;
    config.arm.frequency_hz = kFrequencyHz;
    config.arm.log_path = log_dir;
    config.log_dir = log_dir;
    config.arm.joint_names = config.arm_params.joint_names;
    if (has_gripper_motor) config.arm.joint_names.push_back(config.gripper_params.joint_name);
    config.arm.enable_protection.assign(config.arm.joint_names.size(), true);
    if (has_gripper_motor) config.arm.enable_protection.back() = false;

    xr::ArmController arm(config);
    CHECK(arm.Start());
    CHECK(arm.SetMode(xr::Mode::PASS_THROUGH).get());

    const auto mode_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (arm.GetMode() != xr::Mode::PASS_THROUGH && std::chrono::steady_clock::now() < mode_deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (arm.GetMode() != xr::Mode::PASS_THROUGH) return 1;

    std::signal(SIGINT, OnSignal);
    std::signal(SIGTERM, OnSignal);
    std::vector<driver::JointState> state;
    CHECK(arm.GetJointStates(state));
    example::PrintState(state);
    std::printf("[INFO] PASS_THROUGH writes current-position commands at %d Hz; press Ctrl-C to stop\n",
                kFrequencyHz);

    int cycle_count = 0;
    while (!g_stop_requested && arm.IsRunning())
    {
        if (!arm.GetJointStates(state).is_success || !SendCurrentCommands(arm, state)) break;
        if (++cycle_count >= kFrequencyHz)
        {
            example::PrintState(state);
            cycle_count = 0;
        }
        std::this_thread::sleep_for(kLoopPeriod);
    }

    arm.Stop();
    arm.Close();
    std::printf("[INFO] pass-through stopped\n");
    return 0;
}
