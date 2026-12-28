/**
 * @file config_api_test.cpp
 * @brief 验证 Config 的 URDF/YAML 原子提交、调用顺序、型号一致性、线程调度及运行时字段保留语义。
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <span_sdk/config.h>

#include "common.h"

namespace {

// 统一断言输出，失败时打印便于定位的原因。
bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "check failed: %s\n", message);
    return false;
}

// 构造携带运行时字段的配置，用于确认 YAML 加载不会覆盖 CAN、日志和 URDF。
xr::Config MakeConfig()
{
    xr::Config config;
    config.arm.interface_name = "can_test";
    config.arm.log_path = "/tmp/span_sdk_config_api_test/arm_control";
    config.arm.urdf_xml = "<robot name=\"keep\"/>";
    config.log_dir = "/tmp/span_sdk_config_api_test/sdk";
    return config;
}

// 检查一个可选安全配置为空或恰好匹配最终关节数。
template <typename T>
bool OptionalArrayMatches(const std::vector<T>& values, std::size_t joint_count)
{
    return values.empty() || values.size() == joint_count;
}

// 检查示例辅助函数生成的关节顺序与全部安全数组能够通过驱动配置契约。
bool SafetyArraysMatch(const xr::Config& config, std::size_t expected_joint_count)
{
    return config.arm.joint_names.size() == expected_joint_count &&
           OptionalArrayMatches(config.arm.enable_protection, expected_joint_count) &&
           OptionalArrayMatches(config.arm.position_lower_limit_margin, expected_joint_count) &&
           OptionalArrayMatches(config.arm.position_upper_limit_margin, expected_joint_count) &&
           OptionalArrayMatches(config.arm.following_error_threshold, expected_joint_count) &&
           OptionalArrayMatches(config.arm.position_limit_recovery_tolerance, expected_joint_count);
}

/**
 * @brief 比较 URDF/YAML 提交可能涉及的关键配置字段，验证失败调用没有修改原配置。
 * @param current 调用失败后的配置。
 * @param expected 调用失败前保存的配置快照。
 * @return 所比较的型号、运行时字段、参数和模型内容均相同时返回 true。
 */
bool SameCommittedConfig(const xr::Config& current, const xr::Config& expected)
{
    return current.arm.arm == expected.arm.arm && current.arm.gripper == expected.arm.gripper &&
           current.arm.interface_name == expected.arm.interface_name && current.arm.log_path == expected.arm.log_path &&
           current.arm.urdf_xml == expected.arm.urdf_xml && current.arm.frequency_hz == expected.arm.frequency_hz &&
           current.arm.joint_names == expected.arm.joint_names &&
           current.arm.enable_protection == expected.arm.enable_protection &&
           current.arm.position_lower_limit_margin == expected.arm.position_lower_limit_margin &&
           current.arm.position_upper_limit_margin == expected.arm.position_upper_limit_margin &&
           current.arm.following_error_threshold == expected.arm.following_error_threshold &&
           current.arm.position_limit_recovery_tolerance == expected.arm.position_limit_recovery_tolerance &&
           current.arm_params.joint_names == expected.arm_params.joint_names &&
           current.arm_params.kp == expected.arm_params.kp && current.arm_params.kd == expected.arm_params.kd &&
           current.gravity_params.joint_names == expected.gravity_params.joint_names &&
           current.cartesian_params.joint_names == expected.cartesian_params.joint_names &&
           current.cartesian_qp_params.joint_names == expected.cartesian_qp_params.joint_names &&
           current.cartesian_line_params.joint_names == expected.cartesian_line_params.joint_names &&
           current.gripper_params.joint_name == expected.gripper_params.joint_name &&
           current.gripper_params.kp == expected.gripper_params.kp &&
           current.gripper_params.kd == expected.gripper_params.kd &&
           current.gripper_params.period == expected.gripper_params.period &&
           current.cartesian_qp_params.period == expected.cartesian_qp_params.period &&
           current.joint_collision_params.joint_names == expected.joint_collision_params.joint_names &&
           current.joint_collision_params.srdf_xml == expected.joint_collision_params.srdf_xml &&
           current.joint_collision_params.period == expected.joint_collision_params.period;
}

/**
 * @brief 判断两份配置的驱动层和 SDK 层线程调度参数是否完全一致。
 * @param current 当前配置。
 * @param expected 调用前保存的配置快照。
 * @return 两组优先级与 CPU 亲和性列表均相同时返回 true。
 */
bool SameThreadScheduling(const xr::Config& current, const xr::Config& expected)
{
    return current.arm.thread_priority == expected.arm.thread_priority &&
           current.arm.cpu_affinity == expected.arm.cpu_affinity &&
           current.thread_priority == expected.thread_priority && current.cpu_affinity == expected.cpu_affinity;
}

/**
 * @brief 比较 Config 中由 SDK YAML 管理的全部 11 个字段。
 * @param current 当前配置。
 * @param expected 期望配置。
 * @return 所有 SDK 层字段逐项相同时返回 true。
 */
bool SameSdkConfig(const xr::Config& current, const xr::Config& expected)
{
    return current.home_positions == expected.home_positions &&
           current.use_default_kinematic_limits == expected.use_default_kinematic_limits &&
           current.max_vel == expected.max_vel && current.max_acc == expected.max_acc &&
           current.max_jerk == expected.max_jerk && current.log_dir == expected.log_dir &&
           current.thread_priority == expected.thread_priority && current.cpu_affinity == expected.cpu_affinity &&
           current.simulation == expected.simulation &&
           current.simulation_model_path == expected.simulation_model_path &&
           current.simulation_viewer == expected.simulation_viewer;
}

/**
 * @brief 比较单点笛卡尔计算器的全部参数。
 * @param current 当前参数。
 * @param expected 期望参数。
 * @return 所有公开字段逐项相同时返回 true。
 */
bool SameCartesianParams(const arm_controller_driver::CartesianCalculatorParams& current,
                         const arm_controller_driver::CartesianCalculatorParams& expected)
{
    return current.joint_names == expected.joint_names && current.base_link == expected.base_link &&
           current.ee_link == expected.ee_link && current.position_tolerance == expected.position_tolerance &&
           current.orientation_tolerance == expected.orientation_tolerance &&
           current.max_iterations == expected.max_iterations && current.max_attempts == expected.max_attempts &&
           current.damping == expected.damping && current.max_joint_step == expected.max_joint_step &&
           current.initial_joint_limit_tolerance == expected.initial_joint_limit_tolerance &&
           current.max_solve_time == expected.max_solve_time &&
           current.position_threshold == expected.position_threshold &&
           current.orientation_threshold == expected.orientation_threshold &&
           current.initial_attempts == expected.initial_attempts &&
           current.initial_iterations == expected.initial_iterations;
}

/**
 * @brief 比较 Config 中除 SDK 层字段外的全部公开驱动、计算器与双臂绑定状态。
 * @param current 当前配置。
 * @param expected 期望配置。
 * @return 所有公开字段和 simulation_arm 指针均相同时返回 true。
 */
bool SameNonSdkConfig(const xr::Config& current, const xr::Config& expected)
{
    const arm_controller_driver::ArmOptions& current_arm = current.arm;
    const arm_controller_driver::ArmOptions& expected_arm = expected.arm;
    const bool same_arm =
        current_arm.arm == expected_arm.arm && current_arm.gripper == expected_arm.gripper &&
        current_arm.interface_name == expected_arm.interface_name &&
        current_arm.frequency_hz == expected_arm.frequency_hz && current_arm.joint_names == expected_arm.joint_names &&
        current_arm.log_path == expected_arm.log_path && current_arm.log_level == expected_arm.log_level &&
        current_arm.log_to_console == expected_arm.log_to_console && current_arm.urdf_xml == expected_arm.urdf_xml &&
        current_arm.enable_protection == expected_arm.enable_protection &&
        current_arm.position_lower_limit_margin == expected_arm.position_lower_limit_margin &&
        current_arm.position_upper_limit_margin == expected_arm.position_upper_limit_margin &&
        current_arm.following_error_threshold == expected_arm.following_error_threshold &&
        current_arm.position_limit_recovery_tolerance == expected_arm.position_limit_recovery_tolerance &&
        current_arm.thread_priority == expected_arm.thread_priority &&
        current_arm.cpu_affinity == expected_arm.cpu_affinity;

    const arm_controller_driver::JointImpedanceCalculatorParams& current_impedance = current.arm_params;
    const arm_controller_driver::JointImpedanceCalculatorParams& expected_impedance = expected.arm_params;
    const arm_controller_driver::CartesianQpCalculatorParams& current_qp = current.cartesian_qp_params;
    const arm_controller_driver::CartesianQpCalculatorParams& expected_qp = expected.cartesian_qp_params;
    const arm_controller_driver::CartesianLineTrajectoryCalculatorParams& current_line = current.cartesian_line_params;
    const arm_controller_driver::CartesianLineTrajectoryCalculatorParams& expected_line = expected.cartesian_line_params;
    const arm_controller_driver::GravityCalculatorParams& current_gravity = current.gravity_params;
    const arm_controller_driver::GravityCalculatorParams& expected_gravity = expected.gravity_params;
    const arm_controller_driver::GripperImpedanceCalculatorParams& current_gripper = current.gripper_params;
    const arm_controller_driver::GripperImpedanceCalculatorParams& expected_gripper = expected.gripper_params;
    const arm_controller_driver::JointCollisionTrajectoryCalculatorParams& current_collision =
        current.joint_collision_params;
    const arm_controller_driver::JointCollisionTrajectoryCalculatorParams& expected_collision =
        expected.joint_collision_params;

    return same_arm && current_impedance.joint_names == expected_impedance.joint_names &&
           current_impedance.kp == expected_impedance.kp && current_impedance.kd == expected_impedance.kd &&
           SameCartesianParams(current.cartesian_params, expected.cartesian_params) &&
           current_qp.joint_names == expected_qp.joint_names && current_qp.kp == expected_qp.kp &&
           current_qp.kd == expected_qp.kd && current_qp.base_link == expected_qp.base_link &&
           current_qp.ee_link == expected_qp.ee_link && current_qp.period == expected_qp.period &&
           current_qp.max_linear_velocity == expected_qp.max_linear_velocity &&
           current_qp.max_angular_velocity == expected_qp.max_angular_velocity &&
           current_qp.position_filter_alpha == expected_qp.position_filter_alpha &&
           current_qp.orientation_filter_alpha == expected_qp.orientation_filter_alpha &&
           current_qp.position_gain == expected_qp.position_gain &&
           current_qp.orientation_gain == expected_qp.orientation_gain &&
           current_qp.position_weight == expected_qp.position_weight &&
           current_qp.orientation_weight == expected_qp.orientation_weight &&
           current_qp.regularization_weight == expected_qp.regularization_weight &&
           current_qp.temporal_smoothing_weight == expected_qp.temporal_smoothing_weight &&
           current_qp.posture_target == expected_qp.posture_target &&
           current_qp.posture_gain == expected_qp.posture_gain &&
           current_qp.posture_weight == expected_qp.posture_weight &&
           current_qp.joint_lower_limit_margin == expected_qp.joint_lower_limit_margin &&
           current_qp.joint_upper_limit_margin == expected_qp.joint_upper_limit_margin &&
           current_qp.joint_limit_velocity_gain == expected_qp.joint_limit_velocity_gain &&
           current_qp.initial_joint_limit_tolerance == expected_qp.initial_joint_limit_tolerance &&
           SameCartesianParams(current_line, expected_line) && current_line.period == expected_line.period &&
           current_line.max_total_solve_time == expected_line.max_total_solve_time &&
           current_line.max_joint_velocity == expected_line.max_joint_velocity &&
           current_gravity.joint_names == expected_gravity.joint_names &&
           current_gravity.virtual_wall_enable == expected_gravity.virtual_wall_enable &&
           current_gravity.virtual_wall_lower_margin == expected_gravity.virtual_wall_lower_margin &&
           current_gravity.virtual_wall_upper_margin == expected_gravity.virtual_wall_upper_margin &&
           current_gravity.virtual_wall_stiffness == expected_gravity.virtual_wall_stiffness &&
           current_gravity.virtual_wall_damping == expected_gravity.virtual_wall_damping &&
           current_gravity.virtual_wall_max_torque == expected_gravity.virtual_wall_max_torque &&
           current_gripper.joint_name == expected_gripper.joint_name && current_gripper.kp == expected_gripper.kp &&
           current_gripper.kd == expected_gripper.kd &&
           current_gripper.joint_integral_gain == expected_gripper.joint_integral_gain &&
           current_gripper.joint_integral_limit_lower == expected_gripper.joint_integral_limit_lower &&
           current_gripper.joint_integral_limit_upper == expected_gripper.joint_integral_limit_upper &&
           current_gripper.joint_torque_limit == expected_gripper.joint_torque_limit &&
           current_gripper.holding_torque == expected_gripper.holding_torque &&
           current_gripper.holding_torque_threshold == expected_gripper.holding_torque_threshold &&
           current_gripper.holding_torque_smooth_width == expected_gripper.holding_torque_smooth_width &&
           current_gripper.period == expected_gripper.period &&
           current_collision.joint_names == expected_collision.joint_names &&
           current_collision.srdf_xml == expected_collision.srdf_xml &&
           current_collision.default_max_vel == expected_collision.default_max_vel &&
           current_collision.default_max_acc == expected_collision.default_max_acc &&
           current_collision.default_max_jerk == expected_collision.default_max_jerk &&
           current_collision.period == expected_collision.period &&
           current_collision.initial_joint_limit_tolerance == expected_collision.initial_joint_limit_tolerance &&
           current_collision.max_solve_time == expected_collision.max_solve_time &&
           current_collision.max_planning_attempts == expected_collision.max_planning_attempts &&
           current_collision.totg_path_tolerance == expected_collision.totg_path_tolerance &&
           current.simulation_arm == expected.simulation_arm;
}

/**
 * @brief 比较 Config 的全部可观察状态，用于验证 YAML 失败路径的原子性。
 * @param current 当前配置。
 * @param expected 期望配置。
 * @return SDK 层与非 SDK 层全部公开字段均相同时返回 true。
 */
bool SameFullConfig(const xr::Config& current, const xr::Config& expected)
{
    return SameSdkConfig(current, expected) && SameNonSdkConfig(current, expected);
}

/**
 * @brief 把文本写入测试 YAML 文件。
 * @param path 输出文件路径。
 * @param text 完整文件内容。
 * @return 父目录与文件均创建且写入成功时返回 true。
 */
bool WriteTextFile(const std::filesystem::path& path, const std::string& text)
{
    std::error_code filesystem_error;
    std::filesystem::create_directories(path.parent_path(), filesystem_error);
    std::ofstream output(path);
    output << text;
    return !filesystem_error && output.good();
}

/**
 * @brief 将机械臂 YAML 的驱动线程调度配置替换为测试值并写入临时文件。
 * @param source_path 原始机械臂 YAML 路径。
 * @param output_path 临时 YAML 输出路径。
 * @return 优先级和亲和性字段均已替换、相对 SRDF 路径已重定位且文件读写成功时返回 true。
 */
bool WriteSchedulingYaml(const std::string& source_path, const std::filesystem::path& output_path)
{
    std::ifstream source(source_path);
    std::ofstream destination(output_path);
    const std::filesystem::path source_parent = std::filesystem::path(source_path).parent_path();
    const std::string srdf_prefix = "    srdf_path: ";
    bool priority_replaced = false;
    bool affinity_replaced = false;
    std::string line;
    while (std::getline(source, line))
    {
        if (line == "  thread_priority: 90")
        {
            line = "  thread_priority: 40";
            priority_replaced = true;
        }
        else if (line == "  cpu_affinity: []")
        {
            line = "  cpu_affinity: [2, 3]";
            affinity_replaced = true;
        }
        else if (line.rfind(srdf_prefix, 0) == 0)
        {
            // 临时 YAML 写到其他目录后，原资源中的相对 SRDF 路径必须改为源资源目录下的绝对路径。
            line = srdf_prefix + (source_parent / line.substr(srdf_prefix.size())).string();
        }
        destination << line << '\n';
    }
    return !source.bad() && destination.good() && priority_replaced && affinity_replaced;
}

}  // namespace

int main()
{
    const std::string resource_dir(SPAN_SDK_TEST_RESOURCE_DIR);
    const std::string arm_yaml = resource_dir + "/arm/SpanV2/params.yaml";
    const std::string gripper_yaml = resource_dir + "/gripper/ArtiXonGGripperV1/params.yaml";
    const std::string arm_urdf = resource_dir + "/arm/SpanV2/SpanV2.urdf";
    const std::string gripper_urdf = resource_dir + "/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf";

    xr::Config scheduling_config;
    if (!Check(scheduling_config.arm.thread_priority == 90 && scheduling_config.thread_priority == 80 &&
                   scheduling_config.arm.cpu_affinity.empty() && scheduling_config.cpu_affinity.empty(),
               "Config must default to arm priority 90, SDK priority 80 and empty CPU affinities"))
        return 1;
    if (!Check(scheduling_config.SetThreadScheduling(90, {0, 2}, 80, {1}).is_success,
               "SetThreadScheduling must accept arm=90, sdk=80"))
        return 1;
    if (!Check(scheduling_config.arm.thread_priority == 90 &&
                   scheduling_config.arm.cpu_affinity == std::vector<int>{0, 2} &&
                   scheduling_config.thread_priority == 80 && scheduling_config.cpu_affinity == std::vector<int>{1},
               "SetThreadScheduling must commit both layers' priorities and affinities"))
        return 1;
    if (!Check(scheduling_config.SetThreadScheduling(0, {}, 0, {}).is_success &&
                   scheduling_config.thread_priority == 0 && scheduling_config.arm.thread_priority == 0 &&
                   scheduling_config.arm.cpu_affinity.empty() && scheduling_config.cpu_affinity.empty(),
               "SetThreadScheduling must allow both priorities to be zero"))
        return 1;
    if (!Check(scheduling_config.SetThreadScheduling(80, {3}, 0, {2, 4}).is_success &&
                   scheduling_config.arm.thread_priority == 80 &&
                   scheduling_config.arm.cpu_affinity == std::vector<int>{3} &&
                   scheduling_config.thread_priority == 0 && scheduling_config.cpu_affinity == std::vector<int>{2, 4},
               "SetThreadScheduling must allow driver-only real-time priority"))
        return 1;
    if (!Check(scheduling_config.SetThreadScheduling(80, {}, 0, {}).is_success &&
                   scheduling_config.arm.cpu_affinity.empty() && scheduling_config.cpu_affinity.empty(),
               "SetThreadScheduling must allow empty affinity lists to clear both bindings"))
        return 1;

    if (!Check(scheduling_config.SetThreadScheduling(90, {0, 2}, 80, {1, 3}).is_success, "create scheduling baseline"))
        return 1;
    const auto expect_invalid_scheduling = [&](int arm_priority, const std::vector<int>& arm_affinity, int sdk_priority,
                                               const std::vector<int>& sdk_affinity, const char* message) {
        const xr::Config before = scheduling_config;
        const xr::SDKResult<void> result =
            scheduling_config.SetThreadScheduling(arm_priority, arm_affinity, sdk_priority, sdk_affinity);
        return Check(!result.is_success && result.error == xr::SDKError::INVALID_ARGUMENT &&
                         SameThreadScheduling(scheduling_config, before),
                     message);
    };
    if (!expect_invalid_scheduling(-1, {}, 80, {}, "SetThreadScheduling must reject negative arm priority")) return 1;
    if (!expect_invalid_scheduling(100, {}, 80, {}, "SetThreadScheduling must reject arm priority above 99")) return 1;
    if (!expect_invalid_scheduling(90, {}, -1, {}, "SetThreadScheduling must reject negative SDK priority")) return 1;
    if (!expect_invalid_scheduling(90, {}, 100, {}, "SetThreadScheduling must reject SDK priority above 99")) return 1;
    if (!expect_invalid_scheduling(90, {-1, 0}, 80, {}, "SetThreadScheduling must reject negative driver CPU"))
        return 1;
    if (!expect_invalid_scheduling(90, {}, 80, {0, -1}, "SetThreadScheduling must reject negative SDK CPU")) return 1;
    if (!expect_invalid_scheduling(80, {}, 80, {}, "SetThreadScheduling must reject equal nonzero priorities"))
        return 1;
    if (!expect_invalid_scheduling(70, {}, 80, {}, "SetThreadScheduling must reject arm priority below SDK priority"))
        return 1;
    if (!expect_invalid_scheduling(0, {}, 10, {},
                                   "SetThreadScheduling must reject real-time SDK with zero arm priority"))
        return 1;

    xr::Config config = MakeConfig();
    if (!Check(config.LoadArmControlFromYaml(arm_yaml, gripper_yaml, 250).is_success,
               "LoadArmControlFromYaml with arm and gripper must succeed"))
        return 1;
    if (!Check(config.arm.interface_name == "can_test" &&
                   config.arm.log_path == "/tmp/span_sdk_config_api_test/arm_control" &&
                   config.arm.urdf_xml == "<robot name=\"keep\"/>",
               "LoadArmControlFromYaml must preserve runtime arm fields"))
        return 1;
    if (!Check(config.arm.frequency_hz == 250 && std::abs(config.cartesian_qp_params.period - 0.004) < 1e-12 &&
                   std::abs(config.cartesian_line_params.period - 0.004) < 1e-12 &&
                   std::abs(config.gripper_params.period - 0.004) < 1e-12,
               "LoadArmControlFromYaml must populate the requested frequency and calculator periods"))
        return 1;
    if (!Check(config.arm_params.kp.size() == 6 && std::abs(config.arm_params.kp[3] - 240.0) < 1e-12 &&
                   std::abs(config.arm_params.kp[5] - 230.0) < 1e-12 && std::abs(config.arm_params.kd[5] - 1.3) < 1e-12,
               "LoadArmControlFromYaml must load the current arm impedance gains"))
        return 1;
    if (!Check(config.arm.gripper == arm_controller_driver::GripperType::kArtiXonGGripperV1 &&
                   config.gripper_params.joint_name == "gripper",
               "LoadArmControlFromYaml with gripper must populate gripper options and parameters"))
        return 1;
    if (!Check(!config.joint_collision_params.srdf_xml.empty() &&
                   config.joint_collision_params.srdf_xml.find("<robot") != std::string::npos &&
                   config.joint_collision_params.joint_names == config.arm_params.joint_names,
               "LoadArmControlFromYaml must populate optional collision avoidance parameters and SRDF"))
        return 1;

    // 旧版臂 YAML 可能没有避障计算器；省略该块时仍应加载普通运动参数并保持 SRDF 为空。
    const std::filesystem::path without_collision =
        std::filesystem::path("/tmp/span_sdk_config_api_test") / "no_collision.yaml";
    std::error_code filesystem_error;
    std::filesystem::create_directories(without_collision.parent_path(), filesystem_error);
    {
        std::ifstream source(arm_yaml);
        std::ofstream destination(without_collision);
        std::string line;
        while (std::getline(source, line))
        {
            if (line.rfind("  arm_joint_collision_trajectory_calculator:", 0) == 0) break;
            destination << line << '\n';
        }
    }
    xr::Config without_collision_config = MakeConfig();
    if (!Check(without_collision_config.LoadArmControlFromYaml(without_collision.string(), "", 200).is_success,
               "LoadArmControlFromYaml without the optional collision block must succeed"))
        return 1;
    if (!Check(without_collision_config.joint_collision_params.srdf_xml.empty(),
               "omitted collision block must leave SRDF empty"))
        return 1;
    std::filesystem::remove(without_collision, filesystem_error);

    // 未显式调用统一调度接口时，驱动线程调度参数应正常来自 YAML；SDK 层字段保持原值。
    const std::filesystem::path scheduling_yaml =
        std::filesystem::path("/tmp/span_sdk_config_api_test") / "scheduling_override.yaml";
    if (!Check(WriteSchedulingYaml(arm_yaml, scheduling_yaml), "write YAML with non-default driver scheduling"))
        return 1;
    xr::Config yaml_scheduling = MakeConfig();
    if (!Check(yaml_scheduling.LoadArmControlFromYaml(scheduling_yaml.string(), "", 200).is_success &&
                   yaml_scheduling.arm.thread_priority == 40 &&
                   yaml_scheduling.arm.cpu_affinity == std::vector<int>{2, 3} &&
                   yaml_scheduling.thread_priority == 80 && yaml_scheduling.cpu_affinity.empty(),
               "LoadArmControlFromYaml without explicit scheduling must load driver values and keep SDK values"))
        return 1;

    // 先加载 YAML 再显式设置，应以显式接口提交的两层调度参数为准。
    if (!Check(yaml_scheduling.SetThreadScheduling(70, {4}, 30, {5}).is_success &&
                   yaml_scheduling.arm.thread_priority == 70 &&
                   yaml_scheduling.arm.cpu_affinity == std::vector<int>{4} && yaml_scheduling.thread_priority == 30 &&
                   yaml_scheduling.cpu_affinity == std::vector<int>{5},
               "SetThreadScheduling after LoadArmControlFromYaml must replace both layers"))
        return 1;

    // 先显式设置再加载 YAML，应保留驱动层与 SDK 层的显式参数，而不是被文件值覆盖。
    xr::Config explicit_before_yaml = MakeConfig();
    if (!Check(explicit_before_yaml.SetThreadScheduling(65, {6}, 25, {7}).is_success &&
                   explicit_before_yaml.LoadArmControlFromYaml(scheduling_yaml.string(), "", 200).is_success,
               "SetThreadScheduling before LoadArmControlFromYaml must both succeed"))
        return 1;
    if (!Check(explicit_before_yaml.arm.thread_priority == 65 &&
                   explicit_before_yaml.arm.cpu_affinity == std::vector<int>{6} &&
                   explicit_before_yaml.thread_priority == 25 &&
                   explicit_before_yaml.cpu_affinity == std::vector<int>{7},
               "LoadArmControlFromYaml must preserve scheduling explicitly set by SetThreadScheduling"))
        return 1;
    std::filesystem::remove(scheduling_yaml, filesystem_error);

    // 示例路径辅助函数与显式 URDF/YAML 调用必须按实际臂和夹爪组合生成安全数组。
    xr::Config example_with_gripper;
    if (!Check(example_with_gripper
                   .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf, arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                gripper_urdf)
                   .is_success,
               "default example config with gripper must combine URDF"))
        return 1;
    if (!Check(example_with_gripper
                   .LoadArmControlFromYaml(
                       example::DefaultArmConfigPath(arm_controller_driver::ArmType::kSpanV2),
                       example::DefaultGripperConfigPath(arm_controller_driver::GripperType::kArtiXonGGripperV1), 200)
                   .is_success,
               "default example config with gripper must load matching YAML"))
        return 1;
    if (!Check(example_with_gripper.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   example_with_gripper.arm.gripper == arm_controller_driver::GripperType::kArtiXonGGripperV1 &&
                   SafetyArraysMatch(example_with_gripper, 7),
               "SpanV2 with ArtiXonGGripperV1 must use seven-joint safety arrays"))
        return 1;

    xr::Config example_without_gripper;
    if (!Check(example_without_gripper
                   .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf, arm_controller_driver::GripperType::kNone, "")
                   .is_success,
               "default example config without gripper must combine URDF"))
        return 1;
    if (!Check(example_without_gripper
                   .LoadArmControlFromYaml(example::DefaultArmConfigPath(arm_controller_driver::ArmType::kSpanV2),
                                           example::DefaultGripperConfigPath(arm_controller_driver::GripperType::kNone), 200)
                   .is_success,
               "default example config without gripper must load matching YAML"))
        return 1;
    if (!Check(example_without_gripper.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   example_without_gripper.arm.gripper == arm_controller_driver::GripperType::kNone &&
                   example_without_gripper.gripper_params.joint_name.empty() &&
                   SafetyArraysMatch(example_without_gripper, 6),
               "SpanV2 without gripper must use six-joint safety arrays"))
        return 1;

    if (!Check(example::DefaultArmConfigPath(arm_controller_driver::ArmType::kSpanV1).empty(),
               "SpanV1 must not have a built-in example YAML path"))
        return 1;
    if (!Check(example::DefaultGripperConfigPath(arm_controller_driver::GripperType::kNone).empty(),
               "grippers without built-in YAML must return an empty example config path"))
        return 1;

    xr::Config arm_only = MakeConfig();
    if (!Check(arm_only.LoadArmControlFromYaml(arm_yaml, "", 200).is_success,
               "LoadArmControlFromYaml without gripper must succeed"))
        return 1;
    if (!Check(
            arm_only.arm.gripper == arm_controller_driver::GripperType::kNone && arm_only.gripper_params.joint_name.empty(),
            "LoadArmControlFromYaml without gripper must leave gripper disabled"))
        return 1;

    const xr::Config before_invalid = config;
    const xr::SDKResult<void> invalid_frequency = config.LoadArmControlFromYaml(arm_yaml, "", 500);
    if (!Check(!invalid_frequency.is_success && invalid_frequency.error == xr::SDKError::INVALID_ARGUMENT,
               "LoadArmControlFromYaml must reject frequency outside [100, 500)"))
        return 1;
    if (!Check(config.arm.frequency_hz == before_invalid.arm.frequency_hz &&
                   config.arm_params.kp == before_invalid.arm_params.kp &&
                   config.gripper_params.joint_name == before_invalid.gripper_params.joint_name &&
                   config.joint_collision_params.srdf_xml == before_invalid.joint_collision_params.srdf_xml,
               "invalid LoadArmControlFromYaml arguments must leave Config unchanged"))
        return 1;

    const xr::SDKResult<void> missing_file =
        config.LoadArmControlFromYaml("/tmp/span_sdk_config_api_test/missing.yaml", "", 200);
    if (!Check(!missing_file.is_success && missing_file.error == xr::SDKError::INVALID_CONFIG,
               "LoadArmControlFromYaml must reject a missing file as INVALID_CONFIG"))
        return 1;
    if (!Check(config.arm.frequency_hz == before_invalid.arm.frequency_hz &&
                   config.arm.interface_name == before_invalid.arm.interface_name,
               "failed file load must leave Config unchanged"))
        return 1;

    const std::filesystem::path bad_yaml =
        std::filesystem::path("/tmp/span_sdk_config_api_test") / "invalid.yaml";
    std::filesystem::create_directories(bad_yaml.parent_path(), filesystem_error);
    {
        std::ofstream stream(bad_yaml);
        stream << "arm_options: [this is not a valid mapping\n";
    }
    const xr::SDKResult<void> invalid_yaml = config.LoadArmControlFromYaml(bad_yaml.string(), "", 200);
    if (!Check(!invalid_yaml.is_success && invalid_yaml.error == xr::SDKError::INVALID_CONFIG,
               "LoadArmControlFromYaml must reject malformed YAML as INVALID_CONFIG"))
        return 1;
    if (!Check(config.arm.frequency_hz == before_invalid.arm.frequency_hz &&
                   config.arm.urdf_xml == before_invalid.arm.urdf_xml,
               "malformed YAML must leave Config unchanged"))
        return 1;
    std::filesystem::remove(bad_yaml, filesystem_error);

    // 推荐顺序：先通过 CombineUrdf 固定型号和 XML，再加载同型号 YAML。
    xr::Config combined_with_gripper;
    if (!Check(combined_with_gripper
                   .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf, arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                gripper_urdf)
                   .is_success,
               "CombineUrdf before LoadArmControlFromYaml with gripper must combine URDF"))
        return 1;

    const xr::Config before_yaml_gripper_mismatch = combined_with_gripper;
    const xr::SDKResult<void> yaml_gripper_mismatch = combined_with_gripper.LoadArmControlFromYaml(arm_yaml, "", 200);
    if (!Check(!yaml_gripper_mismatch.is_success && yaml_gripper_mismatch.error == xr::SDKError::INVALID_CONFIG,
               "LoadArmControlFromYaml after CombineUrdf must reject a mismatched gripper model"))
        return 1;
    if (!Check(SameCommittedConfig(combined_with_gripper, before_yaml_gripper_mismatch),
               "mismatched YAML gripper model must leave Config unchanged"))
        return 1;

    if (!Check(combined_with_gripper.LoadArmControlFromYaml(arm_yaml, gripper_yaml, 200).is_success,
               "CombineUrdf before LoadArmControlFromYaml with gripper must succeed"))
        return 1;
    if (!Check(combined_with_gripper.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   combined_with_gripper.arm.gripper == arm_controller_driver::GripperType::kArtiXonGGripperV1 &&
                   combined_with_gripper.arm.urdf_xml.find("gripper_connector") != std::string::npos &&
                   SafetyArraysMatch(combined_with_gripper, 7),
               "CombineUrdf before LoadArmControlFromYaml with gripper must keep matching seven-joint config"))
        return 1;

    xr::Config combined_without_gripper;
    if (!Check(combined_without_gripper.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf).is_success,
               "CombineUrdf before LoadArmControlFromYaml without gripper must combine URDF"))
        return 1;
    if (!Check(combined_without_gripper.LoadArmControlFromYaml(arm_yaml, "", 200).is_success,
               "CombineUrdf before LoadArmControlFromYaml without gripper must succeed"))
        return 1;
    if (!Check(combined_without_gripper.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   combined_without_gripper.arm.gripper == arm_controller_driver::GripperType::kNone &&
                   combined_without_gripper.gripper_params.joint_name.empty() &&
                   SafetyArraysMatch(combined_without_gripper, 6),
               "CombineUrdf before LoadArmControlFromYaml without gripper must keep matching six-joint config"))
        return 1;

    // YAML 已提交后，CombineUrdf 必须接受一致型号，并在型号不一致时于访问文件前返回 INVALID_CONFIG。
    xr::Config loaded_before_combine;
    if (!Check(loaded_before_combine.LoadArmControlFromYaml(arm_yaml, gripper_yaml, 200).is_success,
               "LoadArmControlFromYaml before CombineUrdf must load YAML"))
        return 1;

    const xr::Config before_combine_gripper_mismatch = loaded_before_combine;
    const xr::SDKResult<void> combine_gripper_mismatch = loaded_before_combine.CombineUrdf(
        arm_controller_driver::ArmType::kSpanV2, arm_urdf, arm_controller_driver::GripperType::kNone, "");
    if (!Check(!combine_gripper_mismatch.is_success && combine_gripper_mismatch.error == xr::SDKError::INVALID_CONFIG,
               "CombineUrdf after LoadArmControlFromYaml must reject a mismatched gripper model"))
        return 1;
    if (!Check(SameCommittedConfig(loaded_before_combine, before_combine_gripper_mismatch),
               "mismatched CombineUrdf gripper model must leave Config unchanged"))
        return 1;

    if (!Check(loaded_before_combine
                   .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf, arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                gripper_urdf)
                   .is_success,
               "LoadArmControlFromYaml before CombineUrdf must accept matching models"))
        return 1;
    if (!Check(loaded_before_combine.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   loaded_before_combine.arm.gripper == arm_controller_driver::GripperType::kArtiXonGGripperV1 &&
                   loaded_before_combine.arm.urdf_xml.find("gripper_connector") != std::string::npos &&
                   SafetyArraysMatch(loaded_before_combine, 7),
               "LoadArmControlFromYaml before CombineUrdf must preserve loaded parameters and commit matching URDF"))
        return 1;

    const std::filesystem::path sdk_test_dir = "/tmp/span_sdk_config_api_test";

    // 默认配置文件必须与 Config 的编译期默认值逐项一致，并覆盖全部 11 个 SDK 层字段。
    xr::Config default_sdk_values;
    xr::Config loaded_sdk_defaults;
    if (!Check(loaded_sdk_defaults.LoadSdkFromYaml(SPAN_SDK_DEFAULT_CONFIG).is_success,
               "DefaultSdkConfigPath must load public/sdk_config.yaml"))
        return 1;
    if (!Check(SameFullConfig(loaded_sdk_defaults, default_sdk_values),
               "default sdk_config.yaml must match all xr::Config defaults"))
        return 1;

    // 先构造带哨兵值的 SDK、驱动和计算器配置，再确认部分 YAML 只覆盖显式出现的键。
    xr::Config incremental_baseline = MakeConfig();
    incremental_baseline.arm.arm = arm_controller_driver::ArmType::kSpanV1;
    incremental_baseline.arm.frequency_hz = 321;
    incremental_baseline.arm.joint_names = {"keep_arm_joint"};
    incremental_baseline.arm.cpu_affinity = {2, 3};
    incremental_baseline.arm.thread_priority = 40;
    incremental_baseline.arm_params.joint_names = {"keep_impedance_joint"};
    incremental_baseline.arm_params.kp = {1.25};
    incremental_baseline.cartesian_params.max_iterations = 17;
    incremental_baseline.gravity_params.virtual_wall_enable = true;
    incremental_baseline.gripper_params.joint_name = "keep_gripper";
    incremental_baseline.joint_collision_params.max_planning_attempts = 7;
    incremental_baseline.home_positions = {0.01, 0.02, 0.03, 0.04, 0.05, 0.06};
    incremental_baseline.use_default_kinematic_limits = true;
    incremental_baseline.max_vel = {0.6, 0.6, 0.6, 0.6, 0.6, 0.6};
    incremental_baseline.max_acc = {1.2, 1.2, 1.2, 1.2, 1.2, 1.2};
    incremental_baseline.max_jerk = {6.0, 6.0, 6.0, 6.0, 6.0, 6.0};
    incremental_baseline.log_dir = "keep_sdk_log";
    incremental_baseline.thread_priority = 55;
    incremental_baseline.cpu_affinity = {1, 4};
    incremental_baseline.simulation = false;
    incremental_baseline.simulation_model_path = "keep_model.xml";
    incremental_baseline.simulation_viewer = false;

    const std::filesystem::path incremental_yaml = sdk_test_dir / "sdk_incremental.yaml";
    const std::string incremental_yaml_text =
        "schema_version: 1\n"
        "sdk:\n"
        "  home_positions: [0.2, 0.3, 0.4, 0.5, 0.6, 0.7]\n"
        "  log_dir: partial_sdk_log\n"
        "  simulation: true\n"
        "  simulation_model_path: partial_model.xml\n"
        "  simulation_viewer: true\n";
    if (!Check(WriteTextFile(incremental_yaml, incremental_yaml_text), "write incremental SDK YAML")) return 1;
    xr::Config incremental = incremental_baseline;
    xr::Config expected_incremental = incremental_baseline;
    expected_incremental.home_positions = {0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
    expected_incremental.log_dir = "partial_sdk_log";
    expected_incremental.simulation = true;
    expected_incremental.simulation_model_path = "partial_model.xml";
    expected_incremental.simulation_viewer = true;
    if (!Check(incremental.LoadSdkFromYaml(incremental_yaml.string()).is_success, "incremental SDK YAML must load"))
        return 1;
    if (!Check(SameFullConfig(incremental, expected_incremental),
               "incremental SDK YAML must change only explicitly present fields"))
        return 1;

    // 空 sdk 映射是合法的无操作增量加载。
    const std::filesystem::path empty_sdk_yaml = sdk_test_dir / "sdk_empty.yaml";
    if (!Check(WriteTextFile(empty_sdk_yaml, "schema_version: 1\nsdk: {}\n"), "write empty SDK YAML")) return 1;
    const xr::Config before_empty_sdk = incremental;
    if (!Check(incremental.LoadSdkFromYaml(empty_sdk_yaml.string()).is_success, "empty SDK mapping must succeed"))
        return 1;
    if (!Check(SameFullConfig(incremental, before_empty_sdk), "empty SDK mapping must not change Config")) return 1;
    xr::Config empty_mapping_with_invalid_current;
    empty_mapping_with_invalid_current.thread_priority = 100;
    const xr::Config before_empty_with_invalid_current = empty_mapping_with_invalid_current;
    if (!Check(empty_mapping_with_invalid_current.LoadSdkFromYaml(empty_sdk_yaml.string()).is_success &&
                   SameFullConfig(empty_mapping_with_invalid_current, before_empty_with_invalid_current),
               "empty SDK mapping must be a no-op even when current Config is not yet startable"))
        return 1;

    // 关闭默认运动学限值后，显式写入的数组只要求元素有限，可以包含零或负数。
    const std::filesystem::path full_sdk_yaml = sdk_test_dir / "sdk_full.yaml";
    const std::string full_sdk_yaml_text =
        "schema_version: 1\n"
        "sdk:\n"
        "  home_positions: [0.11, 0.22, 0.33, 0.44, 0.55, 0.66]\n"
        "  use_default_kinematic_limits: false\n"
        "  max_vel: [-0.5, 0.0]\n"
        "  max_acc: [1.5]\n"
        "  max_jerk: [2.5, -3.5]\n"
        "  log_dir: full_sdk_log\n"
        "  thread_priority: 99\n"
        "  cpu_affinity: [0, 7]\n"
        "  simulation: true\n"
        "  simulation_model_path: full_model.xml\n"
        "  simulation_viewer: false\n";
    if (!Check(WriteTextFile(full_sdk_yaml, full_sdk_yaml_text), "write full SDK YAML")) return 1;
    xr::Config full_sdk_config = incremental_baseline;
    if (!Check(full_sdk_config.LoadSdkFromYaml(full_sdk_yaml.string()).is_success,
               "full custom SDK YAML with disabled default limits must succeed"))
        return 1;
    if (!Check(full_sdk_config.home_positions == std::vector<double>{0.11, 0.22, 0.33, 0.44, 0.55, 0.66} &&
                   !full_sdk_config.use_default_kinematic_limits &&
                   full_sdk_config.max_vel == std::vector<double>{-0.5, 0.0} &&
                   full_sdk_config.max_acc == std::vector<double>{1.5} &&
                   full_sdk_config.max_jerk == std::vector<double>{2.5, -3.5} &&
                   full_sdk_config.log_dir == "full_sdk_log" && full_sdk_config.thread_priority == 99 &&
                   full_sdk_config.cpu_affinity == std::vector<int>{0, 7} && full_sdk_config.simulation &&
                   full_sdk_config.simulation_model_path == "full_model.xml" && !full_sdk_config.simulation_viewer,
               "full SDK YAML must populate all 11 fields"))
        return 1;

    // 所有非法输入都必须返回约定错误，并保持包括驱动与计算器在内的完整公开配置不变。
    const std::vector<std::pair<std::string, std::string>> invalid_sdk_cases = {
        {"malformed YAML", "schema_version: [\n"},
        {"non-map root", "- schema_version: 1\n"},
        {"missing schema_version", "sdk: {}\n"},
        {"invalid schema_version type", "schema_version: one\nsdk: {}\n"},
        {"quoted schema_version", "schema_version: \"1\"\nsdk: {}\n"},
        {"unsupported schema_version", "schema_version: 2\nsdk: {}\n"},
        {"missing sdk mapping", "schema_version: 1\n"},
        {"unknown top-level key", "schema_version: 1\nsdk: {}\nextra: 1\n"},
        {"unknown SDK key", "schema_version: 1\nsdk:\n  extra: 1\n"},
        {"duplicate top-level key", "schema_version: 1\nschema_version: 1\nsdk: {}\n"},
        {"duplicate SDK key", "schema_version: 1\nsdk:\n  log_dir: first\n  log_dir: second\n"},
        {"null schema_version", "schema_version: null\nsdk: {}\n"},
        {"null sdk mapping", "schema_version: 1\nsdk: null\n"},
        {"null SDK field", "schema_version: 1\nsdk:\n  simulation_viewer: null\n"},
        {"invalid bool type", "schema_version: 1\nsdk:\n  simulation: []\n"},
        {"quoted bool", "schema_version: 1\nsdk:\n  simulation: \"true\"\n"},
        {"invalid integer type", "schema_version: 1\nsdk:\n  thread_priority: fast\n"},
        {"quoted integer", "schema_version: 1\nsdk:\n  thread_priority: \"80\"\n"},
        {"invalid string type", "schema_version: 1\nsdk:\n  log_dir: [first]\n"},
        {"implicit numeric string", "schema_version: 1\nsdk:\n  log_dir: 123\n"},
        {"invalid scalar sequence", "schema_version: 1\nsdk:\n  max_vel: 0.5\n"},
        {"null array item", "schema_version: 1\nsdk:\n  cpu_affinity: [0, null]\n"},
        {"invalid array item type", "schema_version: 1\nsdk:\n  max_vel: [0.5, fast, 0.5, 0.5, 0.5, 0.5]\n"},
        {"quoted array item", "schema_version: 1\nsdk:\n  max_vel: [\"0.5\", 0.5, 0.5, 0.5, 0.5, 0.5]\n"},
        {"invalid home_positions length", "schema_version: 1\nsdk:\n  home_positions: [0.1, 0.2, 0.3, 0.4, 0.5]\n"},
        {"non-finite home_positions", "schema_version: 1\nsdk:\n  home_positions: [0.1, 0.2, .nan, 0.4, 0.5, 0.6]\n"},
        {"non-positive max_vel", "schema_version: 1\nsdk:\n  max_vel: [0.5, 0.0, 0.5, 0.5, 0.5, 0.5]\n"},
        {"invalid max_vel length", "schema_version: 1\nsdk:\n  max_vel: [0.5, 0.5]\n"},
        {"non-finite max_acc with default limits enabled",
         "schema_version: 1\nsdk:\n  max_acc: [1.0, 1.0, .inf, 1.0, 1.0, 1.0]\n"},
        {"non-finite written limit with default limits disabled",
         "schema_version: 1\nsdk:\n  use_default_kinematic_limits: false\n  max_jerk: [5.0, .nan]\n"},
        {"negative thread_priority", "schema_version: 1\nsdk:\n  thread_priority: -1\n"},
        {"thread_priority above 99", "schema_version: 1\nsdk:\n  thread_priority: 100\n"},
        {"negative CPU affinity", "schema_version: 1\nsdk:\n  cpu_affinity: [0, -1]\n"},
    };
    for (std::size_t index = 0; index < invalid_sdk_cases.size(); ++index)
    {
        const std::filesystem::path invalid_path = sdk_test_dir / ("sdk_invalid_" + std::to_string(index) + ".yaml");
        if (!Check(WriteTextFile(invalid_path, invalid_sdk_cases[index].second),
                   invalid_sdk_cases[index].first.c_str()))
            return 1;

        xr::Config invalid_target = incremental_baseline;
        const xr::Config before_invalid_sdk = invalid_target;
        const xr::SDKResult<void> result = invalid_target.LoadSdkFromYaml(invalid_path.string());
        if (!Check(!result.is_success && result.error == xr::SDKError::INVALID_CONFIG &&
                       SameFullConfig(invalid_target, before_invalid_sdk),
                   invalid_sdk_cases[index].first.c_str()))
            return 1;
        std::filesystem::remove(invalid_path, filesystem_error);
    }

    xr::Config missing_file_target = incremental_baseline;
    const xr::Config before_missing_sdk = missing_file_target;
    const xr::SDKResult<void> missing_sdk =
        missing_file_target.LoadSdkFromYaml((sdk_test_dir / "missing-sdk.yaml").string());
    if (!Check(!missing_sdk.is_success && missing_sdk.error == xr::SDKError::INVALID_CONFIG &&
                   SameFullConfig(missing_file_target, before_missing_sdk),
               "missing SDK YAML must return INVALID_CONFIG without changing Config"))
        return 1;

    xr::Config empty_path_target = incremental_baseline;
    const xr::Config before_empty_path = empty_path_target;
    const xr::SDKResult<void> empty_sdk_path = empty_path_target.LoadSdkFromYaml("");
    if (!Check(!empty_sdk_path.is_success && empty_sdk_path.error == xr::SDKError::INVALID_ARGUMENT &&
                   SameFullConfig(empty_path_target, before_empty_path),
               "empty SDK YAML path must return INVALID_ARGUMENT without changing Config"))
        return 1;

    xr::Config arm_control_as_sdk = incremental_baseline;
    const xr::Config before_arm_control_as_sdk = arm_control_as_sdk;
    const xr::SDKResult<void> wrong_yaml_schema = arm_control_as_sdk.LoadSdkFromYaml(arm_yaml);
    if (!Check(!wrong_yaml_schema.is_success && wrong_yaml_schema.error == xr::SDKError::INVALID_CONFIG &&
                   SameFullConfig(arm_control_as_sdk, before_arm_control_as_sdk),
               "arm_control YAML must be rejected by LoadSdkFromYaml without changing Config"))
        return 1;
    std::filesystem::remove(incremental_yaml, filesystem_error);
    std::filesystem::remove(empty_sdk_yaml, filesystem_error);
    std::filesystem::remove(full_sdk_yaml, filesystem_error);

    // 四种配置入口按任意顺序组合后都必须得到相同的公开配置，并保留各自的操作状态。
    const std::filesystem::path interaction_yaml = sdk_test_dir / "sdk_interaction.yaml";
    const std::string interaction_yaml_text =
        "schema_version: 1\n"
        "sdk:\n"
        "  home_positions: [0.15, 0.25, 0.35, 0.45, 0.55, 0.65]\n"
        "  log_dir: interaction_sdk_log\n"
        "  simulation_viewer: false\n";
    if (!Check(WriteTextFile(interaction_yaml, interaction_yaml_text), "write interaction SDK YAML")) return 1;

    xr::Config expected_interaction;
    if (!Check(expected_interaction.LoadSdkFromYaml(interaction_yaml.string()).is_success &&
                   expected_interaction.LoadArmControlFromYaml(arm_yaml, gripper_yaml, 200).is_success &&
                   expected_interaction
                       .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf,
                                    arm_controller_driver::GripperType::kArtiXonGGripperV1, gripper_urdf)
                       .is_success &&
                   expected_interaction.SetThreadScheduling(90, {0}, 80, {1}).is_success,
               "build expected interaction Config"))
        return 1;

    std::array<int, 4> operation_order{0, 1, 2, 3};
    do
    {
        xr::Config candidate;
        bool operations_succeeded = true;
        for (const int operation : operation_order)
        {
            if (operation == 0)
            {
                operations_succeeded = candidate.LoadSdkFromYaml(interaction_yaml.string()).is_success;
            }
            else if (operation == 1)
            {
                operations_succeeded = candidate.LoadArmControlFromYaml(arm_yaml, gripper_yaml, 200).is_success;
            }
            else if (operation == 2)
            {
                operations_succeeded = candidate
                                           .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf,
                                                        arm_controller_driver::GripperType::kArtiXonGGripperV1, gripper_urdf)
                                           .is_success;
            }
            else
            {
                operations_succeeded = candidate.SetThreadScheduling(90, {0}, 80, {1}).is_success;
            }
            if (!operations_succeeded) break;
        }

        if (!Check(operations_succeeded && SameFullConfig(candidate, expected_interaction),
                   "SDK YAML, arm YAML, URDF and scheduling must commute without losing fields"))
            return 1;

        // 失败的后续模型操作仍须看到各入口保留的提交状态，而不是只看公开字段是否相等。
        xr::Config urdf_state_probe = candidate;
        if (!Check(!urdf_state_probe.LoadArmControlFromYaml(arm_yaml, "", 200).is_success,
                   "interaction order must retain the committed URDF model state"))
            return 1;
        xr::Config yaml_state_probe = candidate;
        if (!Check(!yaml_state_probe
                        .CombineUrdf(arm_controller_driver::ArmType::kSpanV2, arm_urdf,
                                     arm_controller_driver::GripperType::kNone, "")
                        .is_success,
                   "interaction order must retain the committed arm_control YAML state"))
            return 1;
    } while (std::next_permutation(operation_order.begin(), operation_order.end()));
    std::filesystem::remove(interaction_yaml, filesystem_error);

    const xr::SDKResult<void> superseded =
        xr::SDKResult<void>::Ok(xr::SDKError::SERVO_TARGET_SUPERSEDED);
    if (!Check(superseded.is_success && superseded.error == xr::SDKError::SERVO_TARGET_SUPERSEDED &&
                   std::strcmp(xr::ErrorInfo(superseded), "SERVO_TARGET_SUPERSEDED") == 0,
               "successful superseded result must retain its status code for ErrorInfo"))
        return 1;

    std::printf("config_api_test passed\n");
    return 0;
}
